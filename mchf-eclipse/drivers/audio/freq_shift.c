/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
 **                                                                                 **
 **                               UHSDR FIRMWARE                                    **
 **                                                                                 **
 **---------------------------------------------------------------------------------**
 **  Licence:        GNU GPLv3, see LICENSE.md                                                      **
 ************************************************************************************/

#include <assert.h>
#include "freq_shift.h"
#include "audio_driver.h" // only for IQ_BLOCK_SIZE and IQ_SAMPLE_RATE_F
#include <math.h>
#include <stdlib.h>
#include "arm_math.h"

// The following refer to the software frequency conversion/translation done in receive and transmit to shift the signals away from the
// "DC" IF


typedef struct {
    float32_t Osc_Cos;
    float32_t Osc_Sin;
    float32_t Osc_Vect_Q;
    float32_t Osc_Vect_I;
} fs_nco_approx_t;

/**
 * Prepare the configuration for use with specified shift frequency.
 * @param confptr stores all configuration and operational data of the shift algorithm.
 * @param nco_freq shift frequency in Hz (please note that shift direction, i.e. the positive/negative sign is not taken into account here!)
 * @param sample_rate sample rate of the incoming data in Hz
 * @param blockSize size of data to be processed
 */
static void FreqShift_Approx_Prepare(fs_nco_approx_t* confptr, float32_t nco_freq, float32_t sample_rate)
{
    // Configure NCO for the frequency translate function

    /*
     *  This runs inside the audio ISR whenever the translation frequency changes.
     *  libm's sin/cos (even merged into sincosf) go through argument reduction with
     *  a ~370 byte call chain on top of the ISR: with the USB interrupt nesting on
     *  top of it that was enough to overflow the stack into the newlib heap (modern-v118).
     *  CMSIS arm_sin_cos_f32 is a table lookup with linear interpolation: tiny stack,
     *  no libm, ~1e-5 accuracy (phase error << 0.1 Hz on the 12/48k shift).
     */
    float32_t rate_deg = (360.0f * nco_freq) / sample_rate;
    float32_t s, c;
    arm_sin_cos_f32(rate_deg, &s, &c);
    confptr->Osc_Cos = c;
    confptr->Osc_Sin = s;
    confptr->Osc_Vect_I = 0;
    confptr->Osc_Vect_Q = 1;
}

/**
 * Frequency shift using a low overhead algorithm using (simple) complex arithmetic and gain control approximation algorithm.
 * @param confptr stores all configuration and operational data of the shift algorithm. It must have been configured using FreqShift_Approx_Prepare before!
 * @param I_buffer incoming i data
 * @param Q_buffer incoming q data
 * @param blockSize size of data to be processed
 * @param dir dir == SHIFT_UP moves receive frequency to the right in the spectrum, SHIFT_DOWN opposite direction
 */
static void FreqShift_Approx(fs_nco_approx_t* confptr, float32_t* I_buffer, float32_t* Q_buffer, const size_t blockSize, freq_shift_dir_t dir)
{
    // KA7OEI: Below is the "on-the-fly" version of the frequency translator, generating a "live" version of the oscillator (NCO), which can be any
    // frequency
    // The values for the NCO are configured in the function "FreqShift_Approx_Prepare".

    /*
     * URLs for algorithm information:
     *     https://dsp.stackexchange.com/questions/124/how-to-implement-a-digital-oscillator (hint to recalc gain only from time to time)
     *     https://dspguru.com/dsp/howtos/how-to-create-oscillators-in-software/ (see complex oscillator)
     */

    /*
     *      *
     * Shift Down (shift == 1) => i = Q, q = I
     * [moves receive frequency to the right in the spectrum display]
     *
     * Shift Up   (shift == 0) => q = I, q = Q
     * [moves receive frequency to the right in the spectrum display]
     *
     */

    float32_t* i_buffer = dir == FREQ_SHIFT_UP? I_buffer : Q_buffer;
    float32_t* q_buffer = dir == FREQ_SHIFT_UP? Q_buffer : I_buffer;

    for(int i = 0; i < blockSize; i++)  {
        // generate local oscillator on-the-fly:  This takes a lot of processor time!
        float32_t Osc_Q = (confptr->Osc_Vect_Q * confptr->Osc_Cos) - (confptr->Osc_Vect_I * confptr->Osc_Sin);    // Q channel of oscillator
        float32_t Osc_I = (confptr->Osc_Vect_I * confptr->Osc_Cos) + (confptr->Osc_Vect_Q * confptr->Osc_Sin);    // I channel of oscillator

        // do actual frequency conversion
        float32_t q_temp = q_buffer[i];
        float32_t i_temp = i_buffer[i];   // save temporary copies of data
        q_buffer[i] = (q_temp * Osc_Q) - (i_temp * Osc_I);
        i_buffer[i] = (i_temp * Osc_Q) + (q_temp * Osc_I);  // multiply I/Q data by sine/cosine data to do translation
        confptr->Osc_Vect_Q = Osc_Q;
        confptr->Osc_Vect_I = Osc_I;
    }

    float32_t Osc_Gain = (3 - ((confptr->Osc_Vect_Q * confptr->Osc_Vect_Q) + (confptr->Osc_Vect_I * confptr->Osc_Vect_I)))/2;  // Amplitude control of oscillator
    // rotate vectors while maintaining constant oscillator amplitude
    confptr->Osc_Vect_Q = Osc_Gain * confptr->Osc_Vect_Q;
    confptr->Osc_Vect_I = Osc_Gain * confptr->Osc_Vect_I;

}

/**
 * Frequency shift using a just complex add and sub. Shifts by a quarter of the sample frequency. Best performance, single shift frequency.
 * @param confptr stores all configuration and operational data of the shift algorithm. It must have been configured using FreqShift_SinCos_Prepare before!
 * @param I_buffer incoming i data
 * @param Q_buffer incoming q data
 * @param blockSize size of data to be processed
 * @param dir dir == FREQ_SHIFT_UP moves receive frequency to the right in the spectrum, FREQ_SHIFT_DOWN opposite direction
 */
static void FreqShift_QuarterFs(float32_t* I_buffer, float32_t* Q_buffer, int16_t blockSize, int16_t dir)
{
    /**********************************************************************************
     *  Frequency translation by Fs/4 without multiplication
     *  Lyons (2011): chapter 13.1.2 page 646
     *  this is supposed to be much more efficient than a standard quadrature oscillator
     *  with precalculated sin waves
     *  Thanks, Clint, for pointing my interest to this method!, DD4WH 2016_12_28
     **********************************************************************************/

    /*
     *
     * Shift Down (shift == 1) => i = Q, q = I      *
     * [moves receive frequency to the right in the spectrum display]
     *
     * Shift Up   (shift == 0) => q = I, q = Q
     * [moves receive frequency to the right in the spectrum display]
     *
     */

    float32_t* i_buffer = dir == FREQ_SHIFT_UP? I_buffer : Q_buffer;
    float32_t* q_buffer = dir == FREQ_SHIFT_UP? Q_buffer : I_buffer;


    for(int i = 0; i < blockSize; i += 4)
    {   // xnew(0) =  xreal(0) + jximag(0)
        // leave as it is!
        // xnew(1) =  ximag(1) - jxreal(1)
        float32_t hh1 = q_buffer[i + 1];
        float32_t hh2 = - i_buffer[i + 1];
        i_buffer[i + 1] = hh1;
        q_buffer[i + 1] = hh2;
        // xnew(2) = -xreal(2) - jximag(2)
        hh1 = - i_buffer[i + 2];
        hh2 = - q_buffer[i + 2];
        i_buffer[i + 2] = hh1;
        q_buffer[i + 2] = hh2;
        // xnew(3) = -ximag(3) + jxreal(3)
        hh1 = - q_buffer[i + 3];
        hh2 = i_buffer[i + 3];
        i_buffer[i + 3] = hh1;
        q_buffer[i + 3] = hh2;
    }
}

/**
 * Frequency shift using the best available algorithm. Handles changes to the shift frequency on the fly. This is
 * the front end for all the shift algorithms. Sample rate is fixed to IQ_SAMPLE_RATE, max buffer is IQ_BLOCK_SIZE
 * It cannot be called twice at the same time (i.e. must not be used in code running in different interrupt levels
 * which may interrupt each other or mixed in normal code and interrupt code)
 *
 * @param I_buffer incoming i data
 * @param Q_buffer incoming q data
 * @param blockSize size of data to be processed
 * @param shift  > 0 SHIFT_UP moves receive frequency to the right in the spectrum, SHIFT_DOWN opposite direction
 */
void FreqShift(float32_t* i_buffer, float32_t* q_buffer, size_t blockSize, int32_t shift)
{
    // keeps the generated data for frequency conversion
    static int32_t conversion_freq = 0;
    static bool is_quarter_of_fs = false;

    static fs_nco_approx_t nco_approx;

    assert(blockSize <= IQ_BLOCK_SIZE);

    int32_t new_conversion_freq = abs(shift);
    if (conversion_freq != new_conversion_freq)
    {
        float32_t rate = new_conversion_freq / IQ_SAMPLE_RATE_F;

        // a shift of exactly a quarter of the sample rate needs no oscillator at all
        is_quarter_of_fs = rate == 0.25;

        conversion_freq = new_conversion_freq;

        FreqShift_Approx_Prepare(&nco_approx, new_conversion_freq, IQ_SAMPLE_RATE_F);
        // this algorithm works always, but takes more time
    }

    bool dir = shift > 0;
    if (is_quarter_of_fs == true)
    {
        FreqShift_QuarterFs(i_buffer, q_buffer, blockSize, dir);
    }
    else
    {
        FreqShift_Approx(&nco_approx, i_buffer, q_buffer, blockSize, dir);
    }
}

/**
 * v158: independent frequency shifter for the spectrum zoom path. FreqShift() keeps a single
 * static NCO (it is called with the translation frequency every audio block), so the zoom
 * centring (sidetone-sized offsets, CW marker) uses this second instance with its own state.
 * Phase continuity does not matter here (only FFT magnitudes are taken from its output).
 */
void FreqShiftZoom(float32_t* i_buffer, float32_t* q_buffer, size_t blockSize, int32_t shift)
{
    static int32_t conversion_freq = 0;
    static bool conversion_valid = false;
    static fs_nco_approx_t nco_approx;

    assert(blockSize <= IQ_BLOCK_SIZE);

    int32_t new_conversion_freq = abs(shift);
    if (!conversion_valid || conversion_freq != new_conversion_freq)
    {
        conversion_valid = true;
        conversion_freq = new_conversion_freq;
        FreqShift_Approx_Prepare(&nco_approx, (float32_t)new_conversion_freq, IQ_SAMPLE_RATE_F);
    }
    FreqShift_Approx(&nco_approx, i_buffer, q_buffer, blockSize, shift > 0);
}
