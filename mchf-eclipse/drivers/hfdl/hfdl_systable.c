/* HFDL ground station / frequency table (default system table, HFDL system table v52).
   Generated from dumphfdl etc/systable.conf (station id, name, assigned frequencies in Hz;
   the index in the frequency list is the HFDL frequency ID used in squitters). */
#include "hfdl_systable.h"

static const uint32_t hfdl_st_freqs[] = {
    21934000u, 17919000u, 13276000u, 11327000u, 10081000u, 8927000u, 6559000u, 5508000u,
    21937000u, 17919000u, 13324000u, 13312000u, 13276000u, 11348000u, 11312000u, 10027000u, 8936000u, 8912000u, 6565000u, 5514000u,
    17985000u, 15025000u, 11184000u, 8977000u, 6712000u, 5720000u, 3900000u,
    21931000u, 17919000u, 13276000u, 11387000u, 8912000u, 6661000u, 5652000u,
    17916000u, 13351000u, 10084000u, 8921000u, 6535000u, 5583000u,
    21949000u, 17928000u, 13270000u, 10066000u, 8825000u, 6535000u, 5655000u,
    11384000u, 10081000u, 8942000u, 8843000u, 6532000u, 5547000u, 3455000u, 2998000u,
    21949000u, 17922000u, 13321000u, 11321000u, 8834000u, 5529000u, 4681000u, 3016000u,
    21937000u, 21928000u, 17934000u, 17919000u, 11354000u, 10093000u, 10027000u, 8936000u, 8927000u, 6646000u, 5544000u, 5538000u, 5529000u, 4687000u, 4654000u, 3497000u, 3007000u, 2992000u, 2944000u,
    21931000u, 17958000u, 13342000u, 10060000u, 8939000u, 6619000u, 5502000u, 2941000u,
    17901000u, 13264000u, 10063000u, 8894000u, 6589000u, 5589000u,
    21997000u, 17916000u, 13315000u, 11318000u, 8957000u, 6628000u, 4660000u,
    21990000u, 17912000u, 13321000u, 10087000u, 8886000u, 6596000u, 5622000u,
    21982000u, 17967000u, 13312000u, 10030000u, 8885000u, 6646000u, 5544000u, 2986000u,
    21928000u, 17919000u, 13312000u, 11306000u, 8927000u, 6652000u, 5451000u,
    21955000u, 17928000u, 13303000u, 11348000u, 8948000u, 6529000u,
};

static const hfdl_station_t hfdl_stations[] = {
    { 1, "San Francisco, California", 0, 8 },
    { 2, "Molokai, Hawaii", 8, 12 },
    { 3, "Reykjavik, Iceland", 20, 7 },
    { 4, "Riverhead, New York", 27, 7 },
    { 5, "Auckland, New Zealand", 34, 6 },
    { 6, "Hat Yai, Thailand", 40, 7 },
    { 7, "Shannon, Ireland", 47, 8 },
    { 8, "Johannesburg, South Africa", 55, 8 },
    { 9, "Barrow, Alaska", 63, 19 },
    { 10, "Muan, South Korea", 82, 8 },
    { 11, "Albrook, Panama", 90, 6 },
    { 13, "Santa Cruz, Bolivia", 96, 7 },
    { 14, "Krasnoyarsk, Russia", 103, 7 },
    { 15, "Al Muharraq, Bahrain", 110, 8 },
    { 16, "Agana, Guam", 118, 7 },
    { 17, "Canarias, Spain", 125, 6 },
};
#define HFDL_STATION_N ((int)(sizeof(hfdl_stations)/sizeof(hfdl_stations[0])))

/* all assigned channel frequencies (Hz), ascending - tuning list */
static const uint32_t hfdl_channels[] = {
    2941000u, 2944000u, 2986000u, 2992000u, 2998000u, 3007000u, 3016000u, 3455000u,
    3497000u, 3900000u, 4654000u, 4660000u, 4681000u, 4687000u, 5451000u, 5502000u,
    5508000u, 5514000u, 5529000u, 5538000u, 5544000u, 5547000u, 5583000u, 5589000u,
    5622000u, 5652000u, 5655000u, 5720000u, 6529000u, 6532000u, 6535000u, 6559000u,
    6565000u, 6589000u, 6596000u, 6619000u, 6628000u, 6646000u, 6652000u, 6661000u,
    6712000u, 8825000u, 8834000u, 8843000u, 8885000u, 8886000u, 8894000u, 8912000u,
    8921000u, 8927000u, 8936000u, 8939000u, 8942000u, 8948000u, 8957000u, 8977000u,
    10027000u, 10030000u, 10060000u, 10063000u, 10066000u, 10081000u, 10084000u, 10087000u,
    10093000u, 11184000u, 11306000u, 11312000u, 11318000u, 11321000u, 11327000u, 11348000u,
    11354000u, 11384000u, 11387000u, 13264000u, 13270000u, 13276000u, 13303000u, 13312000u,
    13315000u, 13321000u, 13324000u, 13342000u, 13351000u, 15025000u, 17901000u, 17912000u,
    17916000u, 17919000u, 17922000u, 17928000u, 17934000u, 17958000u, 17967000u, 17985000u,
    21928000u, 21931000u, 21934000u, 21937000u, 21949000u, 21955000u, 21982000u, 21990000u,
    21997000u,
};
#define HFDL_CHANNEL_N ((int)(sizeof(hfdl_channels)/sizeof(hfdl_channels[0])))

const char* Hfdl_StationName(uint8_t id)
{
    for (int i = 0; i < HFDL_STATION_N; i++) if (hfdl_stations[i].id == id) return hfdl_stations[i].name;
    return 0;
}
const char* Hfdl_StationNameByIndex(int idx)
{
    if (idx < 0 || idx >= HFDL_STATION_N) return 0;
    return hfdl_stations[idx].name;
}
uint8_t Hfdl_StationIdByIndex(int idx)
{
    if (idx < 0 || idx >= HFDL_STATION_N) return 0;
    return hfdl_stations[idx].id;
}
int Hfdl_StationIndex(uint8_t id)
{
    for (int i = 0; i < HFDL_STATION_N; i++) if (hfdl_stations[i].id == id) return i;
    return -1;
}
uint32_t Hfdl_StationFreq(uint8_t id, int freq_id)
{
    int i = Hfdl_StationIndex(id);
    if (i < 0 || freq_id < 0 || freq_id >= hfdl_stations[i].freq_cnt) return 0;
    return hfdl_st_freqs[hfdl_stations[i].freq_off + freq_id];
}
int Hfdl_ChannelCount(void) { return HFDL_CHANNEL_N; }
uint32_t Hfdl_ChannelFreq(int idx)
{
    if (idx < 0 || idx >= HFDL_CHANNEL_N) return 0;
    return hfdl_channels[idx];
}

int Hfdl_ChannelStationCount(int idx)
{
    const uint32_t f = Hfdl_ChannelFreq(idx);
    int n = 0;
    if (f == 0) return 0;
    for (int s = 0; s < HFDL_STATION_N; s++) {
        for (int k = 0; k < hfdl_stations[s].freq_cnt; k++) {
            if (hfdl_st_freqs[hfdl_stations[s].freq_off + k] == f) { n++; break; }
        }
    }
    return n;
}

const char* Hfdl_ChannelStationName(int idx)
{
    const uint32_t f = Hfdl_ChannelFreq(idx);
    if (f == 0) return 0;
    for (int s = 0; s < HFDL_STATION_N; s++) {
        for (int k = 0; k < hfdl_stations[s].freq_cnt; k++) {
            if (hfdl_st_freqs[hfdl_stations[s].freq_off + k] == f) return hfdl_stations[s].name;
        }
    }
    return 0;
}

int Hfdl_StationCount(void) { return HFDL_STATION_N; }

/* approximate transmitter site coordinates (degrees) for the map view */
static const struct { uint8_t id; int16_t lat, lon; } hfdl_station_pos[] = {
    { 1, 37500, -122400 },   /* San Francisco */
    { 2, 21100, -157000 },   /* Molokai */
    { 3, 64100,  -21900 },   /* Reykjavik */
    { 4, 40900,  -72700 },   /* Riverhead */
    { 5, -37000, 174800 },   /* Auckland */
    { 6,   7000, 100500 },   /* Hat Yai */
    { 7, 52700,   -8900 },   /* Shannon */
    { 8, -26100,  28200 },   /* Johannesburg */
    { 9, 71300, -156800 },   /* Barrow */
    { 10, 35000, 126400 },   /* Muan */
    { 11,   900,  -79500 },  /* Albrook */
    { 13, -17800, -63200 },  /* Santa Cruz */
    { 14, 56000,  92900 },   /* Krasnoyarsk */
    { 15, 26300,  50600 },   /* Al Muharraq */
    { 16, 13500, 144800 },   /* Agana */
    { 17, 28000,  -15600 },  /* Canarias */
};

int Hfdl_StationLatLon(uint8_t id, float* lat, float* lon)
{
    for (int i = 0; i < (int)(sizeof(hfdl_station_pos) / sizeof(hfdl_station_pos[0])); i++) {
        if (hfdl_station_pos[i].id == id) {
            if (lat != 0) *lat = (float)hfdl_station_pos[i].lat / 1000.0f;
            if (lon != 0) *lon = (float)hfdl_station_pos[i].lon / 1000.0f;
            return 1;
        }
    }
    return 0;
}
