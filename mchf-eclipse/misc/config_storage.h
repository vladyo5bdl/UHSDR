/*  -*-  mode: c; tab-width: 4; indent-tabs-mode: t; c-basic-offset: 4; coding: utf-8  -*-  */
/************************************************************************************
**                                                                                 **
**                               mcHF QRP Transceiver                              **
**                             K Atanassov - M0NKA 2014                            **
**                                                                                 **
**---------------------------------------------------------------------------------**
**                                                                                 **
**  File name:                                                                     **
**  Description:                                                                   **
**  Last Modified:                                                                 **
**  Licence:        GNU GPLv3                                                      **
************************************************************************************/
#ifndef __CONFIG_STORAGE_H
#define __CONFIG_STORAGE_H

/* Max variables number
   ids 0..525 = classic config, 526..766 = flash fallback QSO logger (ui_handheld.c),
   767..778 = old direct FT8 MY INFO flash record (fallback read only),
   779..790 = FT8 MY INFO config variables (main storage, EEPROM_MYINFO_*),
   791..910 = CW keyer messages of the modern UI (6 slots x 40 chars = 120 words),
   911..912 = CW beacon slot/interval, 913 = backlight brightness, 914 = LCD gamma/contrast preset,
   915 = waterfall palette preset, 916 = scope colour, 917 = waterfall noise cleaning,
   918 = scope grid colour, 919 = centre/marker line colour (v150),
   920 = power_levels_v2 migration marker (v154),
   921..926 = CW MESSAGES repeat count per slot 0..5 (v182) */
#define NB_OF_VAR               (0x39F)


void ConfigStorage_Init(void);

uint16_t ConfigStorage_ReadVariable(uint16_t addr, uint16_t *value);
uint16_t ConfigStorage_WriteVariable(uint16_t addr, uint16_t value);

void ConfigStorage_CopyFlash2Serial(void);
void ConfigStorage_CopySerial2Flash(void);
/* full-config backup to / restore from the free last flash sector (flash-config radios) */
bool ConfigStorage_FlashBackupValid(void);
bool ConfigStorage_FlashBackupSave(void);
bool ConfigStorage_FlashBackupRestore(void);
/* UTC date/time of the stored backup as "DD.MM.YYYY HH:MM"; false when there is no valid backup */
bool ConfigStorage_FlashBackupDate(char* out, size_t n);

void ConfigStorage_CopySerial2RAMCache(void);
uint16_t ConfigStorage_CopyRAMCache2Serial(void);

uint16_t ConfigStorage_CopyArray2Serial(uint32_t Addr, const uint8_t *buffer, uint16_t length);
void ConfigStorage_CopySerial2Array(uint32_t Addr, uint8_t *buffer, uint16_t length);

#endif
