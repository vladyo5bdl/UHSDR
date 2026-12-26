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
 **  Licence:       GNU GPLv3                                                      **
 ************************************************************************************/
#ifndef USE_HAL_DRIVER
    #define USE_HAL_DRIVER
#endif
#include "uhsdr_board.h"
#include <stdint.h>
#include "config_storage.h"
#include "ui_configuration.h"
#include "serial_eeprom.h"
#include "uhsdr_flash.h"
#include "ui_swclock.h"

static uint8_t config_ramcache[MAX_VAR_ADDR*2+2];


#ifdef USE_CONFIGSTORAGE_FLASH
void ConfigStorage_CopyFlash2RAMCache()
{
    uint16_t i, data;

    config_ramcache[0] = ts.ser_eeprom_type;
    config_ramcache[1] = ts.configstore_in_use;
    for(i=1; i <= MAX_VAR_ADDR; i++)
    {
        Flash_ReadVariable(i, &data);
        config_ramcache[i*2+1] = (uint8_t)((0x00FF)&data);
        data = data>>8;
        config_ramcache[i*2] = (uint8_t)((0x00FF)&data);
    }
    ts.configstore_in_use = CONFIGSTORE_IN_USE_RAMCACHE;
}
// copy data from flash storage to serial EEPROM
void ConfigStorage_CopyFlash2Serial(void)
{
    ConfigStorage_CopyFlash2RAMCache();
    ConfigStorage_CopyRAMCache2Serial();
}

// copy data from serial to virtual EEPROM
void ConfigStorage_CopySerial2Flash(void)
{
    uint16_t count;
    uint16_t data;

    for(count=1; count <= MAX_VAR_ADDR; count++)
    {
//        SerialEEPROM_ReadVariable(count, &data);
//        Flash_UpdateVariable(count, data);
        if (SerialEEPROM_ReadVariable(count, &data) == HAL_OK)
        {
            Flash_UpdateVariable(count, data);
        }
    }
}

/* ---- config backup for radios whose config lives in the internal flash ----------------
   The flash-emulated EEPROM keeps the configuration in two 16 KB pages (sectors 2 and 3,
   0x08008000..0x0800FFFF). "Backup Config" copies both config pages raw into the free last
   flash sector (sector 11 at 0x080E0000, above the firmware image) behind a small header
   (magic, version, size, FNV-1a hash). "Restore Config" validates the backup, erases and
   rewrites the two config pages and the caller reboots the radio. */
#define CONFIG_BACKUP_FLASH_ADDRESS  0x080E0000UL   /* free 128 KB sector 11 */
#define CONFIG_BACKUP_SECTOR         11
#define CONFIG_BACKUP_MAGIC          0x4B434142UL   /* "BACK" */
#define CONFIG_BACKUP_VERSION        2u             /* v2: header has 32 bytes and carries the UTC date/time */
#define CONFIG_BACKUP_HDR_WORDS      8u
#define CONFIG_BACKUP_HDR_SIZE       (CONFIG_BACKUP_HDR_WORDS * 4u)    /* 32 bytes */
#define CONFIG_BACKUP_SIZE           (2u * PAGE_SIZE)   /* both config pages: 32 KB */

static uint32_t ConfigStorage_BackupHash(const uint8_t* p, uint32_t len)
{
    uint32_t h = 2166136261u;                       /* FNV-1a */
    for (uint32_t i = 0; i < len; i++)
    {
        h ^= p[i];
        h *= 16777619u;
    }
    return h;
}

/* Optional built-in config image (personalised firmware build only): a 32 KB image of the two
   config pages (same layout as the flash-backup payload) linked into the firmware as const
   data, plus its FNV-1a hash and the date string shown in the menu. A build that provides the
   symbols (a generated ui_personal_cfg.c) gets it offered by "Restore Config" when no flash
   backup exists; normal builds leave the weak references undefined (NULL) and nothing changes. */
extern const uint8_t  ui_personal_cfg_image[] __attribute__((weak));
extern const uint32_t ui_personal_cfg_hash __attribute__((weak));
extern const char     ui_personal_cfg_date[] __attribute__((weak));

static bool ConfigStorage_EmbeddedCfgPresent(void)
{
    /* weak-undefined symbols resolve to address 0: the pointers are NULL in a normal build */
    const void* pimg = (const void*)ui_personal_cfg_image;
    const void* phash = (const void*)&ui_personal_cfg_hash;
    const void* pdate = (const void*)ui_personal_cfg_date;
    return pimg != NULL && phash != NULL && pdate != NULL;
}

/* date/time the backup was made (UTC clock): "DD.MM.YYYY HH:MM"; false when no valid backup
   (falls back to the built-in config image of a personalised build) */
bool ConfigStorage_FlashBackupDate(char* out, size_t n)
{
    if (out != NULL && n > 0) out[0] = 0;
    if (!ConfigStorage_FlashBackupValid())
    {
        if (ConfigStorage_EmbeddedCfgPresent())
        {
            if (out != NULL && n > 0) snprintf(out, n, "%s", ui_personal_cfg_date);
            return true;
        }
        return false;
    }
    const uint32_t* h = (const uint32_t*)CONFIG_BACKUP_FLASH_ADDRESS;
    const uint32_t w4 = h[4];
    const uint32_t w5 = h[5];
    const unsigned year = w4 & 0xFFFFu;
    const unsigned month = (w4 >> 16) & 0xFFu;
    const unsigned day = (w4 >> 24) & 0xFFu;
    const unsigned hour = w5 & 0xFFu;
    const unsigned minute = (w5 >> 8) & 0xFFu;
    if (out != NULL && n > 0)
    {
        snprintf(out, n, "%02u.%02u.%04u %02u:%02u", day, month, year, hour, minute);
    }
    return true;
}

bool ConfigStorage_FlashBackupValid(void)
{
    const uint32_t* h = (const uint32_t*)CONFIG_BACKUP_FLASH_ADDRESS;
    if (h[0] != CONFIG_BACKUP_MAGIC || h[1] != CONFIG_BACKUP_VERSION || h[2] != CONFIG_BACKUP_SIZE)
    {
        return false;
    }
    return h[3] == ConfigStorage_BackupHash((const uint8_t*)(CONFIG_BACKUP_FLASH_ADDRESS + CONFIG_BACKUP_HDR_SIZE), CONFIG_BACKUP_SIZE);
}

bool ConfigStorage_FlashBackupSave(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sectorError = 0;
    bool ok = true;
    uint16_t year = 0;
    uint8_t month = 0, day = 0, hour = 0, minute = 0, second = 0;

    UiSwClock_GetUtc(&year, &month, &day, &hour, &minute, &second);

    HAL_FLASH_Unlock();
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Sector = CONFIG_BACKUP_SECTOR;
    erase.NbSectors = 1;
    erase.VoltageRange = VOLTAGE_RANGE_3;
    if (HAL_FLASHEx_Erase(&erase, &sectorError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return false;
    }
    const uint32_t hdr[CONFIG_BACKUP_HDR_WORDS] = {
        CONFIG_BACKUP_MAGIC, CONFIG_BACKUP_VERSION, CONFIG_BACKUP_SIZE,
        ConfigStorage_BackupHash((const uint8_t*)EEPROM_START_ADDRESS, CONFIG_BACKUP_SIZE),
        ((uint32_t)year & 0xFFFFu) | ((uint32_t)month << 16) | ((uint32_t)day << 24),
        ((uint32_t)hour) | ((uint32_t)minute << 8) | ((uint32_t)second << 16),
        0, 0
    };
    for (uint32_t i = 0; i < CONFIG_BACKUP_HDR_WORDS && ok; i++)
    {
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CONFIG_BACKUP_FLASH_ADDRESS + i * 4u, hdr[i]) == HAL_OK;
    }
    const uint32_t* src = (const uint32_t*)EEPROM_START_ADDRESS;
    for (uint32_t i = 0; i < CONFIG_BACKUP_SIZE / 4u && ok; i++)
    {
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, CONFIG_BACKUP_FLASH_ADDRESS + CONFIG_BACKUP_HDR_SIZE + i * 4u, src[i]) == HAL_OK;
    }
    HAL_FLASH_Lock();
    return ok;
}

bool ConfigStorage_FlashBackupRestore(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sectorError = 0;
    bool ok = true;
    const uint8_t* payload = NULL;

    if (ConfigStorage_FlashBackupValid())
    {
        payload = (const uint8_t*)(CONFIG_BACKUP_FLASH_ADDRESS + CONFIG_BACKUP_HDR_SIZE);
    }
    else if (ConfigStorage_EmbeddedCfgPresent() && ConfigStorage_BackupHash(ui_personal_cfg_image, CONFIG_BACKUP_SIZE) == ui_personal_cfg_hash)
    {
        payload = ui_personal_cfg_image;            /* personalised build: built-in config image */
    }
    else
    {
        return false;
    }
    HAL_FLASH_Unlock();
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Sector = FLASH_SECTOR_2;                  /* config pages = sectors 2 and 3 */
    erase.NbSectors = 2;
    erase.VoltageRange = VOLTAGE_RANGE_3;
    if (HAL_FLASHEx_Erase(&erase, &sectorError) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return false;
    }
    const uint32_t* src = (const uint32_t*)payload;
    for (uint32_t i = 0; i < CONFIG_BACKUP_SIZE / 4u && ok; i++)
    {
        ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, EEPROM_START_ADDRESS + i * 4u, src[i]) == HAL_OK;
    }
    HAL_FLASH_Lock();
    return ok;
}

/**
 * verify data serial / virtual EEPROM
 * sets ts.configstore_in_use to CONFIGSTORE_IN_USE_ERROR if
 * it encounters a difference between flash and I2C
 * Used only for debugging
 */
static bool ConfigStorage_CheckSameContentSerialAndFlash(void)
{
    bool retval = true;
    for(uint16_t count=1; retval == true && count <= MAX_VAR_ADDR; count++)
    {
        uint16_t data1, data2;
//        SerialEEPROM_ReadVariable(count, &data1);
//        Flash_ReadVariable(count, &data2);
//        if(data1 != data2)
        if (SerialEEPROM_ReadVariable(count, &data1) == HAL_OK)
        {
            Flash_ReadVariable(count, &data2);
            if(data1 != data2)
            {
                retval = false;
                ts.configstore_in_use = CONFIGSTORE_IN_USE_ERROR; // mark data copy as faulty
            }
        }
        else
        {
            retval = false;
//            ts.configstore_in_use = CONFIGSTORE_IN_USE_ERROR; // mark data copy as faulty
        }
    }
    return retval;
}
#endif

//
// Interface for all EEPROM (ser/virt) functions and our code
//
// if configstore_in_use == 0 write/read to serial EEPROM,
// if its 0xAA use data in buffer
// otherwise use virtual EEPROM
uint16_t ConfigStorage_ReadVariable(uint16_t addr, uint16_t *value)
{
    uint16_t retval;
    switch(ts.configstore_in_use){
    case CONFIGSTORE_IN_USE_I2C:
        retval = SerialEEPROM_ReadVariable(addr, value);
        break;
    case CONFIGSTORE_IN_USE_FLASH:
    case SER_EEPROM_TOO_SMALL:
        retval = Flash_ReadVariable(addr, value);
        break;
    case CONFIGSTORE_IN_USE_RAMCACHE:
    {
        uint8_t lowbyte;
        uint8_t highbyte;
        uint16_t data;

        highbyte = config_ramcache[addr*2];
        lowbyte = config_ramcache[addr*2+1];
        data = lowbyte + (highbyte<<8);
        *value = data;
        retval = 0;
        break;
    }
    default:
        retval = 0;
    }
    return retval;
}

//*----------------------------------------------------------------------------
//* Function Name       : Write_EEPROM
//* Object              :
//* Object              :
//* Input Parameters    : addr to write to, 16 bit value as data
//* Output Parameters   : returns HAL_OK if OK, otherwise various error codes.
//*                       FLASH_ERROR_OPERATION is also returned if eeprom_in_use contains bogus values.
//* Functions called    :
//*----------------------------------------------------------------------------
uint16_t ConfigStorage_WriteVariable(uint16_t addr, uint16_t value)
{
    HAL_StatusTypeDef status = HAL_ERROR;
    /* v160: save progress (no-op unless the power-off screen installed a callback) */
    UiConfiguration_SaveProgressTick();
    if(ts.configstore_in_use == CONFIGSTORE_IN_USE_I2C)
    {
        SerialEEPROM_UpdateVariable(addr, value);
        status = HAL_OK;
    }
    else if(ts.configstore_in_use == CONFIGSTORE_IN_USE_FLASH)
    {
        status = (Flash_UpdateVariable(addr, value));
    }
    else if(ts.configstore_in_use == CONFIGSTORE_IN_USE_RAMCACHE)
    {
        /**
         * Was found that during saving settings,
         * first two cells was corrupted.
         * Just temp. protection...
         */
        if ( addr == 0 )
        {
            status = HAL_ERROR;
        }
        else
        {
            uint8_t lowbyte;
            uint8_t highbyte;

            lowbyte = (uint8_t)((0x00FF)&value);
            highbyte = (uint8_t)((0x00FF)&(value >> 8));
            config_ramcache[addr*2] = highbyte;
            config_ramcache[addr*2+1] = lowbyte;
            status = HAL_OK;
        }
    }
    return status;
}

void ConfigStorage_Init()
{
    // virtual Eeprom init
#ifdef USE_CONFIGSTORAGE_FLASH
    ts.ee_init_stat = Flash_Init(); // get status of EEPROM initialization
#else
    ts.ee_init_stat = HAL_ERROR; // get status of EEPROM initialization
#endif

    ts.configstore_in_use = ts.ee_init_stat == HAL_OK? CONFIGSTORE_IN_USE_FLASH: CONFIGSTORE_IN_USE_ERROR;
    // at this point, we have a working flash config storage (or not)

    ts.ser_eeprom_type = SerialEEPROM_Detect();

    // incompatible EEPROMs, no EEPROM at all, EEPROM to small
    if(SerialEEPROM_eepromTypeDescs[ts.ser_eeprom_type].supported == true)
    {
        // we read the "in use" signature here, first we use a 16 bit value to keep the error code if any
        // this was report in #857
        uint16_t ser_eeprom_in_use = SerialEEPROM_Get_UseStateInSignature();

        if(ser_eeprom_in_use == SER_EEPROM_NOT_IN_USE) // empty EEPROM
        {

#ifdef USE_CONFIGSTORAGE_FLASH
            // if we have a flash storage available, copy its contents into EEPROM
            if (ts.ee_init_stat == HAL_OK)
            {
                ts.configstore_in_use = CONFIGSTORE_IN_USE_FLASH;

                ConfigStorage_CopyFlash2Serial();               // copy data from virtual to serial EEPROM
                ConfigStorage_CheckSameContentSerialAndFlash();             // just 4 debug purposes
            }
#endif
            SerialEEPROM_Set_UseStateInSignature(SER_EEPROM_IN_USE);      // serial EEPROM in use now
        }
        else
        {
            // if larger than 255 I2C code reported an error
            if (ser_eeprom_in_use > 0x00ff)
            {
                ts.configstore_in_use = CONFIGSTORE_IN_USE_ERROR;
            }
            else
            {
                ts.configstore_in_use = CONFIGSTORE_IN_USE_I2C;
            }
        }
    }
}


void ConfigStorage_CopySerial2RAMCache()
{
    SerialEEPROM_24Cxx_ReadBulk(0, config_ramcache, MAX_VAR_ADDR*2+2, ts.ser_eeprom_type);

    config_ramcache[0] = ts.ser_eeprom_type;
    config_ramcache[1] = ts.configstore_in_use;

    ts.configstore_in_use = CONFIGSTORE_IN_USE_RAMCACHE;
}

uint16_t ConfigStorage_CopyRAMCache2Serial()
{
    // we start behind the signature, which we don't want to change
    uint16_t retval = SerialEEPROM_24Cxx_WriteBulk(2, config_ramcache+2, MAX_VAR_ADDR*2, ts.ser_eeprom_type);
    if (retval == HAL_OK)
    {
        ts.configstore_in_use = CONFIGSTORE_IN_USE_I2C;
    }
    return retval;
}

//copy array directly to serial EEPROM
uint16_t ConfigStorage_CopyArray2Serial(uint32_t Addr, const uint8_t *buffer, uint16_t length)
{
    uint16_t retval = HAL_OK;
    if(ts.configstore_in_use == CONFIGSTORE_IN_USE_I2C)
    {
        retval = SerialEEPROM_24Cxx_WriteBulk(Addr, buffer, length, ts.ser_eeprom_type);
    }

    return retval;
}

//read array directly from serial EEPROM
void ConfigStorage_CopySerial2Array(uint32_t Addr, uint8_t *buffer, uint16_t length)
{
    if(ts.configstore_in_use == CONFIGSTORE_IN_USE_I2C)
    {
        SerialEEPROM_24Cxx_ReadBulk(Addr, buffer, length, ts.ser_eeprom_type);
    }

}
