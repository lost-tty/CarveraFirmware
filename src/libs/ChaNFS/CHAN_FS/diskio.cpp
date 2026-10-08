/*-----------------------------------------------------------------------*/
/* Low level disk I/O module skeleton for FatFs     (C)ChaN, 2007        */
/*-----------------------------------------------------------------------*/
/* This is a stub disk I/O module that acts as front end of the existing */
/* disk I/O modules and attach it to FatFs module with common interface. */
/*-----------------------------------------------------------------------*/

#include "ff.h"
#include "diskio.h"
#include <stdlib.h>
#include "FATFileSystem.h"

#include "FreeRTOS.h"
#include "semphr.h"

DSTATUS disk_initialize(BYTE pdrv)
{
    return (DSTATUS)mbed::FATFileSystem::_ffs[pdrv]->disk_initialize();
}

DSTATUS disk_status(BYTE pdrv)
{
    return (DSTATUS)mbed::FATFileSystem::_ffs[pdrv]->disk_status();
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
    if(mbed::FATFileSystem::_ffs[pdrv]->disk_read((char *)buff, sector, count))
        return RES_PARERR;

    return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
    if(mbed::FATFileSystem::_ffs[pdrv]->disk_write((const char *)buff, sector, count))
        return RES_PARERR;

    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if(mbed::FATFileSystem::_ffs[pdrv] == NULL)
        return RES_NOTRDY;

    switch(cmd) {
        case CTRL_SYNC:
            return mbed::FATFileSystem::_ffs[pdrv]->disk_sync() ? RES_ERROR : RES_OK;
        case GET_SECTOR_COUNT: {
            int n = mbed::FATFileSystem::_ffs[pdrv]->disk_sectors();
            if(n <= 0)
                return RES_ERROR;

            *(LBA_t *)buff = n;
            return RES_OK;
        }
        case GET_BLOCK_SIZE:
            *(DWORD *)buff = 1;
            return RES_OK;
    }
    return RES_PARERR;
}

// one mutex per volume, and one more for FF_FS_LOCK
static StaticSemaphore_t mutex_store[FF_VOLUMES + 1];
static SemaphoreHandle_t mutex[FF_VOLUMES + 1];

int ff_mutex_create(int vol)
{
    mutex[vol] = xSemaphoreCreateMutexStatic(&mutex_store[vol]);
    return mutex[vol] != NULL;
}

void ff_mutex_delete(int vol)
{
    vSemaphoreDelete(mutex[vol]);
}

int ff_mutex_take(int vol)
{
    return xSemaphoreTake(mutex[vol], FF_FS_TIMEOUT) == pdTRUE;
}

void ff_mutex_give(int vol)
{
    xSemaphoreGive(mutex[vol]);
}

void *ff_memalloc(UINT size)
{
    return malloc(size);
}

void ff_memfree(void *p)
{
    free(p);
}
