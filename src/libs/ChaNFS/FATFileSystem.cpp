/* mbed Microcontroller Library - FATFileSystem
 * Copyright (c) 2008, sford
 */

#include "FATFileSystem.h"

#include "mbed.h"

#include "rtc_time.h"
#include "FileSystemLike.h"
#include "FATFileHandle.h"
#include "FATDirHandle.h"
#include "ff.h"
//#include "Debug.h"
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <new>

DWORD get_fattime (void) {
    // return 999;
    time_t t_time = time(NULL);

    struct tm *timeinfo = localtime(&t_time);

    DWORD fat_time = ((timeinfo->tm_year - 80) << 25) |
                            ((timeinfo->tm_mon + 1) << 21) |
                            (timeinfo->tm_mday << 16) |
                            (timeinfo->tm_hour << 11) |
                            (timeinfo->tm_min << 5) |
                            (timeinfo->tm_sec >> 1);

    return fat_time;

}

namespace mbed {

#if FFSDEBUG_ENABLED
static const char *FR_ERRORS[] = {
    "FR_OK = 0",
    "FR_NOT_READY",
    "FR_NO_FILE",
    "FR_NO_PATH",
    "FR_INVALID_NAME",
    "FR_INVALID_DRIVE",
    "FR_DENIED",
    "FR_EXIST",
    "FR_RW_ERROR",
    "FR_WRITE_PROTECTED",
    "FR_NOT_ENABLED",
    "FR_NO_FILESYSTEM",
    "FR_INVALID_OBJECT",
    "FR_MKFS_ABORTED"
};
#endif

FATFileSystem *FATFileSystem::_ffs[FF_VOLUMES] = {0};

// FR_DENIED covers a full directory on create as well as a read-only entry
int fat_errno(FRESULT res) {
    switch (res) {
        case FR_OK:                 return 0;
        case FR_NO_FILE:
        case FR_NO_PATH:            return ENOENT;
        case FR_INVALID_NAME:
        case FR_INVALID_PARAMETER:  return EINVAL;
        case FR_DENIED:             return EACCES;
        case FR_EXIST:              return EEXIST;
        case FR_WRITE_PROTECTED:    return EROFS;
        case FR_NOT_READY:
        case FR_INVALID_DRIVE:
        case FR_NOT_ENABLED:
        case FR_NO_FILESYSTEM:      return ENODEV;
        case FR_TIMEOUT:
        case FR_LOCKED:             return EBUSY;
        case FR_NOT_ENOUGH_CORE:    return ENOMEM;
        case FR_TOO_MANY_OPEN_FILES: return EMFILE;
        default:                    return EIO;
    }
}

FATFileSystem::FATFileSystem(const char* n) : FileSystemLike(n) {
    FFSDEBUG("FATFileSystem(%s)\n", n);
    for(int i=0; i<FF_VOLUMES; i++) {
        if(_ffs[i] == 0) {
            _ffs[i] = this;
            _fsid = i;
            _volume[0] = '0' + i;
            _volume[1] = ':';
            _volume[2] = '\0';
            FFSDEBUG("Mounting [%s] on ffs drive [%d]\n", _name, _fsid);
            // FatFs needs it zeroed, and it may sit where nothing is zeroed at startup
            memset(&_fs, 0, sizeof(_fs));
            f_mount(&_fs, volume(), 0);
            return;
        }
    }
    error("Couldn't create %s in FATFileSystem::FATFileSystem\n",n);
}

FATFileSystem::~FATFileSystem() {
    for(int i=0; i<FF_VOLUMES; i++) {
        if(_ffs[i] == this) {
            _ffs[i] = 0;
            f_mount(NULL, volume(), 0);
        }
    }
}

FileHandle *FATFileSystem::open(const char* name, int flags) {
    FFSDEBUG("open(%s) on filesystem [%s], drv [%d]\n", name, _name, _fsid);
    char n[128];
    int len = snprintf(n, sizeof(n), "%d:/%s", _fsid, name);
    if(len < 0 || (size_t)len >= sizeof(n)) {
        errno = ENAMETOOLONG;
        return NULL;
    }

    /* POSIX flags -> FatFS open mode */
    BYTE openmode;
    if(flags & O_RDWR) {
        openmode = FA_READ|FA_WRITE;
    } else if(flags & O_WRONLY) {
        openmode = FA_WRITE;
    } else {
        openmode = FA_READ;
    }
    if(flags & O_CREAT) {
        if(flags & O_TRUNC) {
            openmode |= FA_CREATE_ALWAYS;
        } else {
            openmode |= FA_OPEN_ALWAYS;
        }
    }

    FATFileHandle *handle = new (std::nothrow) FATFileHandle(); // the FIL_t holds a sector buffer, too big for the stack
    if(handle == nullptr) {
        errno = ENOMEM;
        return NULL;
    }
    FRESULT res = f_open(&handle->file(), n, openmode);
    if(res) {
        FFSDEBUG("f_open('w') failed (%d, %s)\n", res, FR_ERRORS[res]);
        delete handle;
        errno = fat_errno(res);
        return NULL;
    }
    if(flags & O_APPEND) {
        f_lseek(&handle->file(), f_size(&handle->file()));
    }
    return handle;
}

int FATFileSystem::remove(const char *filename) {
    FRESULT res = f_unlink(filename);
    if(res) {
        FFSDEBUG("f_unlink() failed (%d, %s)\n", res, FR_ERRORS[res]);
        errno = fat_errno(res);
        return -1;
    }
    return 0;
}

int FATFileSystem::rename(const char *filename1, const char *filename2) {
    FRESULT res = f_rename(filename1, filename2);
    if(res) {
        FFSDEBUG("f_rename() failed (%d, %s)\n", res, FR_ERRORS[res]);
        errno = fat_errno(res);
        return -1;
    }
    return 0;
}

DirHandle *FATFileSystem::opendir(const char *name) {
    char n[128];
    int len = snprintf(n, sizeof(n), "%d:/%s", _fsid, name);
    if(len < 0 || (size_t)len >= sizeof(n)) {
        errno = ENAMETOOLONG;
        return NULL;
    }
    DIR_t dir;
    FRESULT res = f_opendir(&dir, n);
    if(res != 0) {
        errno = fat_errno(res);
        return NULL;
    }
    FATDirHandle *handle = new (std::nothrow) FATDirHandle(dir);
    if(handle == nullptr) {
        f_closedir(&dir);
        errno = ENOMEM;
        return NULL;
    }
    return handle;
}

int FATFileSystem::mkdir(const char *name, mode_t mode) {
    FRESULT res = f_mkdir(name);
    if(res) {
        errno = fat_errno(res);
        return -1;
    }
    return 0;
}

} // namespace mbed
