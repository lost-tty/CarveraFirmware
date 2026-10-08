/* mbed Microcontroller Library - FATDirHandle
 * Copyright (c) 2008, sford
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ff.h"
#include "FATDirHandle.h"
#include "FATFileSystem.h"

namespace mbed {

FATDirHandle::FATDirHandle(const DIR_t &the_dir) {
    dir = the_dir;
}

int FATDirHandle::closedir() {
    delete this;
    return 0;
}

struct dirent *FATDirHandle::readdir() {
    FILINFO finfo;
    FRESULT res = f_readdir(&dir, &finfo);
    if(res != 0 || finfo.fname[0]==0) {
        return NULL;
    }
    strncpy(cur_entry.d_name, finfo.fname, sizeof(cur_entry.d_name) - 1);
    cur_entry.d_name[sizeof(cur_entry.d_name) - 1] = '\0';
    cur_entry.d_isdir= (finfo.fattrib & AM_DIR);
    cur_entry.d_fsize= finfo.fsize;
    cur_entry.d_date = finfo.fdate;
    cur_entry.d_time = finfo.ftime;
    return &cur_entry;
}

void FATDirHandle::rewinddir() {
    f_readdir(&dir, NULL);
}

off_t FATDirHandle::telldir() {
    return dir.dptr;
}

void FATDirHandle::seekdir(off_t location) {
    FILINFO finfo;
    f_readdir(&dir, NULL);
    while((off_t)dir.dptr < location && f_readdir(&dir, &finfo) == FR_OK && finfo.fname[0] != 0) {
    }
}

}

