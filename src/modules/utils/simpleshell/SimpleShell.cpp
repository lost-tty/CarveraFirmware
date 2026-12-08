/*
    This file is part of Smoothie (http://smoothieware.org/). The motion control part is heavily based on Grbl (https://github.com/simen/grbl).
    Smoothie is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.
    Smoothie is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for more details.
    You should have received a copy of the GNU General Public License along with Smoothie. If not, see <http://www.gnu.org/licenses/>.
*/


#include "SimpleShell.h"

#include "rtc_time.h"
#include "libs/Kernel.h"
#include "libs/Watchdog.h"
#include "libs/nuts_bolts.h"
#include "libs/utils.h"
#include "libs/SerialMessage.h"
#include "modules/robot/MachineTask.h"
#include "libs/StreamOutput.h"
#include "libs/Logging.h"
#include "Conveyor.h"
#include "DirHandle.h"
#include "mri.h"
#include "version.h"
#include "AppendFileStream.h"
#include "FileStream.h"
#include "checksumm.h"
#include "Program.h"
#include "Script.h"
#include "modules/utils/player/Player.h"
#include "Gcode.h"
#include "Robot.h"
#include "GcodeDispatch.h"
#include "ConfigTable.h"
#include "SDFAT.h"
#include "md5.h"
#include "utils.h"
#include "system_LPC17xx.h"
#include "LPC17xx.h"
#include "FileTransfer.h"
#include "Frame.h"
#include "utils.h"

#include "mbed.h"

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

extern HeapRegion_t xHeapRegions[3];

#include <algorithm>
#include <malloc.h>
#include <mri.h>
#include <stdio.h>
#include <stdint.h>
#include <functional>
#include "PlayerTask.h"

extern "C" uint32_t  __end__;
extern "C" uint32_t  __malloc_free_list;



// support upload file type definition
#define FILETYPE	"lz"		//compressed by quicklz

// command lookup table
const SimpleShell::ptentry_t SimpleShell::commands_table[] = {
    {"ls",        &SimpleShell::ls_command,        "ls [-s] [-e] [folder] - list directory contents", SHELL},
    {"cd",        &SimpleShell::cd_command,        "cd folder - change directory"},
    {"pwd",       &SimpleShell::pwd_command,       "pwd - print current working directory", QUERY},
    {"cat",       &SimpleShell::cat_command,       "cat file [limit] [-e] [-d 10] - display file contents", SHELL},
    {"echo",      &SimpleShell::echo_command,      "echo text - display a line of text", QUERY},
    {"rm",        &SimpleShell::rm_command,        "rm file [-e] - remove a file", SHELL},
    {"mv",        &SimpleShell::mv_command,        "mv file newfile [-e] - move/rename a file"},
    {"mkdir",     &SimpleShell::mkdir_command,     "mkdir directory - create a new directory"},
    {"upload",    &SimpleShell::upload_command,    "upload filename - save incoming text to a file", SHELL},
    {"download",  &SimpleShell::download_command,  "download filename - download a file", SHELL},
    {"reset",     &SimpleShell::reset_command,     "reset [-f] - reboot the system, -f reboots at once"},
    {"dfu",       &SimpleShell::dfu_command,       "dfu - enter DFU boot loader mode"},
    {"break",     &SimpleShell::break_command,     "break - enter debugger"},
    {"help",      &SimpleShell::help_command,      "help - display available commands", QUERY},
    {"?",         &SimpleShell::help_command,      "? - display available commands", QUERY},
    {"ftype",     &SimpleShell::ftype_command,     "ftype file - display file type", QUERY},
    {"version",   &SimpleShell::version_command,   "version - display firmware version", QUERY},
    {"model",     &SimpleShell::model_command,     "model - display machine model", QUERY},
    {"mem",       &SimpleShell::mem_command,       "mem [-v] - display memory usage", QUERY},
    {"task",      &SimpleShell::task_command,      "task - display task information", QUERY},
    {"diagnose",  &SimpleShell::diagnose_command,  "diagnose - run system diagnostics", QUERY},
    {"remount",   &SimpleShell::remount_command,   "remount - remount the filesystem"},
    {"md5sum",    &SimpleShell::md5sum_command,    "md5sum file - compute MD5 checksum", QUERY},
    {"time",      &SimpleShell::time_command,      "time - display current time"},
    {"test",      &SimpleShell::test_command,      "test - run system tests"},
    {"config-get", &SimpleShell::config_get_command,
     "config-get sd|cache setting - read a setting", QUERY},
    {"config-set", &SimpleShell::config_set_command,
     "config-set sd|cache setting value - write a setting"},
    {"config",    &SimpleShell::config_command,    "config get|set key [value] - read or write a setting"},
    {"config-get-all", &SimpleShell::config_get_all_command,
     "config-get-all [sd|cache] - every setting", QUERY},
    {"config-restore", &SimpleShell::config_restore_command,
     "config-restore - the config from config.default"},
    {"config-default", &SimpleShell::config_default_command,
     "config-default - save the config as config.default"},

    // Unknown command sentinel
    {nullptr, nullptr, nullptr}
};

void SimpleShell::on_module_loaded()
{
}

SimpleShell::Registered *SimpleShell::registered = nullptr;
SimpleShell::RegisteredTable *SimpleShell::registered_tables = nullptr;

void SimpleShell::add_command(Registered &slot, const char *name, command_fn fn, void *context,
                              const char *help, Access access)
{
    slot.name = name;
    slot.command = fn;
    slot.context = context;
    slot.help = help;
    slot.access = access;
    slot.next = registered;
    registered = &slot;
}

void SimpleShell::add_commands(RegisteredTable &slot, const Command *cmds, void *context)
{
    slot.cmds = cmds;
    slot.context = context;
    slot.next = registered_tables;
    registered_tables = &slot;
}

void *SimpleShell::context_of(const char *cmd)
{
    for (const Registered *r = registered; r != nullptr; r = r->next) {
        if (strcasecmp(cmd, r->name) == 0)
            return r->context;
    }
    for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
        for (const Command *c = t->cmds; c->name != nullptr; ++c) {
            if (strcasecmp(cmd, c->name) == 0)
                return t->context;
        }
    }
    return nullptr;
}

bool SimpleShell::find(const char *cmd, Access &access) const
{
    for (const Registered *r = registered; r != nullptr; r = r->next) {
        if (strcasecmp(cmd, r->name) == 0) {
            access = r->access;
            return true;
        }
    }
    for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
        for (const Command *c = t->cmds; c->name != nullptr; ++c) {
            if (strcasecmp(cmd, c->name) == 0) {
                access = c->access;
                return true;
            }
        }
    }
    for (const ptentry_t *p = commands_table; p->command != nullptr; ++p) {
        if (strcasecmp(cmd, p->name) == 0) {
            access = p->access;
            return true;
        }
    }
    return false;
}

bool SimpleShell::parse_command(const char *cmd, std::string args, StreamOutput *stream)
{
    for (const Registered *r = registered; r != nullptr; r = r->next) {
        if (strcasecmp(cmd, r->name) == 0) {
            r->command(r->context, r->name, args, stream);
            return true;
        }
    }
    for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
        for (const Command *c = t->cmds; c->name != nullptr; ++c) {
            if (strcasecmp(cmd, c->name) == 0) {
                c->command(t->context, c->name, args, stream);
                return true;
            }
        }
    }
    for (const ptentry_t *p = commands_table; p->command != nullptr; ++p) {
        if (strcasecmp(cmd, p->name) == 0) {
            (this->*(p->command))(args, stream);
            return true;
        }
    }
    return false;
}

// When a new line is received, check if it is a command, and if it is, act upon it
// the single characters that act at once, from any console
bool SimpleShell::control_char(char c, StreamOutput *stream)
{
    switch (c) {
        case '?':
            THEKERNEL->send_query(stream, Frame::INFO);
            return true;
        case '*':
            THEKERNEL->send_diagnose(stream, Frame::INFO);
            return true;
        case 'X' - 'A' + 1: // ^X
            machine_task.abort(MANUAL, "stopped");
            printk("ALARM: Abort during cycle\n");
            return true;
        case 'Y' - 'A' + 1: // ^Y: stop continuous jog and ack
            machine_task.abort_jog();
            if (stream) stream->printf("^Y\n");
            return true;
        case 'Z' - 'A' + 1: // ^Z: keepalive for continuous jog
            machine_task.renew_jog(1000);
            return true;
        case '!':
            machine_task.hold(true);
            return true;
        case '~':
            machine_task.hold(false);
            return true;
    }
    return false;
}

void SimpleShell::run(const std::string &line, StreamOutput *stream)
{
    simpleshell.run_command(line, stream);
}

void SimpleShell::run_command(const std::string &line, StreamOutput *stream)
{
    SerialMessage new_message{stream, line, 0};
    string possible_command = line;

    size_t i = possible_command.find_first_not_of(" \t");
    if(i == string::npos) {
        return;
    }
    // ?, !, ~ and friends act the moment they arrive, from any console
    if(possible_command.find_first_not_of(" \t", i + 1) == string::npos && control_char(possible_command[i], stream)) return;
    if((!islower(possible_command[i]) && possible_command[i] != '$')
       || script::is_control(possible_command.c_str() + i)) {
        player_task.run_line(new_message);
        return;
    }
    if(possible_command[i] == '$' && i + 1 < possible_command.size()
       && (possible_command[i + 1] == 'F' || possible_command[i + 1] == 'O')
       && (i + 2 == possible_command.size() || possible_command[i + 2] == ' ' || possible_command[i + 2] == '\t')) {
        const char *mcode = possible_command[i + 1] == 'F' ? "M220" : "M223";
        player_task.run_line({stream, std::string(mcode) + possible_command.substr(i + 2), 0});
        return;
    }
    size_t end= possible_command.find_first_of(" \t", i);
    std::string word= possible_command.substr(i, end == string::npos ? string::npos : end - i);
    if(!player_task.on_task() && PlayerTask::on_player(word.c_str())) {
        player_task.run_command(line, stream);
        return;
    }

    // one frame for the command's output instead of one per printf
    StreamOutput::Gather gather(stream);

    // it is a grbl compatible command
    if(possible_command[0] == '$' && possible_command.size() >= 2) {
        switch(possible_command[1]) {
            case 'G':
            case 'I':
                parse_command("get", "state", new_message.stream);
                break;

            case 'X':
                machine_task.unlock(new_message.stream);
                break;

            case '#':
                parse_command("$#", "", new_message.stream);
                break;

            case 'H':
                gcode_dispatch.home(new_message.stream);
                break;

            case 'S':
                parse_command("switch", possible_command, new_message.stream);
                break;

            case 'J':
                shift_parameter(possible_command);
                parse_command("$J", possible_command, new_message.stream);
                break;

            default:
                new_message.stream->printf("error:Invalid statement\n");
                break;
        }

    }else{

        //new_message.stream->printf("Received %s\r\n", possible_command.c_str());
        string cmd = shift_parameter(possible_command);

        if (cmd.substr(0, 2) == "ok") {
            // probably an echo so ignore the whole line

        } else if(!parse_command(cmd.c_str(), possible_command, new_message.stream)) {
            new_message.stream->printf("error:Unsupported command - %s\n", cmd.c_str());
        }
    }
}

// Act upon an ls command
// Convert the first parameter into an absolute path, then list the files in that path
void SimpleShell::ls_command(string parameters, StreamOutput *stream)
{
    string path, opts;
    while (!parameters.empty()) {
        string s = shift_parameter(parameters);
        if (s.front() == '-') {
            opts.append(s);
        } else {
            path = s;
            if (!parameters.empty()) {
                path.append(" ");
                path.append(parameters);
            }
            break;
        }
    }

    path = absolute_from_relative(path, stream);

    DIR *d;
    struct dirent *p;
    struct tm timeinfo;
    char dirTmp[256];
    string chunk;              // entries are sent in LOAD_INFO frames, split on entry boundaries
    d = opendir(path.c_str());

    if (d != NULL) {
        while ((p = readdir(d)) != NULL) {
            if (p->d_name[0] == '.') {
                continue;
            }

            for (int i = 0; i < NAME_MAX; i++) {
                if (p->d_name[i] == ' ') p->d_name[i] = 0x01;
            }

            if (opts.find("-s", 0, 2) != string::npos) {
                get_fftime(p->d_date, p->d_time, &timeinfo);
                // Name, size, and date
                snprintf(dirTmp, sizeof(dirTmp), "%s%s %d %04d%02d%02d%02d%02d%02d\r\n",
                         string(p->d_name).c_str(), p->d_isdir ? "/" : "",
                         p->d_isdir ? 0 : p->d_fsize, timeinfo.tm_year + 1980, timeinfo.tm_mon, timeinfo.tm_mday,
                         timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
            } else {
                // Only name
                snprintf(dirTmp, sizeof(dirTmp), "%s%s\r\n", string(p->d_name).c_str(), p->d_isdir ? "/" : "");
            }

            if (chunk.size() + strlen(dirTmp) > 480) {
                stream->send(Frame::LOAD_INFO, chunk.data(), chunk.size());
                chunk.clear();
            }
            chunk.append(dirTmp);
        }
        closedir(d);

        if (!chunk.empty()) {
            stream->send(Frame::LOAD_INFO, chunk.data(), chunk.size());
        }
        stream->send(Frame::LOAD_FINISH, "Load directory finished.\r\n", 26);
    } else {
        stream->send(Frame::LOAD_ERROR, "Could not open directory!\r\n", 27);
    }
}

extern SDFAT mounter;

void SimpleShell::remount_command( string parameters, StreamOutput *stream )
{
    mounter.remount();
    stream->printf("remounted\r\n");
}

// a suspended job is not active but still reads on from its file
bool SimpleShell::being_played(const string &path, StreamOutput *stream)
{
    Program::Guard g;
    if(!program.playing() || path != program.job_name())
        return false;

    stream->printf("error:%s is being played\r\n", path.c_str());
    return true;
}

// Delete a file
void SimpleShell::rm_command( string parameters, StreamOutput *stream )
{
    string path = absolute_from_relative(shift_parameter( parameters ), stream);
    if(being_played(path, stream)) return;
    string md5_path = change_to_md5_path(path);
    string lz_path = change_to_lz_path(path);

    string toRemove = absolute_from_relative(path, stream);
    int s = remove(toRemove.c_str());
    if (s != 0) {
    	stream->printf("Could not delete %s \r\n", toRemove.c_str());
    	stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
    } else {
    	remove(absolute_from_relative(md5_path, stream).c_str());
    	remove(absolute_from_relative(lz_path, stream).c_str());
    	player_task.file_changed(toRemove.c_str());
    	stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
    }
}

// Rename a file
void SimpleShell::mv_command( string parameters, StreamOutput *stream )
{
    string from = absolute_from_relative(shift_parameter( parameters ), stream);
    string md5_from = change_to_md5_path(from);
    string lz_from = change_to_lz_path(from);
    string to = absolute_from_relative(shift_parameter(parameters), stream);
    if(being_played(from, stream) || being_played(to, stream)) return;
    string md5_to = change_to_md5_path(to);
    string lz_to = change_to_lz_path(to);

    int s = rename(from.c_str(), to.c_str());
    if (s != 0)  {
    	stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
    	stream->printf("Could not rename %s to %s\r\n", from.c_str(), to.c_str());
    } else  {
    	rename(md5_from.c_str(), md5_to.c_str());
        rename(lz_from.c_str(), lz_to.c_str());
        player_task.file_changed(from.c_str());
        player_task.file_changed(to.c_str());
        stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
		stream->printf("renamed %s to %s\r\n", from.c_str(), to.c_str());
    }
}

// Create a new directory
void SimpleShell::mkdir_command( string parameters, StreamOutput *stream )
{
    string path = absolute_from_relative(shift_parameter( parameters ), stream);
    string md5_path = change_to_md5_path(path);
    string lz_path = change_to_lz_path(path);

    int result = mkdir(path.c_str(), 0);
    if (result != 0) {
    	stream->send(Frame::LOAD_ERROR, "ok\r\n", 4);
    	stream->printf("could not create directory %s\r\n", path.c_str());
    } else {
    	mkdir(md5_path.c_str(), 0);
		mkdir(lz_path.c_str(), 0);
		stream->send(Frame::LOAD_FINISH, "ok\r\n", 4);
        stream->printf("created directory %s\r\n", path.c_str());
    }
}

// Change current absolute path to provided path
void SimpleShell::cd_command( string parameters, StreamOutput *stream )
{
    string folder = absolute_from_relative( parameters, stream );

    DIR *d;
    d = opendir(folder.c_str());
    if (d == NULL) {
        stream->printf("Could not open directory %s \r\n", folder.c_str() );
    } else {
        stream->set_cwd(folder);
        closedir(d);
    }
}

// Responds with the present working directory
void SimpleShell::pwd_command( string parameters, StreamOutput *stream )
{
    stream->printf("%s\r\n", stream->cwd().c_str());
}

// Output the contents of a file, first parameter is the filename, second is the limit ( in number of lines to output )
void SimpleShell::cat_command( string parameters, StreamOutput *stream )
{
    // Get parameters ( filename and line limit )
    string filename = absolute_from_relative(shift_parameter(parameters), stream);
    int limit = -1;
    int delay= 0;
    // parse parameters
    while (parameters != "") {
    	string s = shift_parameter(parameters);
        if ( s == "-d" ) {
            string d = shift_parameter(parameters);
            char *e = NULL;
            delay = strtol(d.c_str(), &e, 10);
            if (e <= d.c_str()) {
                delay = 0;

            }
        } else if (s != "") {
            char *e = NULL;
            limit = strtol(s.c_str(), &e, 10);
            if (e <= s.c_str())
                limit = -1;
        }
    }


    // we have been asked to delay before cat, probably to allow time to issue upload command
    if (delay > 0) {
        delay_ms(delay * 1000);
    }

    // Open file
    FILE *lp = fopen(filename.c_str(), "r");
    if (lp == NULL) {
        stream->printf("File not found: %s\r\n", filename.c_str());
        return;
    }
    // string buffer;
    char buffer[192];
    memset(buffer, 0, sizeof(buffer));
    int c;
    int newlines = 0;
    int charcnt = 0;

    while ((c = fgetc (lp)) != EOF) {
    	buffer[charcnt] = c;
        if (c == '\n') newlines ++;
        // buffer.append((char *)&c, 1);
        charcnt ++;
        if (charcnt > 190) {
            stream->send(Frame::INFO, buffer, charcnt);
            memset(buffer, 0, sizeof(buffer));
            charcnt = 0;
        }
        if ( newlines == limit ) {
            break;
        }
    };
    fclose(lp);
    lp = NULL;

    // send last line
    // if (buffer.size() > 0) {
    if (charcnt > 0) {
    	stream->send(Frame::INFO, buffer, charcnt);
    }
}

// echo commands
void SimpleShell::echo_command( string parameters, StreamOutput *stream )
{
    //send to all streams
    printk("echo: %s\r\n", parameters.c_str());
}

// show free memory
#define heapBLOCK_ALLOCATED_BITMASK    ( ( ( size_t ) 1 ) << ( ( sizeof( size_t ) * heapBITS_PER_BYTE ) - 1 ) )
#define heapBITS_PER_BYTE         ( ( size_t ) 8 )
typedef struct A_BLOCK_LINK
{
    struct A_BLOCK_LINK * pxNextFreeBlock;
    size_t xBlockSize;
} BlockLink_t;

// sort tasks by id
static void by_task_number(TaskStatus_t *tasks, UBaseType_t n)
{
    std::sort(tasks, tasks + n, [](const TaskStatus_t &a, const TaskStatus_t &b) {
        return a.xTaskNumber < b.xTaskNumber;
    });
}

void SimpleShell::mem_command(string parameters, StreamOutput *stream)
{
    bool verbose = shift_parameter(parameters).find_first_of("Vv") != string::npos;

    HeapStats_t heapStats;

    vPortGetHeapStats(&heapStats);

    size_t total_heap_size = 0;
    const size_t MAX_BLOCK_SIZE = 0xFFFFF; // Define a maximum reasonable block size

    // Print memory map header
    stream->printf("Memory Map:\r\n");
    stream->printf("Region    Start Address      Size (bytes)\r\n");

    for (int i = 0; xHeapRegions[i].pucStartAddress != NULL; i++) {
        total_heap_size += xHeapRegions[i].xSizeInBytes;
        stream->printf("%d         0x%08X        %lu bytes\r\n",
                       i,
                       (unsigned int)xHeapRegions[i].pucStartAddress,
                       xHeapRegions[i].xSizeInBytes);

        if (verbose) {
            stream->printf("  Block details for Region %d:\r\n", i);

            uint8_t* currentBlock = xHeapRegions[i].pucStartAddress;
            while (currentBlock < xHeapRegions[i].pucStartAddress + xHeapRegions[i].xSizeInBytes) {
                BlockLink_t* pxBlock = (BlockLink_t*)currentBlock;

                size_t blockSize = pxBlock->xBlockSize & ~heapBLOCK_ALLOCATED_BITMASK;
                bool isFree = (pxBlock->xBlockSize & heapBLOCK_ALLOCATED_BITMASK) == 0;

                if (blockSize == 0 || blockSize > MAX_BLOCK_SIZE) {
                    break;
                }

                stream->printf("    Block at 0x%08X, %s Size: %lu bytes\r\n", 
                               (unsigned int)currentBlock,
                               isFree ? "FREE" : "    ",
                               blockSize);

                currentBlock += blockSize;
            }
        }
    }

    stream->printf("\nTotal Heap Size: %lu bytes\r\n", total_heap_size);
    stream->printf("Free Heap: %lu bytes\r\n", heapStats.xAvailableHeapSpaceInBytes);
    stream->printf("Used Heap: %lu bytes\r\n", total_heap_size - heapStats.xAvailableHeapSpaceInBytes);

    if (verbose) {
        stream->printf("Minimum Ever Free Heap: %lu bytes\r\n", heapStats.xMinimumEverFreeBytesRemaining);
        stream->printf("Largest Free Block: %lu bytes\r\n", heapStats.xSizeOfLargestFreeBlockInBytes);
        stream->printf("Smallest Free Block: %lu bytes\r\n", heapStats.xSizeOfSmallestFreeBlockInBytes);
        stream->printf("Number of Free Blocks: %lu\r\n", heapStats.xNumberOfFreeBlocks);
        stream->printf("Successful Allocations: %lu\r\n", heapStats.xNumberOfSuccessfulAllocations);
        stream->printf("Successful Frees: %lu\r\n", heapStats.xNumberOfSuccessfulFrees);
    }

    stream->printf("Block size: %u bytes\n", sizeof(Block));
    UBaseType_t count= uxTaskGetNumberOfTasks();
    TaskStatus_t *tasks= (TaskStatus_t *)pvPortMalloc(count * sizeof(TaskStatus_t));
    if(tasks == NULL)
        return;

    count= uxTaskGetSystemState(tasks, count, NULL);
    by_task_number(tasks, count);
    for (UBaseType_t i = 0; i < count; i++) {
        stream->printf("%s stack unused at worst: %lu bytes\r\n", tasks[i].pcTaskName,
                       (unsigned long)tasks[i].usStackHighWaterMark * sizeof(StackType_t));
    }
    vPortFree(tasks);
}

const char* getTaskStateString(eTaskState state)
{
    switch (state)
    {
        case eRunning:   return "Running";
        case eReady:     return "Ready";
        case eBlocked:   return "Blocked";
        case eSuspended: return "Suspended";
        case eDeleted:   return "Deleted";
        default:         return "Invalid";
    }
}

void SimpleShell::task_command(string parameters, StreamOutput *stream)
{
    UBaseType_t taskCount = uxTaskGetNumberOfTasks();

    // Allocate memory for task status information
    TaskStatus_t *taskStatusArray = (TaskStatus_t *)pvPortMalloc(taskCount * sizeof(TaskStatus_t));
    if (taskStatusArray == NULL)
    {
        stream->printf("Failed to allocate memory for task status array.\r\n");
        return;
    }

    // Get task status information
    uint32_t total= 0;
    UBaseType_t tasksFetched = uxTaskGetSystemState(taskStatusArray, taskCount, &total);
    by_task_number(taskStatusArray, tasksFetched);

    // the share of the CPU each task had since the last `task`: run it once before and once
    // during whatever is slow, and the second answer is about exactly that stretch
    static uint32_t last_run[8]= {0};
    static uint32_t last_total= 0;
    uint32_t span= total - last_total;
    last_total= total;

    stream->printf("Tasks (%lu):\r\n", (unsigned long)tasksFetched);
    for (UBaseType_t i = 0; i < tasksFetched; i++)
    {
        TaskStatus_t *t = &taskStatusArray[i];
        uint32_t n = t->xTaskNumber;
        uint32_t tenths = 0;
        bool has_cpu = false;
        if (n < 8) {
            uint32_t delta = t->ulRunTimeCounter - last_run[n];
            last_run[n] = t->ulRunTimeCounter;
            if (span > 0) {
                tenths = (uint32_t)(((uint64_t)delta * 1000) / span);
                has_cpu = true;
            }
        }
        char line[96];
        int len = snprintf(line, sizeof(line), "%lu %-8s %-9s p%lu stk=%4luB",
                           (unsigned long)n, t->pcTaskName, getTaskStateString(t->eCurrentState),
                           (unsigned long)t->uxCurrentPriority,
                           (unsigned long)t->usStackHighWaterMark * sizeof(StackType_t));
        if (has_cpu && len > 0 && (size_t)len < sizeof(line))
            len += snprintf(line + len, sizeof(line) - len, " %2lu.%lu%%",
                            (unsigned long)(tenths / 10), (unsigned long)(tenths % 10));
        if (t->eCurrentState != eRunning && len > 0 && (size_t)len < sizeof(line)) {
            const uint32_t *top = *(const uint32_t * const *)t->xHandle;
            unsigned long pc = configSAVED_PC(top), lr = configSAVED_LR(top);
            if (pc != 0)
                snprintf(line + len, sizeof(line) - len, " pc=%08lx lr=%08lx", pc, lr);
        }
        stream->printf("%s\r\n", line);
    }

    // Free allocated memory
    vPortFree(taskStatusArray);
}

static uint32_t getDeviceType()
{
#define IAP_LOCATION 0x1FFF1FF1
    uint32_t command[1];
    uint32_t result[5];
    typedef void (*IAP)(uint32_t *, uint32_t *);
    IAP iap = (IAP) IAP_LOCATION;

    __disable_irq();

    command[0] = 54;
    iap(command, result);

    __enable_irq();

    return result[1];
}


// get network config
void SimpleShell::time_command( string parameters, StreamOutput *stream)
{
    if (!parameters.empty() ) {
    	time_t new_time = strtol(parameters.c_str(), NULL, 10);
    	set_time(new_time);
    } else {
        time_t old_time = time(NULL);
        struct tm *timeinfo = localtime(&old_time);
        char buffer[80];

        // Format the time as "YYYY-MM-DD HH:MM:SS"
        strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", timeinfo);
        stream->printf("time = %s\n", buffer);
    }
}

// diagnose command
void SimpleShell::diagnose_command( string parameters, StreamOutput *stream)
{
    THEKERNEL->send_diagnose(stream, Frame::DIAG);
}

// Print the types of files we support for uploading
void SimpleShell::ftype_command( string parameters, StreamOutput *stream )
{
	stream->printf("ftype = %s\n", FILETYPE);
}

void SimpleShell::version_command( string parameters, StreamOutput *stream )
{
	stream->printf("version = %s\n", VERSION);
}

void SimpleShell::model_command( string parameters, StreamOutput *stream )
{
	// model, model id, feature bits (bit 2: ATC), wireless probe address
	stream->printf("model = %s, %d, %d, %d\n", "C1", 1, 4, 0);
}

// Reset the system
void SimpleShell::reset_command( string parameters, StreamOutput *stream)
{
    if(parameters.find("-f") == string::npos) {
        uint8_t state= THEKERNEL->get_state();
        bool safe= state == IDLE || state == ALARM || state == SLEEP;
        if(!safe) {
            stream->printf("error:machine is %s, abort it first or reset -f\r\n",
                           state == HOLD || state == SUSPEND ? "paused" : "busy");
            return;
        }
    }
    stream->printf("Rebooting machine...\r\n");
    machine_task.halt(MANUAL, "reset");
    system_reset(false);
}

// go into dfu boot mode
void SimpleShell::dfu_command( string parameters, StreamOutput *stream)
{
    stream->printf("Entering boot mode...\r\n");
    system_reset(true);
}

// Break out into the MRI debugging system
void SimpleShell::break_command( string parameters, StreamOutput *stream)
{
    stream->printf("Entering MRI debug mode...\r\n");
    __debugbreak();
}

void SimpleShell::md5sum_command( string parameters, StreamOutput *stream )
{
	string filename = absolute_from_relative(parameters, stream);

	// Open file
	FILE *lp = fopen(filename.c_str(), "r");
	if (lp == NULL) {
		stream->printf("File not found: %s\r\n", filename.c_str());
		return;
	}
	MD5 md5;
	int n;
	while ((n = transfer.hash_piece(lp, md5, this)) > 0) {}

	if (n < 0)
		stream->printf("error: could not read %s\n", filename.c_str());
	else
		stream->printf("%s %s\n", md5.finalize().hexdigest().c_str(), filename.c_str());

	fclose(lp);

}

// runs several types of test on the mechanisms
void SimpleShell::test_command( string parameters, StreamOutput *stream)
{
    string what = shift_parameter( parameters );

    if (what == "raw") {
        // issues raw steps to the specified axis usage: axis steps steps/sec
        string axis = shift_parameter( parameters );
        string stepstr = shift_parameter( parameters );
        string stepspersec = shift_parameter( parameters );
        if(axis.empty() || stepstr.empty() || stepspersec.empty()) {
            stream->printf("error: Need axis steps steps/sec\n");
            return;
        }

        char ax= toupper(axis[0]);
        uint8_t a= ax >= 'X' ? ax - 'X' : ax - 'A' + 3;
        int steps= strtol(stepstr.c_str(), NULL, 10);
        bool dir= steps >= 0;
        steps= std::abs(steps);

        std::string err;
        if(!THEROBOT.step_motor(a, dir, steps, strtol(stepspersec.c_str(), NULL, 10), err)) {
            stream->printf("error: %s\n", err.c_str());
        }

    }else {
        stream->printf("usage: test raw axis steps steps/sec\n");
        stream->printf(" jog, square and circle are macros:"
                       " o<test_square> call [size] [feed] [times]\n");
    }
}

void SimpleShell::help_command(string parameters, StreamOutput *stream)
{
    stream->printf("Commands:\r\n");
    const char *last = "";
    while (true) {
        const char *name = nullptr, *help = nullptr;
        auto consider = [&](const char *n, const char *h) {
            if (h == nullptr)
                return;
            if (strcasecmp(n, last) > 0 && (name == nullptr || strcasecmp(n, name) < 0)) {
                name = n;
                help = h;
            }
        };
        for (const ptentry_t *cmd = commands_table; cmd->name != nullptr; ++cmd) {
            consider(cmd->name, cmd->help);
        }
        for (const Registered *r = registered; r != nullptr; r = r->next) {
            consider(r->name, r->help);
        }
        for (const RegisteredTable *t = registered_tables; t != nullptr; t = t->next) {
            for (const Command *c = t->cmds; c->name != nullptr; ++c) {
                consider(c->name, c->help);
            }
        }
        if (name == nullptr)
            return;

        stream->printf("%s\r\n", help);
        last = name;
    }
}

static const char *const config_path = SimpleShell::CONFIG_PATH;

// Skips the rest of a line longer than the read buffer, so its tail is not read as a line.
static void skip_long_line(FILE *fp, const char *line)
{
    size_t n = strlen(line);
    if (n == 0 || line[n - 1] == '\n') return;
    int c;
    while ((c = fgetc(fp)) != '\n' && c != EOF) { }
}

// Reads key's value from path, tokenized as the loader does. The last line wins.
static bool file_value(const char *path, const string &key, string &value)
{
    FILE *fp = fopen(path, "r");
    if (fp == nullptr) return false;
    char line[132];
    bool found = false;
    while (fgets(line, sizeof(line), fp) != nullptr) {
        skip_long_line(fp, line);
        size_t bk = strspn(line, " \t");
        if (line[bk] == '#') continue;
        size_t ek = bk + strcspn(line + bk, " \t\r\n");
        if (key.compare(0, string::npos, line + bk, ek - bk) != 0) continue;
        size_t bv = ek + strspn(line + ek, " \t");
        size_t ev = bv + strcspn(line + bv, " \t\r\n#");
        if (ev == bv) continue;
        value.assign(line + bv, ev - bv);
        found = true;
    }
    fclose(fp);
    return found;
}

// MakeraStudio's config-get and config-set. MakeraStudio parses these replies verbatim.
void SimpleShell::config_get_command(string parameters, StreamOutput *stream)
{
    string source = shift_parameter(parameters);
    string setting = shift_parameter(parameters);
    if (setting.empty()) {
        char buf[64];
        string value;
        if (ConfigTable::get(source.c_str(), buf, sizeof(buf))) {
            stream->printf("cached: %s is set to %s\r\n", source.c_str(), buf);
        } else if (file_value(config_path, source, value)) {
            stream->printf("cached: %s is set to %s\r\n", source.c_str(), value.c_str());
        } else {
            stream->printf("cached: %s is not in config\r\n", source.c_str());
        }
        return;
    }
    if (source != "sd") {
        stream->printf("%s source does not exist\r\n", source.c_str());
        return;
    }
    string value;
    if (file_value(config_path, setting, value)) {
        stream->printf("sd: %s is set to %s\r\n", setting.c_str(), value.c_str());
    } else {
        stream->printf("sd: %s is not in config\r\n", setting.c_str());
    }
}

// Any key is accepted: config.txt also holds MakeraStudio's own settings.
void SimpleShell::config_set_command(string parameters, StreamOutput *stream)
{
    string source = shift_parameter(parameters);
    string setting = shift_parameter(parameters);
    string value = shift_parameter(parameters);
    if (source.empty() || setting.empty() || value.empty()) {
        stream->printf("Usage: config-set source setting value # where source is sd, "
                       "setting is the key and value is the new value\r\n");
        return;
    }
    if (source != "sd") {
        stream->printf("%s source does not exist\r\n", source.c_str());
        return;
    }
    if (!ConfigTable::set(config_path, setting.c_str(), value.c_str())) {
        stream->printf("sd: %s could not be written\r\n", setting.c_str());
        return;
    }
    stream->printf("sd: %s has been set to %s\r\n", setting.c_str(), value.c_str());
}

// Calls fn(key, value) for each key line of path, tokenized as the loader does.
template<class Fn> static void each_file_line(const char *path, Fn fn)
{
    FILE *fp = fopen(path, "r");
    if (fp == nullptr) return;
    char line[132];
    while (fgets(line, sizeof(line), fp) != nullptr) {
        skip_long_line(fp, line);
        size_t bk = strspn(line, " \t");
        if (line[bk] == '#' || line[bk] == '\0') continue;
        size_t ek = bk + strcspn(line + bk, " \t\r\n");
        size_t bv = ek + strspn(line + ek, " \t");
        size_t ev = bv + strcspn(line + bv, " \t\r\n#");
        if (ek == bk || ev == bv) continue;
        line[ek] = '\0';
        line[ev] = '\0';
        fn(line + bk, line + bv);
    }
    fclose(fp);
}

// Prints "key = value", adding " (default: x)" when the value differs from the default.
static void print_key(StreamOutput *stream, const char *name, const ConfigTable::Group *g,
    const ConfigTable::Key *k)
{
    char value[64], dflt[64];
    ConfigTable::format(g, k, value, sizeof(value));
    ConfigTable::format_default(g, k, dflt, sizeof(dflt));
    if (strcmp(value, dflt) != 0) {
        stream->printf("%s = %s (default: %s)\n", name, value, dflt);
    } else {
        stream->printf("%s = %s\n", name, value);
    }
}

static void list_key(const char *name, const ConfigTable::Group *g, const ConfigTable::Key *k,
    void *user)
{
    print_key((StreamOutput *)user, name, g, k);
}

static void config_get(const string &key, StreamOutput *stream)
{
    string value;
    const ConfigTable::Group *g; const ConfigTable::Key *k;
    if (ConfigTable::find(key.c_str(), &g, &k)) {
        if (!ConfigTable::build(config_path)) {
            stream->printf("error:out of memory\n");
            return;
        }
        print_key(stream, key.c_str(), g, k);
        ConfigTable::release();
    } else if (file_value(config_path, key, value)) {
        stream->printf("%s = %s\n", key.c_str(), value.c_str());
    } else {
        stream->printf("%s is not in config\n", key.c_str());
    }
}

static void config_set(const string &key, const string &value, StreamOutput *stream)
{
    if (!ConfigTable::set(config_path, key.c_str(), value.c_str())) {
        stream->printf("%s could not be written\n", key.c_str());
        return;
    }
    config_get(key, stream);
}

static void config_reset(const string &key, StreamOutput *stream)
{
    string value;
    bool in_file = file_value(config_path, key, value);
    if (in_file && !ConfigTable::unset(config_path, key.c_str())) {
        stream->printf("%s could not be removed\n", key.c_str());
        return;
    }
    const ConfigTable::Group *g; const ConfigTable::Key *k;
    if (ConfigTable::find(key.c_str(), &g, &k)) {
        config_get(key, stream);
    } else if (in_file) {
        stream->printf("%s removed from config.txt\n", key.c_str());
    } else {
        stream->printf("%s is not in config\n", key.c_str());
    }
}

// config list | get <key> | set <key> <value> | reset <key>
void SimpleShell::config_command(string parameters, StreamOutput *stream)
{
    string sub = shift_parameter(parameters);
    string key = shift_parameter(parameters);
    string value = shift_parameter(parameters);
    if (sub == "get" && !key.empty()) {
        config_get(key, stream);
        return;
    }
    if (sub == "set" && !key.empty() && !value.empty()) {
        config_set(key, value, stream);
        return;
    }
    if (sub == "reset" && !key.empty()) {
        config_reset(key, stream);
        return;
    }
    if (sub != "list") {
        stream->printf("Usage: config list [prefix] | config get <key> | config set <key> <value> | "
                       "config reset <key>\r\n");
        return;
    }
    if (!ConfigTable::build(config_path)) {
        stream->printf("error:out of memory\n");
        return;
    }
    ConfigTable::for_each(list_key, stream, key.c_str());
    ConfigTable::release();
    each_file_line(config_path, [&](const char *name, const char *value) {
        if (strncmp(name, key.c_str(), key.size()) != 0) return;
        const ConfigTable::Group *g; const ConfigTable::Key *k;
        if (ConfigTable::find(name, &g, &k)) return;
        stream->printf("%s = %s\n", name, value);
    });
}

// output all configs
void SimpleShell::config_get_all_command( string parameters, StreamOutput *stream )
{
    // Get parameters ( filename and line limit )
    string filename = "/sd/config.txt";
    bool send_eof = false;
    // parse parameters
    while (parameters != "") {
    	string s = shift_parameter(parameters);
    	if (s == "-e") {
            send_eof = true; // we need to terminate file send with an eof
        } else if (s != "" ) {
        	filename = s;
        }
    }

    string buffer;
    string key, value;
    int c;
	size_t begin_key, end_key, end_value, vsize;
    // Open the config file ( find it if we haven't already found it )
	FILE *lp = fopen(filename.c_str(), "r");
    if (lp == NULL) {
        stream->printf("Config file not found: %s\r\n", filename.c_str());
        return;
    }
	while ((c = fgetc (lp)) != EOF) {
		buffer.append((char *)&c, 1);
		if (c == '\n') {
			// process and send key=value data
		    if( buffer.length() < 3 ) {
		    	buffer.clear();
		        continue;
		    }
		    begin_key = buffer.find_first_not_of(" \t");
		    if (begin_key == string::npos || buffer[begin_key] == '#') {
		    	buffer.clear();
		    	continue;
		    }
		    end_key = buffer.find_first_of(" \t", begin_key);
		    if(end_key == string::npos) {
		    	buffer.clear();
		        continue;
		    }

		    size_t begin_value = buffer.find_first_not_of(" \t", end_key);
		    if(begin_value == string::npos || buffer[begin_value] == '#') {
		    	buffer.clear();
		    	continue;
		    }

		    key = buffer.substr(begin_key,  end_key - begin_key);
		    end_value = buffer.find_first_of("\r\n# \t", begin_value + 1);
		    vsize = (end_value == string::npos) ? end_value : end_value - begin_value;
		    value = buffer.substr(begin_value, vsize);

		    stream->printf("%s=%s\n", key.c_str(), value.c_str());

			buffer.clear();
			// we need to kick things or they die
		}
	}

    fclose(lp);

    (void)send_eof; // the old EOT marker has no framed equivalent; upstream's raw byte is dropped by the client
}

// restore config from default
void SimpleShell::config_restore_command( string parameters, StreamOutput *stream )
{
    // Get parameters ( filename and line limit )
	string current_filename = "/sd/config.txt";
    string default_filename = "/sd/config.default";
    // Open file
    FILE *default_lp = fopen(default_filename.c_str(), "r");
    if (default_lp == NULL) {
        stream->printf("Default file not found: %s\r\n", default_filename.c_str());
        return;
    }
    FILE *current_lp = fopen(current_filename.c_str(), "w");
    if (current_lp == NULL) {
        stream->printf("Config file not found or created fail: %s\r\n", current_filename.c_str());
        return;
    }

    int c;
    // Print each line of the file
    while ((c = fgetc (default_lp)) != EOF) {
    	fputc(c, current_lp);
    };
    fclose(current_lp);
    fclose(default_lp);

    stream->printf("Settings restored complete.\n");
}

// save current config file to default
void SimpleShell::config_default_command( string parameters, StreamOutput *stream )
{
    // Get parameters ( filename and line limit )
	string current_filename = "/sd/config.txt";
    string default_filename = "/sd/config.default";
    // Open file
    FILE *default_lp = fopen(default_filename.c_str(), "w");
    if (default_lp == NULL) {
        stream->printf("Default file not found or created fail: %s\r\n", default_filename.c_str());
        return;
    }
    FILE *current_lp = fopen(current_filename.c_str(), "r");
    if (current_lp == NULL) {
        stream->printf("Config file not found: %s\r\n", current_filename.c_str());
        return;
    }

    int c;
    // Print each line of the file
    while ((c = fgetc (current_lp)) != EOF) {
    	fputc(c, default_lp);
    };
    fclose(current_lp);
    fclose(default_lp);

    stream->printf("Settings save as default complete.\n");
}

void SimpleShell::upload_command(std::string parameters, StreamOutput* stream) {
    std::string filename = absolute_from_relative(shift_parameter(parameters), stream);
    // a .lz upload replaces the file without the suffix
    if(being_played(FileTransfer::without_lz(filename), stream))
        return;

    transfer.begin(filename, stream, true);
}

void SimpleShell::download_command( string parameters, StreamOutput *stream )
{
    std::string filename = absolute_from_relative(shift_parameter(parameters), stream);

    transfer.begin(filename, stream, false);
}

void SimpleShell::cancel_transfer(StreamOutput* stream)
{
    simpleshell.transfer.cancel_if(stream);
}

void SimpleShell::transfer_frame(StreamOutput* stream, uint8_t type, const uint8_t* p,
                                 uint16_t len)
{
    simpleshell.transfer.take_frame(stream, type, p, len);
}