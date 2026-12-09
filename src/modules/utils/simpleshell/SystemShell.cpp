#include "SimpleShell.h"
#include "libs/Kernel.h"
#include "libs/StreamOutput.h"
#include "libs/Frame.h"
#include "libs/utils.h"
#include "modules/robot/MachineTask.h"
#include "modules/robot/Robot.h"
#include "modules/robot/Block.h"
#include "rtc_time.h"
#include "mri.h"
#include "mbed.h"
#include "FreeRTOS.h"
#include "task.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <ctime>
#include <string>

using std::string;

extern HeapRegion_t xHeapRegions[3];

static SimpleShell::RegisteredTable shell_table;

#define heapBLOCK_ALLOCATED_BITMASK ( ( ( size_t ) 1 ) << ( ( sizeof( size_t ) * 8 ) - 1 ) )
typedef struct A_BLOCK_LINK {
    struct A_BLOCK_LINK *pxNextFreeBlock;
    size_t xBlockSize;
} BlockLink_t;

static void by_task_number(TaskStatus_t *tasks, UBaseType_t n)
{
    std::sort(tasks, tasks + n, [](const TaskStatus_t &a, const TaskStatus_t &b) {
        return a.xTaskNumber < b.xTaskNumber;
    });
}

static const char *task_state_name(eTaskState state)
{
    switch (state) {
        case eRunning:   return "Running";
        case eReady:     return "Ready";
        case eBlocked:   return "Blocked";
        case eSuspended: return "Suspended";
        case eDeleted:   return "Deleted";
        default:         return "Invalid";
    }
}

static void mem_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    bool verbose = shift_parameter(parameters).find_first_of("Vv") != string::npos;

    HeapStats_t heapStats;
    vPortGetHeapStats(&heapStats);

    size_t total_heap_size = 0;
    const size_t MAX_BLOCK_SIZE = 0xFFFFF;

    stream->printf("Memory Map:\r\n");
    stream->printf("Region    Start Address      Size (bytes)\r\n");

    for (int i = 0; xHeapRegions[i].pucStartAddress != NULL; i++) {
        total_heap_size += xHeapRegions[i].xSizeInBytes;
        stream->printf("%d         0x%08X        %lu bytes\r\n",
                       i,
                       (unsigned int)xHeapRegions[i].pucStartAddress,
                       (unsigned long)xHeapRegions[i].xSizeInBytes);

        if (verbose) {
            stream->printf("  Block details for Region %d:\r\n", i);

            uint8_t *currentBlock = xHeapRegions[i].pucStartAddress;
            while (currentBlock < xHeapRegions[i].pucStartAddress + xHeapRegions[i].xSizeInBytes) {
                BlockLink_t *pxBlock = (BlockLink_t *)currentBlock;
                size_t blockSize = pxBlock->xBlockSize & ~heapBLOCK_ALLOCATED_BITMASK;
                bool isFree = (pxBlock->xBlockSize & heapBLOCK_ALLOCATED_BITMASK) == 0;

                if (blockSize == 0 || blockSize > MAX_BLOCK_SIZE)
                    break;

                stream->printf("    Block at 0x%08X, %s Size: %lu bytes\r\n",
                               (unsigned int)currentBlock,
                               isFree ? "FREE" : "    ",
                               (unsigned long)blockSize);

                currentBlock += blockSize;
            }
        }
    }

    stream->printf("\nTotal Heap Size: %lu bytes\r\n", (unsigned long)total_heap_size);
    stream->printf("Free Heap: %lu bytes\r\n", (unsigned long)heapStats.xAvailableHeapSpaceInBytes);
    stream->printf("Used Heap: %lu bytes\r\n", (unsigned long)(total_heap_size - heapStats.xAvailableHeapSpaceInBytes));

    if (verbose) {
        stream->printf("Minimum Ever Free Heap: %lu bytes\r\n", (unsigned long)heapStats.xMinimumEverFreeBytesRemaining);
        stream->printf("Largest Free Block: %lu bytes\r\n", (unsigned long)heapStats.xSizeOfLargestFreeBlockInBytes);
        stream->printf("Smallest Free Block: %lu bytes\r\n", (unsigned long)heapStats.xSizeOfSmallestFreeBlockInBytes);
        stream->printf("Number of Free Blocks: %lu\r\n", (unsigned long)heapStats.xNumberOfFreeBlocks);
        stream->printf("Successful Allocations: %lu\r\n", (unsigned long)heapStats.xNumberOfSuccessfulAllocations);
        stream->printf("Successful Frees: %lu\r\n", (unsigned long)heapStats.xNumberOfSuccessfulFrees);
    }

    stream->printf("Block size: %u bytes\n", (unsigned)sizeof(Block));
    UBaseType_t count = uxTaskGetNumberOfTasks();
    TaskStatus_t *tasks = (TaskStatus_t *)pvPortMalloc(count * sizeof(TaskStatus_t));
    if (tasks == NULL)
        return;

    count = uxTaskGetSystemState(tasks, count, NULL);
    by_task_number(tasks, count);
    for (UBaseType_t i = 0; i < count; i++) {
        stream->printf("%s stack unused at worst: %lu bytes\r\n", tasks[i].pcTaskName,
                       (unsigned long)tasks[i].usStackHighWaterMark * sizeof(StackType_t));
    }
    vPortFree(tasks);
}

static void task_cmd(void *, const char *, string, StreamOutput *stream)
{
    UBaseType_t taskCount = uxTaskGetNumberOfTasks();
    TaskStatus_t *taskStatusArray = (TaskStatus_t *)pvPortMalloc(taskCount * sizeof(TaskStatus_t));
    if (taskStatusArray == NULL) {
        stream->printf("Failed to allocate memory for task status array.\r\n");
        return;
    }

    uint32_t total = 0;
    UBaseType_t tasksFetched = uxTaskGetSystemState(taskStatusArray, taskCount, &total);
    by_task_number(taskStatusArray, tasksFetched);

    // the share of the CPU each task had since the last `task`
    static uint32_t last_run[8] = {0};
    static uint32_t last_total = 0;
    uint32_t span = total - last_total;
    last_total = total;

    stream->printf("Tasks (%lu):\r\n", (unsigned long)tasksFetched);
    for (UBaseType_t i = 0; i < tasksFetched; i++) {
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
                           (unsigned long)n, t->pcTaskName, task_state_name(t->eCurrentState),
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

    vPortFree(taskStatusArray);
}

static void time_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    if (!parameters.empty()) {
        time_t new_time = strtol(parameters.c_str(), NULL, 10);
        set_time(new_time);
    } else {
        time_t old_time = time(NULL);
        struct tm *timeinfo = localtime(&old_time);
        char buffer[80];
        strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", timeinfo);
        stream->printf("time = %s\n", buffer);
    }
}

static void diagnose_cmd(void *, const char *, string, StreamOutput *stream)
{
    THEKERNEL->send_diagnose(stream, Frame::DIAG);
}

static void reset_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    if (parameters.find("-f") == string::npos) {
        uint8_t state = THEKERNEL->get_state();
        bool job_busy = THEKERNEL->job_running();
        bool job_paused = THEKERNEL->job_playing() && !job_busy;
        bool safe = (state == IDLE && !job_busy && !job_paused) || state == ALARM || state == SLEEP;
        if (!safe) {
            stream->printf("error:machine is %s, abort it first or reset -f\r\n",
                           state == HOLD || job_paused ? "paused" : "busy");
            return;
        }
    }
    stream->printf("Rebooting machine...\r\n");
    machine_task.halt(MANUAL, "reset");
    system_reset(false);
}

static void dfu_cmd(void *, const char *, string, StreamOutput *stream)
{
    stream->printf("Entering boot mode...\r\n");
    system_reset(true);
}

static void break_cmd(void *, const char *, string, StreamOutput *stream)
{
    stream->printf("Entering MRI debug mode...\r\n");
    __debugbreak();
}

static void test_cmd(void *, const char *, string parameters, StreamOutput *stream)
{
    string what = shift_parameter(parameters);

    if (what == "raw") {
        string axis = shift_parameter(parameters);
        string stepstr = shift_parameter(parameters);
        string stepspersec = shift_parameter(parameters);
        if (axis.empty() || stepstr.empty() || stepspersec.empty()) {
            stream->printf("error: Need axis steps steps/sec\n");
            return;
        }

        char ax = toupper(axis[0]);
        uint8_t a = ax >= 'X' ? ax - 'X' : ax - 'A' + 3;
        int steps = strtol(stepstr.c_str(), NULL, 10);
        bool dir = steps >= 0;
        steps = std::abs(steps);

        std::string err;
        if (!THEROBOT.step_motor(a, dir, steps, strtol(stepspersec.c_str(), NULL, 10), err)) {
            stream->printf("error: %s\n", err.c_str());
        }
    } else {
        stream->printf("usage: test raw axis steps steps/sec\n");
        stream->printf(" jog, square and circle are macros:"
                       " o<test_square> call [size] [feed] [times]\n");
    }
}

void register_system_shell()
{
    static const SimpleShell::Command k_cmds[] = {
        { "reset",    reset_cmd,    "reset [-f] - reboot the system, -f reboots at once", SimpleShell::ACTION },
        { "dfu",      dfu_cmd,      "dfu - enter DFU boot loader mode",                   SimpleShell::ACTION },
        { "break",    break_cmd,    "break - enter debugger",                             SimpleShell::ACTION },
        { "mem",      mem_cmd,      "mem [-v] - display memory usage",                    SimpleShell::QUERY  },
        { "task",     task_cmd,     "task - display task information",                    SimpleShell::QUERY  },
        { "diagnose", diagnose_cmd, "diagnose - run system diagnostics",                  SimpleShell::QUERY  },
        { "time",     time_cmd,     "time - display current time",                        SimpleShell::ACTION },
        { "test",     test_cmd,     "test - run system tests",                            SimpleShell::ACTION },
        { nullptr, nullptr, nullptr, SimpleShell::ACTION },
    };
    SimpleShell::add_commands(shell_table, k_cmds, nullptr);
}
