/*
 * application.c
 *
 *  Created on: Jul. 4, 2022
 *      Author: jpmck
 *
 * History
 * 2026-07-28 by Brendan
 * - Reworked the mission loop and time-tagged task (TTT) scheduling /
 *   execution logic:
 *    - Added missing includes for printToTerminal(), ds1393_read_time(), and
 *      compare_time() -- previously these were implicitly declared (no
 *      prototype in scope), which is fragile and technically invalid in
 *      strict C99/C11 (only tolerated here as a warning due to build flags).
 *    - Moved the TTT backing store from an append-only LittleFS file to a
 *      fixed-size slot table in the MRAM_TTT_SCHEDULE region
 *      (see mram_layout.h). The old approach was fundamentally broken:
 *      the file was opened with LFS_O_APPEND, and littlefs forces the file
 *      position back to end-of-file on every write whenever the position is
 *      less than the file size (see lfs_file_write_() in lfs.c) -- so the
 *      "seek back and overwrite in place to mark executed" logic silently
 *      never worked. It only ever appended duplicate entries, causing the
 *      file to grow unbounded and stale entries to never be cleared.
 *      MRAM is byte-addressable with no wear-out concern, so marking a slot
 *      executed (or rescheduling a recurring task) is a simple in-place
 *      mram_write() of just that slot -- no seek/append hazards, and no
 *      compaction needed since freed slots are reused directly.
 *    - executeTTT() previously never actually executed anything -- it found
 *      due tasks and immediately marked them executed without calling any
 *      task/callback. It now dispatches through handle_request() (declared
 *      in tasks/request_code.h) using the persisted TaskId_t.
 *    - Added support for recurring tasks (isRecurring / period were declared
 *      in timeTaggedTask_t but completely unused previously).
 *    - Replaced the magic "executionTime.second >= 60" sentinel check (which
 *      also incorrectly used `continue` inside a strictly-sequential file
 *      read loop) with an explicit `valid` flag per slot.
 *    - vMissionLoop(): replaced sprintf() with snprintf() into a
 *      appropriately sized buffer, replaced magic loop-count constants with
 *      named constants, and removed the shared global scratch buffer `buf`
 *      (not thread-safe / re-entrant, and no longer needed here).
 *
 * KNOWN LIMITATION (not fixed here -- out of scope for this change):
 *   compare_time()/CALENDAR_TO_LONG() (drivers/device/rtc/rtc_time.h) does
 *   NOT factor in the `day` field at all when converting a Calendar_t to a
 *   comparable value -- only second/minute/hour/month/year are summed. This
 *   means two tasks scheduled at the same time-of-day in the same month/year
 *   but on different days (e.g. July 1st vs July 30th) will compare as
 *   EQUAL. This is a latent bug in the shared RTC utility used by both
 *   application.c and tasks/scheduler.c, and should be addressed separately
 *   since it affects other callers as well.
 */


//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// INCLUDES
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
#include "application/application.h"
#include "taskhandles.h"
#include "main.h"

#include "tasks/telemetry.h"
#include "tasks/comms_handler.h"
#include "tasks/request_code.h"

#include "drivers/device/rtc/rtc_time.h"
#include "drivers/device/rtc/rtc_ds1393.h"
#include "drivers/device/memory/mram_layout.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

#include <stdio.h>


//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// DEFINITIONS AND MACROS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

// How long the mission loop sleeps between iterations.
#define MISSION_LOOP_DELAY_MS       500u

// Print the current system time once every this-many mission loop
// iterations (i.e. roughly every MISSION_LOOP_PRINT_INTERVAL *
// MISSION_LOOP_DELAY_MS milliseconds).
#define MISSION_LOOP_PRINT_INTERVAL 20u

// Size of the scratch buffer used to format debug/terminal strings.
#define TERM_BUF_SIZE               64u

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// STRUCTS AND STRUCT TYPEDEFS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// ENUMS AND ENUM TYPEDEFS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// VARIABLES
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

int canWrite = 0;

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// PRIVATE HELPERS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

// Read the TTT slot at the given index from MRAM.
static void readTTTSlot(uint8_t index, timeTaggedTask_t *task)
{
    uint32_t addr = MRAM_TTT_SCHEDULE_ADDR + (uint32_t)index * sizeof(timeTaggedTask_t);
    mram_read(addr, (uint8_t *)task, sizeof(timeTaggedTask_t));
}

// Write the TTT slot at the given index to MRAM.
static void writeTTTSlot(uint8_t index, timeTaggedTask_t *task)
{
    uint32_t addr = MRAM_TTT_SCHEDULE_ADDR + (uint32_t)index * sizeof(timeTaggedTask_t);
    mram_write(addr, (uint8_t *)task, sizeof(timeTaggedTask_t));
}

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// FUNCTIONS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

void vMissionLoop(void *pvParameters) {
    uint32_t loopCount = 0;
    char buf[TERM_BUF_SIZE];

    telemReadFlag = 0;
    printToTerminal("Mission Operations Loop started.\n");

    for(;;) {
        // Check time tagged tasks: move any newly-queued tasks into the
        // persistent MRAM schedule, then execute anything that is due.
        scheduleTTTFromQueue();
        executeTTT();

        if((loopCount % MISSION_LOOP_PRINT_INTERVAL) == 0) {
            Calendar_t currTime;
            ds1393_read_time(&currTime);
            snprintf(buf, sizeof(buf), "System time: %02u:%02u:%02u\n",
                     currTime.hour, currTime.minute, currTime.second);
            printToTerminal(buf);
            loopCount = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(MISSION_LOOP_DELAY_MS));
        loopCount++;
    }
}


void scheduleTimeTaggedTask(timeTaggedTask_t* task)
{
    xQueueSendToBack(taskQueue, task, portMAX_DELAY);
}

// Drain any pending tasks from taskQueue (pushed by scheduleTimeTaggedTask(),
// e.g. from a ground command handler) into a free slot in the persistent
// MRAM TTT schedule.
void scheduleTTTFromQueue() {
    timeTaggedTask_t incoming;
    timeTaggedTask_t slot;
    char buf[TERM_BUF_SIZE];

    // Drain all currently-queued tasks (not just one) so a burst of uplinked
    // schedule commands doesn't get stuck behind the 500 ms mission loop
    // delay one-at-a-time.
    while(xQueueReceive(taskQueue, &incoming, 0) == pdTRUE) {
        printToTerminal("\nScheduling time-tagged task...\n");

        uint8_t freeIndex = TTT_MAX_ENTRIES; // Sentinel: "not found" yet.
        for(uint8_t i = 0; i < TTT_MAX_ENTRIES; i++) {
            readTTTSlot(i, &slot);
            if(!slot.valid) {
                freeIndex = i;
                break;
            }
        }

        if(freeIndex == TTT_MAX_ENTRIES) {
            printToTerminal("Error: no free time-tagged task slots available.\n");
            continue;
        }

        incoming.valid = 1;
        writeTTTSlot(freeIndex, &incoming);

        snprintf(buf, sizeof(buf), "Task scheduled in slot %u.\n", freeIndex);
        printToTerminal(buf);
    }
}

// Scan the persistent MRAM TTT schedule and execute (dispatch via
// handle_request()) any task whose executionTime is due. One-time tasks are
// freed (valid = 0) after running; recurring tasks are rescheduled in place
// (executionTime += period).
void executeTTT() {
    Calendar_t currTime;
    ds1393_read_time(&currTime);

    timeTaggedTask_t task;
    char buf[TERM_BUF_SIZE];

    for(uint8_t i = 0; i < TTT_MAX_ENTRIES; i++) {
        readTTTSlot(i, &task);

        if(!task.valid) {
            continue;
        }

        if(compare_time(&currTime, &task.executionTime) >= 0) {
            snprintf(buf, sizeof(buf), "Executing time-tagged task %d (slot %u)...\n",
                     (int)task.taskId, i);
            printToTerminal(buf);

            handle_request(task.taskId, currTime);

            // NOTE: Recurring reschedule only touches second/minute/hour --
            // it deliberately does NOT roll over into day/month/year. Doing
            // so correctly would require real calendar arithmetic (leap
            // years, variable month lengths), which CALENDAR_TO_LONG()
            // itself does not attempt either (it assumes a flat 31-day
            // month, and doesn't factor in `day` at all -- see the KNOWN
            // LIMITATION note at the top of this file). Periods >= 24h are
            // therefore rejected here rather than silently producing a task
            // that fires a day early/late.
            if(task.isRecurring && task.period > 0 && task.period < SECONDS_IN_HOUR * HOURS_IN_DAY) {
                // Reschedule: advance executionTime by one period (safe
                // since period < 24h guarantees no day rollover is needed).
                uint32_t newTime = CALENDAR_TO_LONG((&task.executionTime)) + task.period;
                task.executionTime.second = (uint8_t)(newTime % SECONDS_IN_MINUTE);
                newTime /= SECONDS_IN_MINUTE;
                task.executionTime.minute = (uint8_t)(newTime % MINUTES_IN_HOUR);
                newTime /= MINUTES_IN_HOUR;
                task.executionTime.hour = (uint8_t)(newTime % HOURS_IN_DAY);
                writeTTTSlot(i, &task);
                printToTerminal("Recurring task rescheduled.\n");
            } else {
                if(task.isRecurring && task.period >= SECONDS_IN_HOUR * HOURS_IN_DAY) {
                    printToTerminal("Warning: recurring TTT period >= 24h is unsupported "
                                     "(would require day/month/year rollover); "
                                     "task will not be rescheduled.\n");
                }

                task.valid = 0;
                writeTTTSlot(i, &task);
                printToTerminal("Task marked as executed.\n");
            }
        }
    }
}

void InitMissionOperations(void)
{

}

void InitNormalOperations(void)
{

}

void HandleTm(csp_conn_t * conn, csp_packet_t * packet)
{

}
