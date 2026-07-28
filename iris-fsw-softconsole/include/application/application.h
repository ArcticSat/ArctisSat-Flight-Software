/*
 * application.h
 *
 *  Created on: Jul. 4, 2022
 *      Author: jpmck
 *
 * History
 * 2026-07-28 by Brendan
 * - Reworked timeTaggedTask_t for MRAM-backed persistence: replaced the raw
 *   `void (*taskFunction)(void)` function pointer (unsafe to persist across
 *   reboots -- a stored pointer is only valid for the exact firmware image
 *   that wrote it) with a TaskId_t + `valid` flag, dispatched at execution
 *   time via handle_request(). Added TTT_MAX_ENTRIES, describing how many
 *   fixed-size slots fit in the MRAM_TTT_SCHEDULE region.
 */

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// INCLUDES
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
#include "csp/csp.h"
#include "tasks/telemetry.h"
#include "tasks/request_code.h"

#include "drivers/subsystems/eps_driver.h"
#include "drivers/device/memory/mram_layout.h"

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// DEFINITIONS AND MACROS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// STRUCTS AND STRUCT TYPEDEFS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

// A single time-tagged task entry.
//
// NOTE: This struct is persisted directly to MRAM (see MRAM_TTT_SCHEDULE_ADDR
// in mram_layout.h) as a fixed-size slot array. It must NOT contain pointers
// (function pointers, heap pointers, etc.) since MRAM contents survive
// reboots/reflashes and a stored pointer from a previous boot would be
// meaningless (or dangerous) to dereference later. Tasks are instead
// identified by TaskId_t and dispatched through handle_request() at
// execution time.
typedef struct {
    TaskId_t taskId;          // Which predefined task to run when due.
    Calendar_t executionTime; // The time at which to execute the task.
    uint32_t period;          // Recurrence period, in seconds. 0 if one-time task.
    bool isRecurring;         // If true, task is rescheduled (executionTime += period) instead of freed after running.
    uint8_t valid;            // 1 if this slot holds a live (unexecuted / recurring) task, 0 if the slot is free.
} timeTaggedTask_t;

// Number of fixed-size timeTaggedTask_t slots that fit in the MRAM time-tagged
// task schedule region. This defines the maximum number of TTT entries that
// can be scheduled at once.
#define TTT_MAX_ENTRIES (MRAM_TTT_SCHEDULE_LEN / sizeof(timeTaggedTask_t))

QueueHandle_t taskQueue;
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// ENUMS AND ENUM TYPEDEFS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// GLOBALS
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// FUNCTION PROTOTYPES
//-------------------------------------------------------------------------------------------------------------------------------------------------------------
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

void vMissionLoop(void *pvParameters);
void InitMissionOperations(void);
void InitNormalOperations(void);
void scheduleTimeTaggedTask(timeTaggedTask_t *task);
void HandleTm(csp_conn_t * conn, csp_packet_t * packet);
void scheduleTTTFromQueue();
void executeTTT();
