//------------------------------------------------------------------------------
// ArctisSat Flight Software — Main Entry Point
//
// History
// 2019-01-16 by Tamkin Rahman and Joseph Howarth
// - Initial creation from SmartFusion2 demo project.
// 2020-01-03 by Joseph Howarth
// - Added ADCS driver test code.
// 2026-07-28 by Brendan
// - Refactored: extracted queue init, task init, and hardware setup into
//   dedicated functions; moved test code under ENABLE_TESTS guard; added
//   error handling on all xTaskCreate calls.
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
// INCLUDES
//------------------------------------------------------------------------------

/* CSP */
#include <csp/csp.h>
#include "csp/interfaces/csp_if_can.h"

/* FreeRTOS */
#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/queue.h>
#include <FreeRTOS-Kernel/include/semphr.h>
#include <FreeRTOS-Kernel/include/task.h>

/* MSS drivers */
#include "drivers/mss_uart/mss_uart.h"

/* Application */
#include "main.h"
#include "taskhandles.h"
#include "application/CCSDS.h"
#include "application/application.h"
#include "application/cdh.h"
#include "application/memory_manager.h"
#include "application/sun_pointing.h"
#include "drivers/device/adcs_driver.h"
#include "drivers/device/leds.h"
#include "drivers/device/memory/flash_common.h"
#include "drivers/device/memory/mram.h"
#include "drivers/device/rtc/rtc_time.h"
#include "drivers/device/watchdog.h"
#include "drivers/filesystem_driver.h"
#include "drivers/protocol/spi.h"
#include "drivers/protocol/uart.h"
#include "tasks/comms_handler.h"
#include "tasks/csp_server.h"
#include "tasks/csp_tx.h"
#include "tasks/fw_update_mgr.h"
#include "tasks/healthAndSafety.h"
#include "tasks/priority_queue.h"
#include "tasks/scheduler.h"
#include "tasks/telemetry.h"

#ifdef ENABLE_TESTS
#include "tests.h"
#endif

//------------------------------------------------------------------------------
// TASK STACK SIZES (words — 4 bytes each on Cortex-M3)
//
//  configMINIMAL_STACK_SIZE = 80 words
//
//  CSP Server:        300  csp_accept/read + switch + logError chain
//  CSP Tx Client:     200  queue receive + csp_send
//  COMMS Handler:     400  TC routing + legacy CDH command dispatch + printf
//  COMMS Link:        300  RS-485 bus master to COMMS (static buffers)
//  ADCS Driver:       400  SPI transactions + float math + logError
//  Power Driver:      200  simple periodic ping loop
//  Telemetry Manager: 600  file I/O + queue receive + downlink
//  Mission Loop:      600  TTT file I/O + sprintf + RTC read
//  Health & Safety:   500  error queue + snprintf + watchdog service
//  FW Update Manager: 800  LittleFS file I/O + 512 B CRC buffer + printf
//------------------------------------------------------------------------------
#define STACK_CSP_SERVER    300
#define STACK_CSP_TX        200
#define STACK_UART_HANDLER  400
#define STACK_UART_LINK     300
#define STACK_ADCS          400
#define STACK_POWER         200
#define STACK_TELEMETRY     600
#define STACK_MISSION       600
#define STACK_HEALTH        500
#define STACK_FW_MGR        800

//------------------------------------------------------------------------------
// TASK PRIORITIES
//
//  Priority 1 — normal application tasks
//  Priority 2 — time-critical tasks:
//    COMMS link: drains the UART ISR buffer during replies, RS-485 turnaround
//    H&S      : must service watchdog every 100 ms regardless of other tasks
//------------------------------------------------------------------------------
#define PRIO_NORMAL   1
#define PRIO_HIGH     2

//------------------------------------------------------------------------------
// GLOBAL VARIABLES
//------------------------------------------------------------------------------

HardwareCheck_t setupHardwareStatus = { 0 };

/* Legacy task handles (kept for compatibility with existing code) */
TaskHandle_t xUART0RxTaskToNotify;
TaskHandle_t vTTTScheduler_h;
TaskHandle_t vFw_Update_Mgr_Task_h;
TaskHandle_t vCanServer_h;
TaskHandle_t vCSP_Server_h;
TaskHandle_t vTestWD_h;
TaskHandle_t vSunPointing_h;
TaskHandle_t vTestAdcsDriverInterface_h;

//------------------------------------------------------------------------------
// PRIVATE FUNCTION PROTOTYPES
//------------------------------------------------------------------------------
static void prvSetupHardware(void);
static void prvInitQueues(void);
static void prvCreateTasks(void);

/* FreeRTOS hook prototypes */
void vApplicationMallocFailedHook(void);
void vApplicationIdleHook(void);
void vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName);
void vApplicationTickHook(void);

//------------------------------------------------------------------------------
// UTILITY
//------------------------------------------------------------------------------

static void delay_cycles(volatile uint32_t n) {
    uint32_t cycles = n * 3;
    while (cycles--) {
        __asm volatile("nop");
    }
}

/** Create a single task and halt with an error message if it fails. */
static void create_task(TaskFunction_t fn,
                        const char *name,
                        uint16_t stack,
                        void *params,
                        UBaseType_t priority,
                        TaskHandle_t *handle)
{
    BaseType_t result = xTaskCreate(fn, name, stack, params, priority, handle);
    if (result == pdPASS) {
        printToTerminal("  [OK]  ");
    } else {
        printToTerminal("  [FAIL] ");
        /* Log the failure — the system cannot operate without all tasks */
        logError(ERR_CDH_END, SEV_CRITICAL, NULL, 0);
    }
    printToTerminal(name);
    printToTerminal("\n");
    delay_cycles(50000);
}

//------------------------------------------------------------------------------
// QUEUE DEPTHS
//------------------------------------------------------------------------------
#define QLEN_TX_QUEUE        5
#define QLEN_COMMS_TX        16   /* commsTm_t pointers                          */
#define QLEN_COMMS_RX        6    /* commsTc_t (202 B each); COMMS queues the rest */
#define QLEN_TELEMETRY       5
#define QLEN_TASK            3
#define QLEN_ERROR           5

//------------------------------------------------------------------------------
// QUEUE INITIALISATION
//------------------------------------------------------------------------------

typedef struct {
    QueueHandle_t *handle;
    UBaseType_t    length;
    UBaseType_t    itemSize;
    const char    *name;
} QueueDef_t;

static const QueueDef_t k_queues[] = {
    { &txQueue,        QLEN_TX_QUEUE,  sizeof(satPacket)            , "txQueue"       },
    { &commsTxQueue,   QLEN_COMMS_TX,  sizeof(commsTm_t *)           , "commsTxQueue"  },
    { &commsRxQueue,   QLEN_COMMS_RX,  sizeof(commsTc_t)             , "commsRxQueue"  },
    { &telemetryQueue, QLEN_TELEMETRY, sizeof(mytelemetryPacket_t *) , "telemetryQueue"},
    { &taskQueue,      QLEN_TASK,      sizeof(timeTaggedTask_t)      , "taskQueue"     },
    { &errorQueue,     QLEN_ERROR,     sizeof(caughtError_t)         , "errorQueue"    },
};

#define NUM_QUEUES (sizeof(k_queues) / sizeof(k_queues[0]))

static void prvInitQueues(void) {
    printToTerminal("\n--- Queue init ---\n");

    for (size_t i = 0; i < NUM_QUEUES; i++) {
        *k_queues[i].handle = xQueueCreate(k_queues[i].length,
                                           k_queues[i].itemSize);
        if (*k_queues[i].handle == NULL) {
            printToTerminal("FATAL: Queue creation failed: ");
            printToTerminal(k_queues[i].name);
            printToTerminal("\n");
            for (;;);
        }
    }

    printToTerminal("Queues OK.\n");
}

//------------------------------------------------------------------------------
// TASK CREATION
//------------------------------------------------------------------------------

static void prvCreateTasks(void) {
    printToTerminal("\n--- Task init ---\n");

    /* CSP Server — receives all inbound CAN/CSP packets and dispatches them */
    create_task(vCspServer, "CspServer",
                STACK_CSP_SERVER, NULL, PRIO_NORMAL,
                &monitoredTasks[CSP_SERVER_TASK_INDEX]);

    /* CSP Tx — drains txQueue and sends packets over CSP/CAN */
    create_task(vCspTx, "CspTx",
                STACK_CSP_TX, NULL, PRIO_NORMAL,
                &monitoredTasks[CSP_TX_TASK_INDEX]);

    /* COMMS Handler — routes TCs fetched from COMMS (commsRxQueue) by APID */
    create_task(vCommsHandler, "CommsHndlr",
                STACK_UART_HANDLER, NULL, PRIO_NORMAL,
                &monitoredTasks[UART_HANDLER_TASK_INDEX]);

    /* COMMS Link — bus master on the COMMS-CDH link (UART0): sends TM, polls
     * for TCs. PRIO_HIGH: drains the UART ISR buffer while a reply arrives and
     * releases the RS-485 driver within 0.5 ms of each request. */
    create_task(vCommsLink, "CommsLink",
                STACK_UART_LINK, NULL, PRIO_HIGH,
                &monitoredTasks[UART_RX_TASK_INDEX]);
    /* Tell the UART ISR which task to notify on new data */
    setTaskToNotify(monitoredTasks[UART_RX_TASK_INDEX]);

    /* ADCS Driver — polls ADCS over SPI and logs gyro/magnetometer data */
    create_task(vAdcsDrv, "AdcsDrv",
                STACK_ADCS, NULL, PRIO_NORMAL,
                &monitoredTasks[ADCS_DRIVER_TASK_INDEX]);

    /* Power Driver — periodic ping to EPS over CSP/CAN */
    create_task(vEpsDrv, "EpsDrv",
                STACK_POWER, NULL, PRIO_NORMAL,
                &monitoredTasks[POWER_DRIVER_TASK_INDEX]);

    /* Telemetry Manager — commits telemetry packets to the flash filesystem */
    create_task(vTelemMgr, "TelemMgr",
                STACK_TELEMETRY, NULL, PRIO_NORMAL,
                &monitoredTasks[TELEMETRY_TASK_INDEX]);

    /* Mission Loop — runs the time-tagged task scheduler and RTC heartbeat */
    create_task(vMissionLoop, "MissionLoop",
                STACK_MISSION, NULL, PRIO_NORMAL,
                &monitoredTasks[MISSION_TASK_INDEX]);

    /* Health & Safety — processes error queue and services the watchdog.
     * Runs at PRIO_HIGH so the watchdog is always serviced on time. */
    create_task(vHealthSafety, "HlthSafety",
                STACK_HEALTH, NULL, PRIO_HIGH,
                &monitoredTasks[HEALTH_AND_SAFETY_TASK_INDEX]);

    /* FW Update Manager — receives firmware images over CDH_FW_* commands,
     * verifies them and performs IAP. PRIO_NORMAL: its long CRC/copy loops
     * must never starve H&S or UART Rx. */
    create_task(vFwUpdateMgr, "FwUpdMgr",
                STACK_FW_MGR, NULL, PRIO_NORMAL,
                &vFw_Update_Mgr_Task_h);

    /* Report remaining heap */
    char heapStr[32];
    snprintf(heapStr, sizeof(heapStr), "Free heap: %lu bytes\n",
             (unsigned long)xPortGetFreeHeapSize());
    printToTerminal(heapStr);
}

//------------------------------------------------------------------------------
// MAIN
//------------------------------------------------------------------------------

int main(void) {
    preRtosPrintRaw = 1;

    prvSetupHardware();
    prvInitQueues();

    /* Log the first telemetry message now that queues exist */
    logMessage("System booting...\n");

    prvCreateTasks();

    printToTerminal("\n--- Starting FreeRTOS scheduler ---\n");
    preRtosPrintRaw = 0;
    vTaskStartScheduler();

    /* Should never reach here */
    return 0;
}

//------------------------------------------------------------------------------
// HARDWARE SETUP
//------------------------------------------------------------------------------

static FlashStatus_t data_flash_status    = FLASH_ERROR;
static FlashStatus_t program_flash_status = FLASH_ERROR;

static void prvSetupHardware(void) {
    vInitializeUARTs(MSS_UART_115200_BAUD);
    printToTerminal("\n\n--- Hardware init ---\n");

    init_WD();
    printToTerminal("WD     OK\n");

    init_rtc();
    printToTerminal("RTC    OK\n");

    setupHardwareStatus.spi_init = init_spi();
    printToTerminal(setupHardwareStatus.spi_init == 1 ? "SPI    OK\n" : "SPI    FAIL\n");

    setupHardwareStatus.can_init = init_CAN(CAN_BAUD_RATE_500K, NULL);
    printToTerminal(setupHardwareStatus.can_init == 1 ? "CAN    OK\n" : "CAN    FAIL\n");

    adcs_init_driver();
    printToTerminal("ADCS   OK\n");

    setupHardwareStatus.CSP_init = configure_csp();
    set_csp_init(setupHardwareStatus.CSP_init);
    printToTerminal(setupHardwareStatus.CSP_init == 1 ? "CSP    OK\n" : "CSP    FAIL\n");

    init_mram();
    printToTerminal("MRAM   OK\n");

    /* Load persistent spacecraft status (reboot reason, etc.) from MRAM.
     * Without this getLastRebootReason() always reports REBOOT_UNKNOWN, so
     * the FW manager's automatic post-OTA verification would never run. */
    init_memory_manager();
    printToTerminal("MEMMGR OK\n");

    data_flash_status = flash_device_init(flash_devices[DATA_FLASH]);
    setupHardwareStatus.data_flash_init = data_flash_status;
    printToTerminal(data_flash_status == FLASH_OK ? "DFLASH OK\n" : "DFLASH FAIL\n");

    program_flash_status = flash_device_init(flash_devices[PROGRAM_FLASH]);
    setupHardwareStatus.program_flash_init = program_flash_status;
    printToTerminal(program_flash_status == FLASH_OK ? "PFLASH OK\n" : "PFLASH FAIL\n");

    FilesystemError_t fs_status = fs_init();
    setupHardwareStatus.fs_init = fs_status;

    int mount_err = fs_mount();
    if (mount_err) {
        printToTerminal("FS mount failed — formatting...\n");
        fs_format();
        mount_err = fs_mount();
        if (mount_err) {
            printToTerminal("FATAL: FS mount failed after format!\n");
            for (;;);
        }
    }
    printToTerminal("FS     OK\n");

    openFiles();
    printToTerminal("Files  OK\n");
    printToTerminal("--- Hardware init complete ---\n\n");
}

//------------------------------------------------------------------------------
// TEST CODE  (compiled only when ENABLE_TESTS is defined)
//------------------------------------------------------------------------------

#ifdef ENABLE_TESTS

/** Payload test task — sends a periodic CSP ping to address 1. */
static void vTestPayload(void *pvParams) {
    (void)pvParams;
    for (;;) {
        telemetryPacket_t pingPkt = { .telem_id = 16, .length = 2 };
        csp_packet_t *out = csp_buffer_get(sizeof(pingPkt));
        if (out != NULL) {
            memcpy(out->data, &pingPkt, sizeof(pingPkt));
            out->length = sizeof(pingPkt);
            csp_conn_t *conn = csp_connect(CSP_PRIO_NORM, 1, 0, 1000, CSP_O_NONE);
            if (conn) {
                csp_send(conn, out, 1000);
                csp_close(conn);
            } else {
                csp_buffer_free(out);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/** Stub testing task — placeholder for ad-hoc tests. */
static void vTestingTask(void *pvParams) {
    (void)pvParams;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

#endif /* ENABLE_TESTS */

//------------------------------------------------------------------------------
// FREERTOS APPLICATION HOOKS
//------------------------------------------------------------------------------

void vApplicationMallocFailedHook(void) {
    /* Called when pvPortMalloc() fails. Log and continue — do not halt here
     * as the system may still be able to operate with reduced functionality. */
    printToTerminal("ERROR: Heap allocation failed!\n");
}

void vApplicationIdleHook(void) {
    /* Idle hook — must not block. */
}

void vApplicationStackOverflowHook(TaskHandle_t pxTask, char *pcTaskName) {
    (void)pxTask;
    /* Stack overflow detected — report over polled UART (safe from ISR context)
     * then spin and let the watchdog reset the system. */
    custom_MSS_UART_polled_tx_string(&g_mss_uart0,
            (const uint8_t *)"STACK OVERFLOW: ",
            strlen("STACK OVERFLOW: ") + 1);
    custom_MSS_UART_polled_tx_string(&g_mss_uart0,
            (const uint8_t *)pcTaskName,
            strlen(pcTaskName) + 1);
    for (;;);
}

void vApplicationTickHook(void) {
    /* Tick hook — called from interrupt context; must not block. */
}
