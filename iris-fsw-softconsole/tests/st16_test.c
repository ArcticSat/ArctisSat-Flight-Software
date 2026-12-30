//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File: st16_test.c
// Description:
//  Basic RS485 / NSP / ST-16 communication test.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/task.h>

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "board_definitions.h"
#include "drivers/ST_16_driver.h"
#include "drivers/protocol/rs485.h"
#include "tasks/telemetry.h"
#include "tests/st16_test.h"

#define LOG_SIZE                 2048
#define ATTEMPTS                 3      /* Number of times to try each step */
#define REPLY_TIMEOUT_MS         500
#define COMBINATION_TIMEOUT_MS   2000   /* Includes taking and processing an image */

/* Example READ EDAC and READ RESULT parameters */
#define EDAC_ADDR                0x0000
#define EDAC_LEN                 4
#define RESULT_ADDR              0x0000
#define RESULT_LEN               16

/* Normal operation: power on, boot from NAND and load the control structure (ICD sections 8.17 and 10) */
#define GO_CODE                  0x0B
/* All telemetry except the built-in test result (ICD Table 32) */
#define COMBINATION_BITMAP       0x0007FF

/* How much of each reply to log. printToTerminal() needs each line to be under 245 characters. */
#define MAX_HEX_BYTES            32
#define MAX_TEXT_BYTES           128
/* Stop logging replies when the log has less space than this, to keep room for the results */
#define LOG_SPACE_FOR_RESULTS    768

char *st16_test_log;
static size_t s_log_len;       /* Length of the text in st16_test_log */
static size_t s_log_printed;   /* How much of it has been printed */

/* Allocated from the FreeRTOS heap, because there is almost no static RAM left. It is never freed,
 * so that the log can be read after the test, and because the UART interrupt keeps using the port. */
typedef struct {
    rs485_port_t port;
    st_driver_t st;
    char log[LOG_SIZE];
} test_memory_t;

static test_memory_t *s_test;

/* Add text to the log. It is printed once it ends with a newline. */
static void prvLog(const char *format, ...)
{
    const size_t space = LOG_SIZE - s_log_len;
    va_list args;

    va_start(args, format);
    int len = vsnprintf(&st16_test_log[s_log_len], space, format, args);
    va_end(args);

    if ((len <= 0) || ((size_t)len >= space)) {
        st16_test_log[s_log_len] = '\0';   /* Log is full: leave out text that does not fit */
        return;
    }

    s_log_len += len;
    if (st16_test_log[s_log_len - 1] == '\n') {
        printToTerminal(&st16_test_log[s_log_printed]);
        s_log_printed = s_log_len;
    }
}

static void prvLogReply(const nsp_message_t *reply)
{
    if ((LOG_SIZE - s_log_len) < LOG_SPACE_FOR_RESULTS) {
        return;
    }

    prvLog("    src=0x%02X dest=0x%02X ctrl=0x%02X len=%u\n", reply->src, reply->dest, reply->control, reply->data_len);
    if (reply->data_len == 0) {
        return;
    }

    prvLog("    hex: ");
    for (size_t i = 0; (i < reply->data_len) && (i < MAX_HEX_BYTES); i++) {
        prvLog(" %02X", reply->data[i]);
    }
    prvLog((reply->data_len > MAX_HEX_BYTES) ? " ...\n" : "\n");

    /* Only PING replies and COMBINATION error messages contain text */
    if (((reply->control & NSP_CTRL_CMD_MASK) == ST_CMD_PING) || !(reply->control & NSP_CTRL_ACK)) {
        prvLog("    text: ");
        for (size_t i = 0; (i < reply->data_len) && (i < MAX_TEXT_BYTES); i++) {
            const uint8_t c = reply->data[i];
            prvLog("%c", ((c >= 0x20) && (c < 0x7F)) ? c : '.');
        }
        prvLog((reply->data_len > MAX_TEXT_BYTES) ? " ...\n" : "\n");
    }
}

/* Wait for and log every message of a reply, which ends with the one that has the Final bit set */
static st_status_t prvWaitFullReply(uint32_t timeout_ms)
{
    nsp_message_t reply;
    st_status_t status;

    do {
        status = st_wait_reply(&s_test->st, &reply, timeout_ms);
        if ((status == ST_OK) || (status == ST_ERR_NACK)) {
            prvLogReply(&reply);
        }
    } while ((status == ST_OK) && !(reply.control & NSP_CTRL_PF));
    return status;
}

/*------------------------------------------------------------------------------------------------------------------------------
 * Test steps. Each one makes a single attempt.
 *------------------------------------------------------------------------------------------------------------------------------*/

static st_status_t prvFindAddress(void)
{
    return st_find_address(&s_test->st, REPLY_TIMEOUT_MS);
}

static st_status_t prvPing(void)
{
    st_ping(&s_test->st, s_test->st.st_supervisor_addr);
    return prvWaitFullReply(REPLY_TIMEOUT_MS);
}

static st_status_t prvStartApplication(void)
{
    return st_start_application(&s_test->st, REPLY_TIMEOUT_MS);
}

static st_status_t prvReadTime(void)
{
    st_read_time(&s_test->st);
    return prvWaitFullReply(REPLY_TIMEOUT_MS);
}

static st_status_t prvReadEdac(void)
{
    st_read_edac_short(&s_test->st, EDAC_ADDR, EDAC_LEN);
    return prvWaitFullReply(REPLY_TIMEOUT_MS);
}

static st_status_t prvReadResult(void)
{
    st_read_result_short(&s_test->st, RESULT_ADDR, RESULT_LEN);
    return prvWaitFullReply(REPLY_TIMEOUT_MS);
}

static st_status_t prvGo(void)
{
    st_go(&s_test->st, GO_CODE);
    return prvWaitFullReply(REPLY_TIMEOUT_MS);
}

static st_status_t prvCombination(void)
{
    st_combination(&s_test->st, GO_CODE, COMBINATION_BITMAP);
    return prvWaitFullReply(COMBINATION_TIMEOUT_MS);
}

/* Run a step until it passes, up to ATTEMPTS times. Returns true if it passed. */
static bool prvRunStep(const char *name, st_status_t (*step)(void))
{
    static const char *const results[] = {
        [ST_OK] = "OK",
        [ST_ERR_TIMEOUT] = "no reply",
        [ST_ERR_NACK] = "command rejected",
        [ST_ERR_TX] = "could not send",
    };
    st_status_t status;
    int attempt = 0;

    do {
        attempt++;
        status = step();
        prvLog("[ST16] %s attempt %d/%d: %s\n", name, attempt, ATTEMPTS, results[status]);
        /* Do not retry a rejected command: the star tracker received it and answered */
    } while ((status != ST_OK) && (status != ST_ERR_NACK) && (attempt < ATTEMPTS));

    if (status != ST_OK) {
        prvLog("[ST16] %s FAIL\n", name);
    }
    return status == ST_OK;
}

bool st16_test_run(bool run_optional_commands)
{
    bool pass;

    if (s_test == NULL) {
        s_test = pvPortMalloc(sizeof(*s_test));
        if (s_test == NULL) {
            printToTerminal("[ST16] FAIL: not enough heap to run the test\n");
            return false;
        }
        memset(s_test, 0, sizeof(*s_test));
        st16_test_log = s_test->log;
    }

    s_log_len = 0;
    s_log_printed = 0;
    prvLog("\n[ST16] RS485 / NSP basic communication test\n");

    if (!rs485_init(&s_test->port, STAR_TRACKER_UART, MSS_UART_115200_BAUD)) {
        prvLog("[ST16] FAIL: could not allocate the receive buffer\n");
        return false;
    }
    st_init(&s_test->st, &s_test->port, ST_HOST_ADDR_DEFAULT, ST_SUPERVISOR_ADDR_RX0_TX1);

    /* The later steps cannot work if one of these fails */
    pass = prvRunStep("FIND ADDRESS", prvFindAddress);
    if (pass) {
        prvLog("[ST16] Supervisor address 0x%02X\n", s_test->st.st_supervisor_addr);
        pass = prvRunStep("PING", prvPing) && prvRunStep("START APPLICATION", prvStartApplication);
    }

    if (pass) {
        pass &= prvRunStep("READ TIME", prvReadTime);
        pass &= prvRunStep("READ EDAC", prvReadEdac);
        pass &= prvRunStep("READ RESULT", prvReadResult);

        if (run_optional_commands) {
            pass &= prvRunStep("GO", prvGo);
            pass &= prvRunStep("COMBINATION", prvCombination);
        }
    }

    /* Line errors with no replies suggest that A and B are swapped on the receive pair */
    prvLog("[ST16] UART line errors 0x%02X, bytes dropped %lu\n", s_test->port.line_errors, (unsigned long)s_test->port.rx_dropped);
    prvLog("[ST16] Overall test result: %s\n", pass ? "PASS" : "FAIL");
    return pass;
}

void vTaskST16Test(void *pvParameters)
{
    st16_test_run(pvParameters != NULL);
    vTaskDelete(NULL);
}
