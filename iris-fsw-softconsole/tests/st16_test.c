//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File: st16_test.c
// Description:
//  Basic RS485 / NSP / ST-16 communication test.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#include <FreeRTOS-Kernel/include/FreeRTOS.h>
#include <FreeRTOS-Kernel/include/task.h>

#include <string.h>
#include <stdio.h>
#include <stdarg.h>

#include "board_definitions.h"
#include "drivers/ST_16_driver.h"
#include "drivers/protocol/rs485.h"
#include "tasks/telemetry.h"
#include "tests/st16_test.h"

/*------------------------------------------------------------------------------------------------------------------------------
 * Configuration
 *------------------------------------------------------------------------------------------------------------------------------
 **/

/*
 * NSP address of this flight computer / test host
 */
#define ST16_TEST_MY_ADDR                   0x11

/*
 * Timeout for each ordinary command reply in milliseconds
 */
#define ST16_TEST_TIMEOUT_MS                3000

/*
 * Number of attempts for ordinary commands. Commands that change tracker state
 * (GO, COMBINATION, IMAGE) are sent once only - see prvSendAndWaitEx().
 */
#define ST16_TEST_RETRIES                   3

/*
 * Timeouts for the optional stages, in milliseconds.
 *
 *   GO          : the supervisor acknowledges a GO before it starts booting the
 *                 functional processor ("takes several seconds", ICD Table 108
 *                 notes), so the reply itself is quick.
 *   IMAGE       : "Blank Image Buffer" zeroes the entire 16 MB image region
 *                 before it replies (ICD 6.5.16.4).
 *   COMBINATION : "Up to half a second may elapse between the command and its
 *                 replies in normal mode" (ICD 6.5.17); "tens of seconds may
 *                 elapse" if a self-test is commanded.
 *   probe / poll: single-shot EDAC reads used while polling, deliberately short
 *                 so a silent field cannot stall the test.
 *   self-test   : the sequence of ICD 7.2 is 13 waits of one to two seconds plus
 *                 the functional processor boot; the supervisor overrides its
 *                 own timeout to 30 s for the duration of the test.
 */
#define ST16_TEST_GO_TIMEOUT_MS             1000u
#define ST16_TEST_IMAGE_TIMEOUT_MS          5000u
#define ST16_TEST_COMBINATION_TIMEOUT_MS    3000u
#define ST16_TEST_PROBE_TIMEOUT_MS          300u
#define ST16_TEST_SELFTEST_TIMEOUT_MS       45000u
#define ST16_TEST_SELFTEST_POLL_MS          2000u

/*
 * Powering the functional processor off before a GO that powers it on.
 *
 * ICD Table 108 bit 0 = 1 is "power on functional processor and detector
 * immediately", which the supervisor does with SMBus writes to the functional
 * processor. Two runs ended in SEQUENCE_STATE 0x12 ("functional OFF: SMBus write
 * failed", Table 145) right after such a GO:
 *   23 Dec : GO 0x05 with the functional processor still powered from 22 Dec
 *   28 Dec : GO 0x03 while SEQUENCE_STATE was 0x0A (GO 0x05 a moment earlier)
 * while GO 0x05 after a power cycle (state 0x0B) and COMBINATION 0x0B from the
 * 0x12 state both worked. Every operating procedure of the ICD (7.1.1, 7.1.2,
 * 7.2) starts from Idle with the functional processor off, so the test now sends
 * GO 0x00 (bit 0 = 0, "power off functional processor and detector immediately")
 * and waits for SEQUENCE_STATE 0x0B ("functional OFF (GO, default at startup)")
 * before any GO that powers on. GO 0x00 is a normal powered -> Idle transition
 * (ICD Table 12: "GO requesting functional processor turn-off").
 */
#define ST16_TEST_POWER_OFF_TIMEOUT_MS      5000u
#define ST16_TEST_POWER_OFF_POLL_MS         200u

/*
 * RESULT_LEN (EDAC 0x4C, ICD 6.6.4.14) is read with one attempt, not three.
 *
 * On 28 Dec all three 500 ms attempts timed out and the 300 ms probe right after
 * them answered, so either the field is slow in Maintenance or the probe picked
 * up the late reply of the third attempt. One attempt with a timeout long enough
 * to be the answer itself, plus the elapsed time in the print, tells the two
 * apart.
 */
#define ST16_TEST_EDAC_RESULT_LEN_MS        1000u

/*
 * Optional test stages, run only when st16_test_run(true) is called (i.e. when
 * vTaskST16Test() gets ST16_TEST_RUN_OPTIONAL as pvParameters, see main.c).
 *
 *   APPLICATION : GO 0x07 (ICD 7.1: "turn on the functional processor with a GO
 *                 0x07 command") -> Application state, wait for SEQUENCE_STATE
 *                 0x0A, PING the functional processor application. Bit 2 is set,
 *                 so the functional processor stays powered (Table 108: with
 *                 bit 2 set and bit 5 clear it is powered down by an emergency
 *                 terminate only). Bit 2 must be set here: the EDAC probe of
 *                 28 Dec read TIMEOUT (0x54) = 0x40000000 = 2.0 s (IEEE-754,
 *                 Table 144), so the earlier GO 0x03 would have powered the
 *                 functional processor off about 2 s after the boot and the IMAGE
 *                 stage would have talked to a dead processor.
 *   IMAGE       : IMAGE 0x10 subcommand 3 "Blank Image Buffer" (6.5.16.4).
 *                 Only the Application state accepts IMAGE (6.5.16), and it is
 *                 answered by the functional processor, not the supervisor, so
 *                 the stage is skipped when the APPLICATION stage did not pass
 *                 (28 Dec: IMAGE timed out for 5 s because the functional
 *                 processor had been powered off by a failed GO, which read like
 *                 an IMAGE fault of its own).
 *   PROCESSING  : COMBINATION 0x0B bitmap 0x00001E (ICD 7.1.2) plus
 *                 RESULT_LEN / READ RESULT of the result it produced. Passes on a
 *                 completed cycle (return code bits 4 "full processing" and 5
 *                 "detector image"); "no star solution" (bit 8 clear) is a NOTE,
 *                 the bench has no star field.
 *   SELFTEST    : GO 0x1B (ICD 7.2), about 35 s, functional processor ends up
 *                 powered off. Off by default until the stages above pass.
 */
#define ST16_TEST_STAGE_APPLICATION         1
#define ST16_TEST_STAGE_IMAGE               1
#define ST16_TEST_STAGE_PROCESSING          1
#define ST16_TEST_STAGE_SELFTEST            0

/*
 * Example READ EDAC parameters
 * Adjust if query requires different addresses/lengths
 */
#define ST16_TEST_EDAC_ADDR                 0x0000
#define ST16_TEST_EDAC_LEN                  4

/*
 * EDAC fields used by this test (ICD Table 144).
 *
 *   0x0000 : FLASH_TABLE_CRC (u16) + EDAC_LOAD_SOURCE (u8) - already covered by
 *            ST16_TEST_EDAC_ADDR above
 *   0x0004 : analog telemetry block, 8 IEEE-754 floats (current, bus voltage,
 *            Vdd core / MPU / IO, supervisor temperature, supervisor VDD,
 *            detector VDD)
 *   0x004C : RESULT_LEN (int32) - length of the valid result structure, zeroed
 *            by GO and only filled in once a result exists (ICD 6.6.4.14)
 *   0x005C : SEQUENCE_STATE (u8) - functional processor boot progress, Table 145
 *   0x005D : FUNC_MSG_LEN (u8) + 0x005E..0x0097 : FUNC_MSG, a human-readable
 *            message from the functional processor
 */
#define ST16_TEST_EDAC_ADDR_ANALOG          0x0004u
#define ST16_TEST_EDAC_LEN_ANALOG           32u      /* 8 floats */
#define ST16_TEST_EDAC_ADDR_RESULT_LEN      0x004Cu
#define ST16_TEST_EDAC_ADDR_SEQ_STATE       0x005Cu
#define ST16_TEST_EDAC_ADDR_FUNC_MSG_LEN    0x005Du
#define ST16_TEST_EDAC_ADDR_FUNC_MSG        0x005Eu
#define ST16_TEST_EDAC_FUNC_MSG_MAX         58u      /* 0x5E..0x97 */

/*
 * READ RESULT parameters. The length is no longer hard-coded: RESULT_LEN
 * (EDAC 0x4C) is zero after a GO command and while no result exists (ICD
 * 6.6.4.14), and READ RESULT then NACKs any read (ICD 6.6.5) - which the 22 Dec
 * run showed as a NACK echo of the read. The test therefore asks the tracker
 * how large the result structure is first and reads exactly that, capped so the
 * console stays readable.
 *
 * The cap is 0x48 bytes, which covers the complete primary telemetry block of
 * ICD Table 148 (sequence number, return code, quaternion, angular velocity and
 * epoch time) and still fits in one NSP reply message.
 */
#define ST16_TEST_RESULT_ADDR               0x0000
#define ST16_TEST_RESULT_LEN_MAX            0x48u

/*
 * Functional processor PEEK diagnostic (ICD 6.5.3, Table 21/23).
 *
 * The functional processor answered PING with the ACK bit clear on 22 Dec, so
 * a read-only PEEK is used to confirm that it really executes commands. The
 * first word of functional SRAM holds the bootloader, and the functional
 * processor only accepts 4N peeks to 32-bit aligned addresses, which this is.
 * Purely informational: never fails the test.
 */
#define ST16_TEST_FP_PEEK_ADDR              0x40200000UL
#define ST16_TEST_FP_PEEK_LEN               4u

/*
 * How long to wait for the functional processor to finish booting after
 * GO 0x05 / GO 0x03, and how often to poll SEQUENCE_STATE while waiting.
 * "Loading the functional processor from supervisor flash takes several
 * seconds" (ICD Table 108 notes).
 */
#define ST16_TEST_FP_POLL_MS                2000u
#define ST16_TEST_FP_TIMEOUT_MS             20000u

/*
 * Supervisor NSP addresses to probe, in order of preference (ICD Table 9).
 *
 * 0x0E is the match for this harness: measured on 22 Dec, the tracker answers
 * on 0x0E, i.e. commands in on tracker RS485-1 and replies out on tracker
 * RS485-0. The tracker bootloader may answer more than one address, but after
 * the INIT it only answers the address the INIT was sent to, so the first
 * candidate that replies is kept for every following command.
 *
 * The functional processor address is supervisor + 1 (ICD Table 10).
 */
static const uint8_t s_supervisor_candidates[] = { 0x0Eu, 0x0Cu, 0x0Au, 0x08u };

/*
 * INIT payload that takes the tracker out of the bootloader (ICD Table 12,
 * Table 17): 32-bit little-endian address of the supervisor program to start.
 * 0x00002000 transitions Bootloader -> Idle and the supervisor replies with
 * the address of the program it is about to start (Table 19).
 */
#define ST16_TEST_INIT_IDLE_ADDR            0x00002000UL

/*
 * GO command codes (ICD 6.5.13, Table 108 bit field):
 *   bit 0 : 1 = power on functional processor and detector
 *   bit 1 : 0 = load functional processor software from supervisor flash
 *               (Idle -> Maintenance, takes several seconds)
 *           1 = load it from functional NAND flash (Idle -> Application)
 *   bit 2 : 1 = do not power the functional processor off when done
 *   bit 3 : 1 = load the compact control structure (not allowed with bit 1 = 0)
 *   bit 4 : 1 = execute a built-in test
 *   bit 5 : 1 = keep the functional processor running
 */
#define ST16_TEST_GO_CODE_FP_OFF            0x00u   /* bit 0 clear: power the functional processor off now (Table 108) */
#define ST16_TEST_GO_CODE_MAINTENANCE       0x05u   /* power on, supervisor flash, stay powered */
#define ST16_TEST_GO_CODE_APPLICATION       0x07u   /* power on, NAND flash, stay powered (-> Application, ICD 7.1) */
#define ST16_TEST_GO_CODE_PROCESSING        0x0Bu   /* power on, NAND flash, compact control structure, off when done */
#define ST16_TEST_GO_CODE_SELFTEST          0x1Bu   /* as 0x0B plus built-in test, off when done (ICD 7.2) */

/* Time for the supervisor application to come up after INIT before PINGing */
#define ST16_TEST_INIT_SETTLE_MS            500u

/* (The old fixed 10 s wait for the functional processor is gone: the boot
   progress is now polled through SEQUENCE_STATE, see ST16_TEST_FP_POLL_MS
   and ST16_TEST_FP_TIMEOUT_MS above.) */

/*
 * COMBINATION parameters (ICD 6.5.17, Table 129/130, and ICD 7.1.2).
 *
 * go code 0x0B (Table 108: power on + NAND flash + compact control structure,
 * bit 2 clear) is the "Processing state" transition of ICD 7.1.2. Bit 2 clear
 * means the supervisor turns the functional processor off again when the cycle
 * is complete (SEQUENCE_STATE 0x0C) - the result stays in supervisor memory.
 *
 * The earlier placeholder 0x12 had bit 0 clear (functional processor and
 * detector not powered) and would never have produced a result.
 *
 * bitmap 0x00001E = bits 1..4: return code, attitude quaternion, angular
 * velocity and epoch time (Table 129). That is 0x44 bytes of result data plus
 * the 2-byte "bytes already transmitted" count of Table 131, i.e. 70 bytes in
 * one NSP message, so no reply message is lost. ICD 7.1.2 uses this bitmap for
 * its "trigger and receive results at completion" flow.
 *
 * (The earlier placeholder 0x0007FF asked for 0x950 bytes and therefore for
 * several reply messages, which prvSendAndWait() would have dropped.)
 */
#define ST16_TEST_COMBO_GO_CODE             ST16_TEST_GO_CODE_PROCESSING
#define ST16_TEST_COMBO_BITMAP              0x00001Eu

/* First COMBINATION reply message payload kept for decoding (2 + 0x44 bytes). */
#define ST16_TEST_COMBO_FIRST_MAX           80u

/*
 * Payload of the COMBINATION reply for bitmap 0x00001E: 2 bytes "already
 * transmitted" (Table 131) + 0x44 bytes of Table 129 telemetry = 70 bytes, so
 * it always arrives as one message. The return code is bitmap bit 1, the first
 * field of this bitmap, at offset 2.
 */
#define ST16_TEST_COMBO_PAYLOAD_LEN         0x46u
#define ST16_TEST_COMBO_RC_OFFSET           0x02u

/*
 * IMAGE parameters (ICD 6.5.16, Table 118/122/123).
 *
 * Only the Application state accepts IMAGE, and it is the functional processor
 * that answers it. Subcommand 3 "Blank Image Buffer" writes zero over every
 * byte of an image buffer - a write-only check that needs no readout path, and
 * it leaves the buffer clean for a later test. Buffer 0 is the first of the two
 * image buffers.
 */
#define ST16_TEST_IMAGE_SUBCMD_BLANK        3u
#define ST16_TEST_IMAGE_BUFFER             0u

/*
 * Self-test result structure (ICD 6.6.6, Table 160), 0x02CC bytes in total.
 * The analog frames of steps 1..11 sit back to back from 0x0000, the two test
 * pattern comparisons are signed 32-bit integers at 0x0160 / 0x0164, the
 * hardware telemetry of step 13 is at 0x0188 and the statistics telemetry of
 * step 14 at 0x01E0. Reading past the end of the structure NACKs (ICD 6.6.6:
 * "the structure will be shorter ... the location of the stall may be
 * determined by the missing data"), so each chunk is read separately.
 */
#define ST16_TEST_SELFTEST_LEN              0x02CCu
#define ST16_TEST_SELFTEST_FRAME_LEN        0x0020u
#define ST16_TEST_SELFTEST_FRAME_COUNT      11u
#define ST16_TEST_SELFTEST_PATTERN1_ADDR    0x0160u
#define ST16_TEST_SELFTEST_PATTERN2_ADDR    0x0164u
#define ST16_TEST_SELFTEST_PATTERN_LEN      8u       /* both int32s in one read */
#define ST16_TEST_SELFTEST_HW_TEL_ADDR      0x0188u
#define ST16_TEST_SELFTEST_HW_TEL_LEN       0x0038u
#define ST16_TEST_SELFTEST_STATS_ADDR       0x01E0u
#define ST16_TEST_SELFTEST_STATS_LEN        0x00ACu

/*
 * EDAC 32-bit fields probed around RESULT_LEN (ICD Table 144):
 *
 *   0x0044 SEU_COUNT, 0x0048 SCRUB_INDEX, 0x004C RESULT_LEN,
 *   0x0050 CONTROL_LEN, 0x0054 TIMEOUT, 0x0058 SAMPLE_POINT
 *
 * The 28 Dec run got no reply from RESULT_LEN (0x4C) three times while other
 * EDAC reads answered, so the test reads this whole 32-bit run once each (one
 * attempt, short timeout) to show whether only 0x4C is silent or the whole
 * window around it. Informational: it cannot fail the test.
 */
static const uint16_t s_edac_probe_addrs[] = {
    0x0044u, 0x0048u, 0x004Cu, 0x0050u, 0x0054u, 0x0058u
};
#define ST16_TEST_EDAC_PROBE_LEN            4u

/*------------------------------------------------------------------------------------------------------------------------------
 * Private state
 *------------------------------------------------------------------------------------------------------------------------------*/

/*
 * The star tracker port. Must be zero-initialised before rs485_init()
 * (rs485.h), so it lives at file scope rather than on the task stack. The UART
 * receive interrupt keeps feeding it for as long as the firmware runs.
 */
static rs485_port_t s_port;

static st_driver_t s_st;
static volatile bool s_ready = false;

/*
 * Last reply received.
 *
 * Kept at file scope so the probe helpers can read it after prvWaitReply() has
 * returned. msg->data does not point at this struct: it points into the SLIP
 * decoder buffer inside s_st (st_driver_t.slip_dec) and stays valid until the
 * next call into the driver. That is how every caller below uses it, so copy
 * the payload out with memcpy() before sending another command.
 *
 * Only the ST16Test task touches it.
 */
static nsp_message_t s_reply_msg;

/*
 * Payload of the first COMBINATION reply message (Table 131: 2-byte "bytes
 * already transmitted" count followed by result telemetry), kept because a
 * COMBINATION answer may be several messages and s_reply_msg is reused for the
 * following ones. Same rule as s_reply_msg: only the ST16Test task touches it.
 */
static uint8_t s_combo_first[ST16_TEST_COMBO_FIRST_MAX];

/*------------------------------------------------------------------------------------------------------------------------------
 * Private helpers
 *------------------------------------------------------------------------------------------------------------------------------*/

/*
 * Wait up to timeout ticks for the reply to the last command.
 *
 * The driver owns the receive path now: st_wait_reply() reads the port a byte at
 * a time, SLIP-decodes what arrives and only accepts a message whose source is
 * the address the last command went to and whose control byte carries the same
 * command code (is_expected_reply() in ST_16_driver.c). Anything else is
 * dropped there, so there is no queue to drain or filter here.
 *
 * A NACK is a reply too: the callers decode the failure message (Table 132).
 */
static bool prvWaitReply(nsp_message_t *msg, TickType_t timeout)
{
    st_status_t status = st_wait_reply(&s_st, msg,
                                       (uint32_t)timeout * (uint32_t)portTICK_PERIOD_MS);

    return (status == ST_OK) || (status == ST_ERR_NACK);
}

/*
 * Wait up to timeout ticks for a reply whose source address is expected_src.
 * st_wait_reply() already filters on the address the command was sent to, so
 * the check below is a safety net for a caller that sends to one address and
 * expects another.
 */
static bool prvWaitReplyFrom(uint8_t expected_src, nsp_message_t *msg, TickType_t timeout)
{
    if (prvWaitReply(msg, timeout)) {
        if (msg->src == expected_src) {
            return true;
        }

        printf("[ST16] NOTE: reply from 0x%02X, expected 0x%02X\n", msg->src, expected_src);
    }

    return false;
}

/*
 * printToTerminal() needs each line to be under 245 characters and the printf()
 * in telemetry.c formats into a 256-byte buffer, so an ASCII dump is printed in
 * chunks: the first chunk carries the prefix, the rest continue indented under
 * it. "more" appends " ..." to the last line when the dump was truncated.
 *
 * putchar() is not used on purpose: _write_r() in newlib_stubs.c returns without
 * writing anything unless MICROSEMI_STDIO_THRU_UART is defined, which this build
 * does not define (see Debug/firmware/CMSIS/startup_gcc/subdir.mk), so every
 * putchar() call was a no-op on the bench. printf() is the path that works.
 */
#define ST16_TEST_ASCII_CHUNK               64

static void prvPrintAscii(const char *prefix, const uint8_t *data, uint16_t len, bool more)
{
    char line[ST16_TEST_ASCII_CHUNK + 1];
    uint16_t offset = 0;
    bool first = true;

    if (prefix == NULL) {
        prefix = "";
    }

    if (data == NULL) {
        len = 0u;
    }

    while (offset < len) {
        uint16_t chunk = (uint16_t)(len - offset);

        if (chunk > (uint16_t)ST16_TEST_ASCII_CHUNK) {
            chunk = (uint16_t)ST16_TEST_ASCII_CHUNK;
        }

        for (uint16_t i = 0; i < chunk; i++) {
            uint8_t c = data[offset + i];
            line[i] = ((c >= 0x20u) && (c < 0x7Fu)) ? (char)c : '.';
        }

        line[chunk] = '\0';
        offset = (uint16_t)(offset + chunk);

        printf("%s%s", first ? prefix : "\n    ", line);
        first = false;
    }

    if (first) {
        printf("%s", prefix);
    }

    if (more) {
        printf(" ...");
    }

    printf("\n");
}

static void prvPrintReply(const nsp_message_t *msg)
{
    if (msg == NULL) {
        return;
    }

    printf("    src=0x%02X dest=0x%02X ctrl=0x%02X len=%u\n",
           msg->src,
           msg->dest,
           msg->control,
           msg->data_len);

    if (msg->data_len > 0) {
        /*
         * Hex dump is capped at 32 bytes to keep the console readable, but the
         * ASCII line prints up to 128 bytes: the PING identification strings
         * are 95-108 bytes long (22 Dec run) and the whole string is what tells
         * the supervisor program and the functional processor program apart.
         */
        uint16_t hex_len = msg->data_len;
        uint16_t ascii_len = msg->data_len;

        if (hex_len > 32u) {
            hex_len = 32u;
        }

        if (ascii_len > 128u) {
            ascii_len = 128u;
        }

        printf("    data:  ");
        for (uint16_t i = 0; i < hex_len; i++) {
            printf("%02X ", msg->data[i]);
        }

        if (msg->data_len > hex_len) {
            printf(" ...");
        }

        printf("\n");

        prvPrintAscii("    ascii: ", msg->data, ascii_len, (msg->data_len > ascii_len));
    }
}

/*
 * Success test for a PING reply (ICD 6.5.1 Table 16, 6.3.9).
 *
 * Table 11 says the ACK bit is set when a command was executed, so a cleared
 * ACK bit normally means NACK. PING is a special case though: the reply is a
 * human-readable identification string, and the command itself carries no data
 * field, so a NACK would be a zero-length echo of the command (ICD 6.3.9
 * "NACK reply ... same length as the command message and contain the same data
 * field"). A reply that carries text therefore means the PING was executed even
 * if the tracker left ACK clear - which is exactly what the functional
 * processor did on 22 Dec (control 0x80 with a 95-byte id string).
 */
static bool prvPingReplyOk(const nsp_message_t *msg)
{
    return (msg->data_len > 0u);
}

/*
 * Send one command and wait for its reply.
 *
 * attempts = ST16_TEST_RETRIES : ordinary commands, retried on a timeout.
 * attempts = 1                  : commands that must never be repeated. GO,
 *                                 COMBINATION and IMAGE change tracker state,
 *                                 so a retry is a second command: a second GO
 *                                 restarts the cycle (ICD 6.5.13) and a second
 *                                 COMBINATION starts the tracker again
 *                                 (ICD 6.5.17).
 *
 * required = true  : the caller counts this command in the overall result, so
 *                    a NACK or a timeout is reported as FAIL.
 * required = false : informational / diagnostic command; a NACK or a timeout is
 *                    reported as NOTE and the caller decides what it means.
 *
 * The return value is the same either way.
 */
static bool prvSendAndWaitEx(const char *name,
                             uint8_t dest,
                             st_command_code_t cmd,
                             const uint8_t *data,
                             uint16_t data_len,
                             TickType_t timeout,
                             bool strict_src,
                             bool required,
                             uint8_t attempts)
{
    nsp_message_t *reply = &s_reply_msg;

    if (name == NULL) {
        name = "UNKNOWN";
    }

    if (attempts == 0u) {
        attempts = 1u;
    }

    for (uint32_t attempt = 1; attempt <= (uint32_t)attempts; attempt++) {
        /* st_send_command() calls rs485_flush_rx() itself, so nothing to drain here */
        printf("[ST16] %-24s attempt %u/%u\n",
               name,
               (unsigned)attempt,
               (unsigned)attempts);

        st_send_command(&s_st,
                        dest,
                        cmd,
                        data,
                        data_len,
                        true);

        bool got_reply = strict_src
                         ? prvWaitReplyFrom(dest, reply, timeout)
                         : prvWaitReply(reply, timeout);

        if (got_reply) {
            prvPrintReply(reply);

            /*
             * PING: the reply is the identification string (Table 16), so it is
             * judged on its payload, not on the ACK bit - see prvPingReplyOk().
             */
            if (cmd == ST_CMD_PING) {
                if (!prvPingReplyOk(reply)) {
                    printf("[ST16] %s: %s was NACKed (empty PING reply, control 0x%02X)\n",
                           required ? "FAIL" : "NOTE",
                           name,
                           reply->control);
                    return false;
                }

                if ((reply->control & NSP_CTRL_ACK) == 0u) {
                    printf("[ST16] NOTE: %s answered with ACK clear (control 0x%02X) but with\n",
                           name,
                           reply->control);
                    printf("[ST16]       the identification string, so the PING was executed\n");
                    printf("[ST16]       (ICD 6.3.9: a PING NACK would be a zero-length echo)\n");
                }

                return true;
            }

            /*
             * Table 11: the ACK bit is set in a reply when the command was
             * executed and cleared when it cannot be executed, so a NACK is a
             * failure and not merely a warning.
             */
            if ((reply->control & NSP_CTRL_ACK) == 0u) {
                printf("[ST16] %s: %s was NACKed (control 0x%02X)\n",
                       required ? "FAIL" : "NOTE",
                       name,
                       reply->control);
                return false;
            }

            if ((reply->control & NSP_CTRL_CMD_MASK) != ((uint8_t)cmd & NSP_CTRL_CMD_MASK)) {
                printf("[ST16] WARNING: reply command bits 0x%02X != sent command bits 0x%02X\n",
                       reply->control & NSP_CTRL_CMD_MASK,
                       ((uint8_t)cmd & NSP_CTRL_CMD_MASK));
            }

            return true;
        }

        printf("[ST16] %-24s timeout\n", name);
    }

    printf("[ST16] %-24s %s\n", name, required ? "FAIL" : "no reply (ignored)");
    return false;
}

/* Ordinary command: up to ST16_TEST_RETRIES attempts. */
static bool prvSendAndWait(const char *name,
                           uint8_t dest,
                           st_command_code_t cmd,
                           const uint8_t *data,
                           uint16_t data_len,
                           TickType_t timeout,
                           bool strict_src,
                           bool required)
{
    return prvSendAndWaitEx(name,
                            dest,
                            cmd,
                            data,
                            data_len,
                            timeout,
                            strict_src,
                            required,
                            (uint8_t)ST16_TEST_RETRIES);
}

/*
 * Find the supervisor address the tracker is listening on (ICD Table 9).
 *
 * PING is answered by the bootloader, by the supervisor application and,
 * through the supervisor, by the functional processor, and it changes no
 * state, so it is the safe way to probe. There is no bench probe available,
 * hence the sweep. The first candidate that returns an identification string is
 * committed to s_st and used for INIT and everything after it, because once the
 * supervisor application is running it only answers the address it was INITed
 * on. On this harness the answer comes from 0x0E (22 Dec), which is the first
 * candidate, so the sweep costs no extra time.
 *
 * TEMPORARY: the driver has st_find_address() and st_start_application() for
 * this now, which probe 0x0E and 0x0C only. This four-address sweep is kept
 * until the new harness has been confirmed on the bench, because it is what
 * shows which of the four addresses answer; delete it in favour of
 * st_start_application() afterwards.
 */
static bool prvDiscoverSupervisor(void)
{
    TickType_t timeout = pdMS_TO_TICKS(ST16_TEST_TIMEOUT_MS);
    uint8_t found = 0u;

    printf("[ST16] Probing supervisor NSP addresses (ICD Table 9)\n");

    for (size_t i = 0u; i < (sizeof(s_supervisor_candidates) / sizeof(s_supervisor_candidates[0])); i++) {
        uint8_t addr = s_supervisor_candidates[i];

        printf("[ST16]   PING 0x%02X\n", addr);

        st_send_command(&s_st, addr, ST_CMD_PING, NULL, 0u, true);

        if (prvWaitReplyFrom(addr, &s_reply_msg, timeout)) {
            prvPrintReply(&s_reply_msg);

            if (prvPingReplyOk(&s_reply_msg)) {
                if (found == 0u) {
                    found = addr;
                }
            } else {
                printf("[ST16]   0x%02X NACKed PING (empty reply, control 0x%02X)\n",
                       addr,
                       s_reply_msg.control);
            }
        } else {
            printf("[ST16]   no reply from 0x%02X\n", addr);
        }
    }

    if (found == 0u) {
        printf("[ST16] FAIL: no supervisor answered on 0x0E / 0x0C / 0x0A / 0x08\n");
        printf("[ST16]   Things to check at the bench:\n");
        printf("[ST16]    - harness: our TX -> tracker RS485-1, tracker RS485-0 -> our RX\n");
        printf("[ST16]      (0x0E = commands in on RS485-1, replies out on RS485-0, Table 9;\n");
        printf("[ST16]       the address that answers tells you which pair is in use)\n");
        printf("[ST16]    - ICD Table 5: B > A in Mark (idle) - try swapping A/B\n");
        printf("[ST16]    - DE/nRE on PA3/PA4 toggling, 115200 8N1, common ground\n");
        printf("[ST16]    - tracker powered (0.23 W while in bootloader)\n");
        return false;
    }

    st_set_address(&s_st, found);

    printf("[ST16] Supervisor 0x%02X, functional 0x%02X (ICD Table 10)\n",
           s_st.st_supervisor_addr,
           s_st.st_functional_addr);

    return true;
}

/*
 * Read an EDAC field through the supervisor (ICD 6.5.11, short READ EDAC).
 *
 * Command data: 2-byte little-endian EDAC address + 1-byte length.
 * Reply data:   the same 2-byte address followed by the requested bytes
 *               (verified on 22 Dec: 00 00 2E EA 01 00 for address 0x0000,
 *               length 4), so the payload starts at data[2].
 *
 * Returns the number of payload bytes now in s_reply_msg, or -1 if the command
 * was NACKed, timed out, or the reply does not echo the requested address.
 *
 * required has the same meaning as in prvSendAndWait(): false for the
 * informational fields, so a NACK is reported as NOTE rather than FAIL.
 */
static int prvReadEdac(const char *name, uint16_t addr, uint8_t len, bool required)
{
    TickType_t timeout = pdMS_TO_TICKS(ST16_TEST_TIMEOUT_MS);
    uint8_t edac_cmd[3];

    edac_cmd[0] = (uint8_t)(addr & 0xFFu);
    edac_cmd[1] = (uint8_t)((addr >> 8) & 0xFFu);
    edac_cmd[2] = len;

    if (!prvSendAndWait(name,
                        s_st.st_supervisor_addr,
                        ST_CMD_READ_EDAC,
                        edac_cmd,
                        (uint16_t)sizeof(edac_cmd),
                        timeout,
                        true,
                        required)) {
        return -1;
    }

    if ((s_reply_msg.data_len < 2u) ||
        (s_reply_msg.data[0] != edac_cmd[0]) ||
        (s_reply_msg.data[1] != edac_cmd[1])) {
        printf("[ST16] WARNING: %s reply does not echo EDAC address 0x%04X\n",
               name,
               (unsigned)addr);
        return -1;
    }

    return (int)(s_reply_msg.data_len - 2u);
}

/*
 * Little-endian payload helpers. All of them take a pointer to the first byte of
 * the field, so the same code serves the EDAC / result payload in s_reply_msg
 * (which starts at data[2]) and the copy of a COMBINATION reply payload.
 */
static uint32_t prvMsgU32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static float prvMsgF32(const uint8_t *p)
{
    uint32_t bits = prvMsgU32(p);
    float value;

    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* 64-bit IEEE value: quaternion, angular velocity and epoch of Table 148. */
static double prvMsgF64(const uint8_t *p)
{
    uint64_t bits = 0u;
    double value;

    for (uint8_t i = 0u; i < 8u; i++) {
        bits |= ((uint64_t)p[i]) << (8u * i);
    }

    memcpy(&value, &bits, sizeof(value));
    return value;
}

/* Little-endian helpers for EDAC payloads (payload starts at data[2]). */
static uint32_t prvReplyU32(uint16_t offset)
{
    return prvMsgU32(&s_reply_msg.data[offset]);
}

static float prvReplyFloat(uint16_t offset)
{
    return prvMsgF32(&s_reply_msg.data[offset]);
}

/*
 * SEQUENCE_STATE names (ICD Table 145).
 */
static const char *prvSequenceStateName(uint8_t state)
{
    static const char *const names[] = {
        "main power switch ON",                       /* 0x00 */
        "1.8 V I/O rail DC/DC started",               /* 0x01 */
        "2.8 V detector LDO started",                 /* 0x02 */
        "core Vdd DC/DC started",                     /* 0x03 */
        "MPU Vdd DC/DC started",                      /* 0x04 */
        "functional /Reset released",                 /* 0x05 */
        "receiving functional ASIC ID message",       /* 0x06 */
        "commanding functional boot state",           /* 0x07 */
        "loading functional program from flash",      /* 0x08 */
        "functional processor booting",               /* 0x09 */
        "functional software running",                /* 0x0A */
        "functional OFF (GO, default at startup)",    /* 0x0B */
        "functional OFF: completion reported",        /* 0x0C */
        "functional OFF: ASIC ID timeout",            /* 0x0D */
        "functional OFF: boot state timeout",         /* 0x0E */
        "functional OFF: program load timeout",       /* 0x0F */
        "functional OFF: software-running timeout",   /* 0x10 */
        "functional OFF: normal-run timeout",         /* 0x11 */
        "functional OFF: SMBus write failed",         /* 0x12 */
        "functional OFF: emergency terminate",        /* 0x13 */
        "supervisor Vdd low-voltage dropout",         /* 0x14 */
        "functional OFF: boot message parity error",  /* 0x15 */
        "functional OFF: boot UART FIFO overflow"     /* 0x16 */
    };

    if (state < (uint8_t)(sizeof(names) / sizeof(names[0]))) {
        return names[state];
    }

    return "unknown";
}

/*
 * One-line remedy for the SEQUENCE_STATE values of Table 145 that mean the
 * functional processor failed rather than finished. NULL for the rest (booting
 * states, 0x0A running, 0x0B off by GO, 0x0C completion reported).
 */
static const char *prvSequenceStateHint(uint8_t state)
{
    switch (state) {
        case 0x12u:
            return "SMBus write failed: the supervisor could not command the functional processor - seen when a GO with bit 0 (power on) arrives while it is already powered; GO 0x00 first (ICD Table 108)";
        case 0x0Du:
        case 0x0Eu:
        case 0x0Fu:
        case 0x10u:
        case 0x11u:
            return "the supervisor powered the functional processor off on a timeout before it reported running (ICD Table 145, 6.6.4.16 TIMEOUT)";
        case 0x13u:
            return "emergency terminate";
        case 0x14u:
            return "supervisor Vdd low-voltage dropout - check the supply";
        case 0x15u:
        case 0x16u:
            return "boot message corrupted (parity error / UART FIFO overflow) - check the harness";
        default:
            return NULL;
    }
}


/*
 * Wait for the functional processor to report that its software is running
 * (SEQUENCE_STATE 0x0A, Table 145).
 *
 * This replaces the blind 10 s wait that used to follow GO: it reports exactly
 * how far the boot got and stops immediately on the terminal "turned off"
 * states (0x0C..0x16), so a failed boot is not waited out.
 */
static bool prvWaitFpRunning(void)
{
    TickType_t start = xTaskGetTickCount();
    TickType_t timeout = pdMS_TO_TICKS(ST16_TEST_FP_TIMEOUT_MS);
    uint8_t last_state = 0xFFu;

    for (;;) {
        int n = prvReadEdac("READ EDAC SEQ_STATE",
                            ST16_TEST_EDAC_ADDR_SEQ_STATE,
                            1u,
                            false);

        if (n >= 1) {
            uint8_t state = s_reply_msg.data[2];

            if (state != last_state) {
                printf("[ST16] SEQUENCE_STATE 0x%02X: %s\n",
                       state,
                       prvSequenceStateName(state));
                last_state = state;
            }

            if (state == 0x0Au) {
                printf("[ST16] Functional processor software is running\n");
                return true;
            }

            /*
             * 0x0C..0x16: the supervisor already turned the functional
             * processor off again, so waiting longer cannot help. 0x0B (off by
             * GO, the power-up default) is not treated as fatal: it can simply
             * mean the GO has not started the sequencer yet.
             */
            if (state >= 0x0Cu) {
                const char *hint = prvSequenceStateHint(state);

                printf("[ST16] FAIL: supervisor turned the functional processor off (0x%02X)\n",
                       (unsigned)state);

                if (hint != NULL) {
                    printf("[ST16]       %s\n", hint);
                }

                return false;
            }
        }

        if ((xTaskGetTickCount() - start) >= timeout) {
            printf("[ST16] FAIL: functional processor not running after %u ms (last SEQUENCE_STATE 0x%02X)\n",
                   (unsigned)ST16_TEST_FP_TIMEOUT_MS,
                   (unsigned)last_state);
            return false;
        }

        vTaskDelay(pdMS_TO_TICKS(ST16_TEST_FP_POLL_MS));
    }
}

/*
 * Informational PEEK of the functional processor (ICD 6.5.3, Table 21/23).
 *
 * The functional processor answered PING with the ACK bit clear on 22 Dec, so
 * this read-only PEEK of the first word of functional SRAM is used to confirm
 * that it really executes commands. It never fails the test: the reply is
 * judged on its contents (address echo + data, Table 23) rather than on ACK,
 * and a NACK is reported as a note.
 */
static void prvPeekFp(void)
{
    TickType_t timeout = pdMS_TO_TICKS(ST16_TEST_TIMEOUT_MS);
    uint32_t echoed;

    printf("[ST16] %-24s 0x%08lX x %u bytes\n",
           "PEEK functional",
           (unsigned long)ST16_TEST_FP_PEEK_ADDR,
           (unsigned)ST16_TEST_FP_PEEK_LEN);

    st_peek(&s_st,
            s_st.st_functional_addr,
            ST16_TEST_FP_PEEK_ADDR,
            (uint8_t)ST16_TEST_FP_PEEK_LEN);

    if (!prvWaitReplyFrom(s_st.st_functional_addr, &s_reply_msg, timeout)) {
        printf("[ST16] NOTE: PEEK functional: no reply (continuing)\n");
        return;
    }

    prvPrintReply(&s_reply_msg);

    /* A short PEEK NACK is an echo of the 5-byte command (ICD 6.3.9). */
    if (((s_reply_msg.control & NSP_CTRL_ACK) == 0u) && (s_reply_msg.data_len == 5u)) {
        printf("[ST16] NOTE: PEEK functional was NACKed (5-byte command echo)\n");
        return;
    }

    if (s_reply_msg.data_len < (uint16_t)(4u + ST16_TEST_FP_PEEK_LEN)) {
        printf("[ST16] NOTE: PEEK functional: reply too short for address + data (len %u)\n",
               (unsigned)s_reply_msg.data_len);
        return;
    }

    echoed = prvReplyU32(0u);

    if (echoed != ST16_TEST_FP_PEEK_ADDR) {
        printf("[ST16] NOTE: PEEK functional: reply echoes address 0x%08lX, expected 0x%08lX\n",
               (unsigned long)echoed,
               (unsigned long)ST16_TEST_FP_PEEK_ADDR);
        return;
    }

    printf("[ST16] PEEK 0x%08lX =", (unsigned long)ST16_TEST_FP_PEEK_ADDR);
    for (uint16_t i = 4u; i < (uint16_t)(4u + ST16_TEST_FP_PEEK_LEN); i++) {
        printf(" %02X", s_reply_msg.data[i]);
    }
    printf("  (ACK bit %s)\n",
           ((s_reply_msg.control & NSP_CTRL_ACK) != 0u) ? "set" : "clear");
}

/*
 * Analog telemetry snapshot (EDAC 0x04..0x23, Table 144): eight IEEE-754
 * floats giving current, the supply rails and the supervisor temperature.
 * Informational only.
 *
 * printf is newlib-nano without -u _printf_float, so %f is not available;
 * the values are scaled to integers before printing.
 */
static void prvPrintAnalogTelemetry(void)
{
    static const char *const names[8] = {
        "ASYNC_CURRENT_SENSE", "ASYNC_BUS_VOLTAGE", "ASYNC_VDD_CORE",
        "ASYNC_VDD_MPU", "ASYNC_VDD_IO", "ASYNC_SUPER_TEMP",
        "ASYNC_SUPER_VDD", "ASYNC_DETEC_VDD"
    };
    static const long scale[8] = { 1000000L, 1000L, 1000L, 1000L, 1000L, 100L, 1000L, 1000L };
    static const char *const unit[8] = { "uA", "mV", "mV", "mV", "mV", "Cx100", "mV", "mV" };

    if (prvReadEdac("READ EDAC ANALOG",
                    ST16_TEST_EDAC_ADDR_ANALOG,
                    (uint8_t)ST16_TEST_EDAC_LEN_ANALOG,
                    false) < (int)ST16_TEST_EDAC_LEN_ANALOG) {
        printf("[ST16] NOTE: analog telemetry not available\n");
        return;
    }

    for (uint16_t i = 0u; i < 8u; i++) {
        float value = prvReplyFloat((uint16_t)(2u + (i * 4u)));
        long scaled = (long)((value * (float)scale[i]) + ((value < 0.0f) ? -0.5f : 0.5f));

        printf("[ST16]   %-20s %ld %s\n", names[i], scaled, unit[i]);
    }
}

/*
 * Human-readable notification from the functional processor (FUNC_MSG,
 * EDAC 0x5E..0x97, Table 144). Informational only.
 */
static void prvPrintFuncMsg(void)
{
    int n = prvReadEdac("READ EDAC FUNC_MSG_LEN",
                        ST16_TEST_EDAC_ADDR_FUNC_MSG_LEN,
                        1u,
                        false);

    if (n < 1) {
        printf("[ST16] NOTE: FUNC_MSG_LEN not readable\n");
        return;
    }

    uint8_t msg_len = s_reply_msg.data[2];

    if (msg_len == 0u) {
        printf("[ST16] FUNC_MSG: (empty)\n");
        return;
    }

    if (msg_len > (uint8_t)ST16_TEST_EDAC_FUNC_MSG_MAX) {
        msg_len = (uint8_t)ST16_TEST_EDAC_FUNC_MSG_MAX;
    }

    n = prvReadEdac("READ EDAC FUNC_MSG", ST16_TEST_EDAC_ADDR_FUNC_MSG, msg_len, false);

    if (n <= 0) {
        printf("[ST16] NOTE: no functional processor message available\n");
        return;
    }

    /* The dump is at most ST16_TEST_EDAC_FUNC_MSG_MAX bytes, so it prints as one chunk */
    prvPrintAscii("[ST16] FUNC_MSG: ", &s_reply_msg.data[2], (uint16_t)n, false);
}

/*------------------------------------------------------------------------------------------------------------------------------
 * Result / telemetry decoders
 *
 * printf is newlib-nano without -u _printf_float, so %f is not available: the
 * 64-bit IEEE values of the result structure (ICD Table 148) are printed as
 * +/-integer.frac by prvPrintFixed().
 *----------------------------------------------------------------------------------------------------------------------------*/

static void prvPrintFixed(double value)
{
    unsigned long whole;
    unsigned long frac;

    if (value != value) {                      /* NaN: skipped self-test step */
        printf("NaN");
        return;
    }

    if ((value >= 1.0e9) || (value <= -1.0e9)) {
        printf("%s", (value > 0.0) ? ">1e9" : "<-1e9");
        return;
    }

    if (value < 0.0) {
        printf("-");
        value = -value;
    }

    whole = (unsigned long)value;
    frac = (unsigned long)(((value - (double)whole) * 1000000.0) + 0.5);

    if (frac >= 1000000UL) {
        whole += 1UL;
        frac -= 1000000UL;
    }

    printf("%lu.%06lu", whole, frac);
}

/* Image quality label of the advanced return code (ICD 6.6.5.1.2). */
static const char *prvImageQualityName(uint32_t quality)
{
    switch (quality) {
        case 0u:  return "BAD";
        case 1u:  return "MARGINAL";
        case 2u:  return "GOOD";
        default:  return "reserved";
    }
}

/*
 * Return code (ICD 6.6.5.1, Table 149). p points at the 4 little-endian bytes of
 * the code, either inside a COMBINATION reply or inside the result structure.
 */
static void prvPrintReturnCode(const uint8_t *p)
{
    uint32_t rc = prvMsgU32(p);

    printf("[ST16]   Return code 0x%08lX (ICD Table 149)\n", (unsigned long)rc);
    printf("[ST16]     bit 8      Master Return   : %u\n",
           (unsigned)((rc >> 8) & 1u));
    printf("[ST16]     bits 9-10  Image 1 status  : %u %s\n",
           (unsigned)((rc >> 9) & 3u),
           prvImageQualityName((rc >> 9) & 3u));
    printf("[ST16]     bits 11-12 Image 2 status  : %u %s\n",
           (unsigned)((rc >> 11) & 3u),
           prvImageQualityName((rc >> 11) & 3u));
    printf("[ST16]     bit 13     Rate Source     : %u\n",
           (unsigned)((rc >> 13) & 1u));
    printf("[ST16]     bit 14     Sol 1 consistent: %u\n",
           (unsigned)((rc >> 14) & 1u));
    printf("[ST16]     bit 15     Sol 2 consistent: %u\n",
           (unsigned)((rc >> 15) & 1u));
    printf("[ST16]     legacy bits 0-6: img1=%u img2=%u succ1=%u succ2=%u full=%u det=%u consist=%u\n",
           (unsigned)(rc & 1u),
           (unsigned)((rc >> 1) & 1u),
           (unsigned)((rc >> 2) & 1u),
           (unsigned)((rc >> 3) & 1u),
           (unsigned)((rc >> 4) & 1u),
           (unsigned)((rc >> 5) & 1u),
           (unsigned)((rc >> 6) & 1u));
}

/* Result structure 0x0000 / COMBINATION bitmap bit 0: sequence number. */
static void prvPrintSequenceNumber(const uint8_t *p)
{
    printf("[ST16]   Sequence number   : %lu\n", (unsigned long)prvMsgU32(p));
}

/*
 * Inertial attitude quaternion: 4 x 64-bit IEEE, scalar component first
 * (ICD Table 148 offset 0x0008 / COMBINATION bitmap bit 2).
 */
static void prvPrintQuaternion(const uint8_t *p)
{
    printf("[ST16]   Quaternion (scalar first):\n");

    for (uint8_t i = 0u; i < 4u; i++) {
        printf("[ST16]     q%u = ", (unsigned)i);
        prvPrintFixed(prvMsgF64(p + (uint16_t)(i * 8u)));
        printf("\n");
    }
}

/* Angular velocity: 3 x 64-bit IEEE rad/s in the sensor frame (bit 3). */
static void prvPrintRate(const uint8_t *p)
{
    printf("[ST16]   Angular velocity (rad/s):\n");

    for (uint8_t i = 0u; i < 3u; i++) {
        uint16_t off = (uint16_t)(i * 8u);
        double value = prvMsgF64(p + off);

        printf("[ST16]     w%c = ", (char)('x' + (int)i));
        prvPrintFixed(value);

        /*
         * NaN with Master Return clear is what the tracker returns for a cycle
         * without a star solution (ICD 6.6.5.1.1: quaternion and omega are
         * zeroed). The raw bytes tell a real "not computed" apart from a byte
         * order or offset fault, so they are shown whenever the value is NaN.
         */
        if (value != value) {
            printf(" (raw");
            for (uint8_t b = 0u; b < 8u; b++) {
                printf(" %02X", p[off + b]);
            }
            printf(")");
        }

        printf("\n");
    }
}

/* Epoch time: 64-bit IEEE seconds since the command (ICD 6.6.5.2, bit 4). */
static void prvPrintEpoch(const uint8_t *p)
{
    printf("[ST16]   Epoch time (s)   : ");
    prvPrintFixed(prvMsgF64(p));
    printf("\n");
}

/*------------------------------------------------------------------------------------------------------------------------------
 * Multi-message replies (COMBINATION / READ RESULT) and single-shot EDAC reads
 *----------------------------------------------------------------------------------------------------------------------------*/

/*
 * Send one command that may be answered by several reply messages and collect
 * them all: the final message has the PF bit set, every earlier one has it
 * clear (ICD 6.5.15 READ RESULT, 6.5.17 COMBINATION).
 *
 * The command is sent once and never retried - see prvSendAndWaitEx().
 *
 * first / first_max / first_len: optional buffer that receives a copy of the
 * payload of the first reply message for decoding; later messages are only
 * counted and printed, because the full reply of a large COMBINATION bitmap is
 * bigger than the 512-byte NSP payload.
 *
 * Returns true when a reply arrived and the first message carried the ACK bit.
 * A failure reply (Table 132: ACK clear, sequence state + error message) is
 * decoded and reported as a NACK.
 */
static bool prvSendAndCollect(const char *name,
                              uint8_t dest,
                              st_command_code_t cmd,
                              const uint8_t *data,
                              uint16_t data_len,
                              TickType_t timeout,
                              bool required,
                              uint8_t *first,
                              uint16_t first_max,
                              uint16_t *first_len,
                              uint32_t *total_len)
{
    uint16_t messages = 0u;
    uint32_t total = 0u;
    uint8_t first_ctrl = 0u;
    bool have_first = false;

    if (first_len != NULL) {
        *first_len = 0u;
    }

    if (total_len != NULL) {
        *total_len = 0u;
    }

    printf("[ST16] %-24s sent once (no retry)\n", name);

    st_send_command(&s_st, dest, cmd, data, data_len, true);

    for (;;) {
        if (!prvWaitReplyFrom(dest, &s_reply_msg, timeout)) {
            if (messages == 0u) {
                printf("[ST16] %-24s timeout, %s\n",
                       name,
                       required ? "FAIL" : "no reply (ignored)");
            } else {
                printf("[ST16] %-24s FAIL: %u message(s), %lu bytes, last one with PF clear\n",
                       name,
                       (unsigned)messages,
                       (unsigned long)total);
            }

            if (total_len != NULL) {
                *total_len = total;
            }

            return false;
        }

        messages++;
        prvPrintReply(&s_reply_msg);

        if (!have_first) {
            have_first = true;
            first_ctrl = s_reply_msg.control;

            if ((first != NULL) && (first_len != NULL)) {
                uint16_t copy = s_reply_msg.data_len;

                if (copy > first_max) {
                    copy = first_max;
                }

                memcpy(first, s_reply_msg.data, copy);
                *first_len = copy;
            }
        }

        total += (uint32_t)s_reply_msg.data_len;

        if ((s_reply_msg.control & NSP_CTRL_PF) != 0u) {
            break;
        }
    }

    if (total_len != NULL) {
        *total_len = total;
    }

    printf("[ST16] %-24s %u message(s), %lu payload bytes\n",
           name,
           (unsigned)messages,
           (unsigned long)total);

    if ((first_ctrl & NSP_CTRL_ACK) == 0u) {
        printf("[ST16] %s: %s was NACKed (control 0x%02X)\n",
               required ? "FAIL" : "NOTE",
               name,
               first_ctrl);

        /* Failure reply format, Table 132: sequence state + error message. */
        if ((first != NULL) && (first_len != NULL) && (*first_len > 0u)) {
            printf("[ST16]   SEQUENCE_STATE 0x%02X: %s\n",
                   first[0],
                   prvSequenceStateName(first[0]));
            /* byte 0 is the sequence state, the message text starts at byte 1 */
            prvPrintAscii("[ST16]   message: ",
                          &first[1],
                          (uint16_t)(*first_len - 1u),
                          false);
        }

        return false;
    }

    return true;
}

/*
 * Fields of a COMBINATION reply (ICD Table 129), in the order in which they are
 * returned once the 2-byte "bytes already transmitted" count of Table 131 has
 * been skipped: only the fields whose bitmap bit is set are present, back to
 * back, in increasing bit order.
 */
typedef struct {
    uint8_t     bit;
    uint16_t    length;
    const char *name;
} st16_combo_field_t;

static const st16_combo_field_t s_combo_fields[] = {
    { 0u, 0x0004u, "Sequence Number" },
    { 1u, 0x0004u, "Return Code" },
    { 2u, 0x0020u, "Attitude Quaternion" },
    { 3u, 0x0018u, "Angular Velocity" },
    { 4u, 0x0008u, "Epoch time" }
};

/*
 * Decode a successful COMBINATION reply (Table 131: 2-byte count, then the
 * result telemetry of Table 129 for every bit set in bitmap).
 */
static void prvDecodeCombination(const uint8_t *payload, uint16_t len, uint32_t bitmap)
{
    uint16_t pos = 2u;
    uint16_t transmitted;

    if (len < 2u) {
        printf("[ST16] NOTE: COMBINATION reply too short (%u bytes)\n", (unsigned)len);
        return;
    }

    transmitted = (uint16_t)((uint16_t)payload[0] | ((uint16_t)payload[1] << 8));
    printf("[ST16] COMBINATION reply (Table 131): %u bytes already transmitted, %u payload bytes\n",
           (unsigned)transmitted,
           (unsigned)len);

    for (size_t i = 0u; i < (sizeof(s_combo_fields) / sizeof(s_combo_fields[0])); i++) {
        const st16_combo_field_t *field = &s_combo_fields[i];

        if ((bitmap & (uint32_t)(1uL << field->bit)) == 0u) {
            continue;
        }

        if (((uint32_t)pos + (uint32_t)field->length) > (uint32_t)len) {
            printf("[ST16] NOTE: reply is %u bytes, %s needs %u more (bitmap 0x%06lX)\n",
                   (unsigned)len,
                   field->name,
                   (unsigned)field->length,
                   (unsigned long)bitmap);
            return;
        }

        switch (field->bit) {
            case 0u: prvPrintSequenceNumber(&payload[pos]); break;
            case 1u: prvPrintReturnCode(&payload[pos]); break;
            case 2u: prvPrintQuaternion(&payload[pos]); break;
            case 3u: prvPrintRate(&payload[pos]); break;
            case 4u: prvPrintEpoch(&payload[pos]); break;
            default: break;
        }

        pos = (uint16_t)(pos + field->length);
    }

    if (pos < len) {
        printf("[ST16]   (%u further reply bytes not decoded)\n", (unsigned)(len - pos));
    }
}

/*
 * Quiet single-attempt READ EDAC used while polling: no retry, no error print,
 * short timeout. Returns the number of payload bytes now in
 * s_reply_msg.data[2..], or -1 if the field did not answer.
 */
static int prvReadEdacOnceTimed(uint16_t addr, uint8_t len, uint32_t timeout_ms, uint32_t *elapsed_ms)
{
    uint8_t edac_cmd[3];
    TickType_t start;

    if (elapsed_ms != NULL) {
        *elapsed_ms = 0u;
    }

    edac_cmd[0] = (uint8_t)(addr & 0xFFu);
    edac_cmd[1] = (uint8_t)((addr >> 8) & 0xFFu);
    edac_cmd[2] = len;

    st_send_command(&s_st,
                    s_st.st_supervisor_addr,
                    ST_CMD_READ_EDAC,
                    edac_cmd,
                    (uint16_t)sizeof(edac_cmd),
                    true);

    start = xTaskGetTickCount();

    bool got_reply = prvWaitReplyFrom(s_st.st_supervisor_addr,
                                      &s_reply_msg,
                                      pdMS_TO_TICKS(timeout_ms));

    if (elapsed_ms != NULL) {
        *elapsed_ms = (uint32_t)(xTaskGetTickCount() - start) * (uint32_t)portTICK_PERIOD_MS;
    }

    if (!got_reply) {
        return -1;
    }

    if (((s_reply_msg.control & NSP_CTRL_ACK) == 0u) ||
        (s_reply_msg.data_len < 2u) ||
        (s_reply_msg.data[0] != edac_cmd[0]) ||
        (s_reply_msg.data[1] != edac_cmd[1])) {
        return -1;
    }

    return (int)(s_reply_msg.data_len - 2u);
}

static int prvReadEdacOnce(uint16_t addr, uint8_t len)
{
    return prvReadEdacOnceTimed(addr, len, (uint32_t)ST16_TEST_PROBE_TIMEOUT_MS, NULL);
}

/*
 * Informational probe of the 32-bit EDAC fields around RESULT_LEN (Table 144).
 * Never fails the test; it only shows which of them answer.
 */
static void prvProbeEdacFields(void)
{
    static const char *const names[] = {
        "SEU_COUNT", "SCRUB_INDEX", "RESULT_LEN",
        "CONTROL_LEN", "TIMEOUT", "SAMPLE_POINT"
    };

    printf("[ST16] EDAC probe 0x0044..0x0058, one attempt each (ICD Table 144)\n");

    for (size_t i = 0u; i < (sizeof(s_edac_probe_addrs) / sizeof(s_edac_probe_addrs[0])); i++) {
        uint16_t addr = s_edac_probe_addrs[i];
        uint32_t elapsed_ms = 0u;
        int n = prvReadEdacOnceTimed(addr,
                                     (uint8_t)ST16_TEST_EDAC_PROBE_LEN,
                                     (uint32_t)ST16_TEST_PROBE_TIMEOUT_MS,
                                     &elapsed_ms);

        if (n >= (int)ST16_TEST_EDAC_PROBE_LEN) {
            printf("[ST16]   0x%04X %-12s = 0x%08lX (%lu)  in %lu ms\n",
                   (unsigned)addr,
                   names[i],
                   (unsigned long)prvReplyU32(2u),
                   (unsigned long)prvReplyU32(2u),
                   (unsigned long)elapsed_ms);
        } else {
            printf("[ST16]   0x%04X %-12s : no reply / NACK after %lu ms\n",
                   (unsigned)addr,
                   names[i],
                   (unsigned long)elapsed_ms);
        }
    }
}

/*------------------------------------------------------------------------------------------------------------------------------
 * Optional stages
 *----------------------------------------------------------------------------------------------------------------------------*/

/*
 * GO (ICD 6.5.13, Table 108) to the supervisor, sent exactly once. The reply
 * echoes the GO code (Table 110).
 *
 * required = false is used for GO 0x00, which only prepares the state for the
 * next GO: a silent or NACKed GO 0x00 is a NOTE, and the GO that follows reports
 * the failure itself.
 */
static bool prvGoOnce(const char *name, uint8_t go_code, bool required)
{
    if (!prvSendAndWaitEx(name,
                          s_st.st_supervisor_addr,
                          ST_CMD_GO,
                          &go_code,
                          (uint16_t)sizeof(go_code),
                          pdMS_TO_TICKS(ST16_TEST_GO_TIMEOUT_MS),
                          true,
                          required,
                          1u)) {
        return false;
    }

    if ((s_reply_msg.data_len >= 1u) && (s_reply_msg.data[0] == go_code)) {
        printf("[ST16] %s: GO 0x%02X accepted\n", name, (unsigned)go_code);
    } else {
        printf("[ST16] %s: %s: GO reply does not echo the GO code 0x%02X\n",
               required ? "WARNING" : "NOTE",
               name,
               (unsigned)go_code);
    }

    return true;
}

/*
 * SEQUENCE_STATE (EDAC 0x5C, u8, ICD Table 145) read without printing anything:
 * the quiet building block of the power-off poll and of prvPrintSeqState().
 * Returns the state 0..0xFF, or -1 when the field did not answer.
 */
static int prvReadSeqStateOnce(void)
{
    if (prvReadEdacOnce((uint16_t)ST16_TEST_EDAC_ADDR_SEQ_STATE, 1u) < 1) {
        return -1;
    }

    return (int)s_reply_msg.data[2];
}

/* Print SEQUENCE_STATE once; "when" says which point of the flow this is. */
static void prvPrintSeqState(const char *when)
{
    int state = prvReadSeqStateOnce();

    if (state < 0) {
        printf("[ST16] SEQUENCE_STATE %s: no reply (READ EDAC 0x5C)\n", when);
        return;
    }

    uint8_t value = (uint8_t)state;
    const char *hint = prvSequenceStateHint(value);

    printf("[ST16] SEQUENCE_STATE %s: 0x%02X (%s)\n",
           when,
           (unsigned)value,
           prvSequenceStateName(value));

    if (hint != NULL) {
        printf("[ST16]       %s\n", hint);
    }
}

/*
 * Bring the functional processor to a known OFF state before a GO that powers it
 * on - see ST16_TEST_POWER_OFF_TIMEOUT_MS above for the evidence.
 *
 * GO 0x00 is only sent when SEQUENCE_STATE is not already 0x0B, so the rerun
 * output shows at a glance whether the tracker came up with the functional
 * processor off (28 Dec: it did, state 0x0B right after INIT).
 *
 * Returns true when SEQUENCE_STATE 0x0B was reached (or was already there).
 * "why" names the command this prepares for and is used in the prints only.
 */
static bool prvPowerOffFp(const char *why)
{
    uint32_t timeout_ms = (uint32_t)ST16_TEST_POWER_OFF_TIMEOUT_MS;
    TickType_t start;
    uint8_t last_state = 0xFFu;
    uint8_t state_byte;
    int state = prvReadSeqStateOnce();

    if (state == 0x0B) {
        printf("[ST16] SEQUENCE_STATE 0x0B, functional processor off - ready for %s\n", why);
        return true;
    }

    if (state >= 0) {
        printf("[ST16] SEQUENCE_STATE 0x%02X (%s) before %s\n",
               (unsigned)state,
               prvSequenceStateName((uint8_t)state),
               why);
    } else {
        printf("[ST16] SEQUENCE_STATE unknown before %s (READ EDAC 0x5C gave no reply)\n", why);
    }

    printf("[ST16] NOTE: functional processor is not off - sending GO 0x%02X first\n",
           (unsigned)ST16_TEST_GO_CODE_FP_OFF);
    printf("[ST16]       (ICD Table 108 bit 0 = 0, power off; a GO with bit 0 = 1 on a\n");
    printf("[ST16]        powered functional processor ended in SEQUENCE_STATE 0x12)\n");

    (void)prvGoOnce("GO power off", (uint8_t)ST16_TEST_GO_CODE_FP_OFF, false);

    start = xTaskGetTickCount();

    for (;;) {
        state = prvReadSeqStateOnce();

        if (state >= 0) {
            state_byte = (uint8_t)state;

            if (state_byte != last_state) {
                printf("[ST16] SEQUENCE_STATE 0x%02X: %s\n",
                       (unsigned)state_byte,
                       prvSequenceStateName(state_byte));
                last_state = state_byte;
            }

            if (state_byte == 0x0Bu) {
                return true;
            }
        }

        if (((uint32_t)(xTaskGetTickCount() - start) * (uint32_t)portTICK_PERIOD_MS) >= timeout_ms) {
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(ST16_TEST_POWER_OFF_POLL_MS));
    }

    printf("[ST16] NOTE: SEQUENCE_STATE did not reach 0x0B within %lu ms (last 0x%02X)\n",
           (unsigned long)timeout_ms,
           (unsigned)last_state);

    const char *hint = prvSequenceStateHint(last_state);

    if (hint != NULL) {
        printf("[ST16]       %s\n", hint);
    }

    printf("[ST16]       power-cycle the tracker if it stays in this state\n");
    return false;
}

/*
 * IMAGE 0x10 subcommand 3 "Blank Image Buffer" (ICD 6.5.16.4, Table 122/123).
 *
 * IMAGE is answered by the functional processor and only accepted in the
 * Application state, and the reply echoes subcommand and buffer index. Sent
 * once: the blanking of the 16 MB image region is not something to repeat on a
 * timeout.
 */
static bool prvImageBlank(void)
{
    uint8_t image_cmd[2];

    image_cmd[0] = (uint8_t)ST16_TEST_IMAGE_SUBCMD_BLANK;
    image_cmd[1] = (uint8_t)ST16_TEST_IMAGE_BUFFER;

    printf("[ST16] %-24s IMAGE 0x%02X subcommand %u buffer %u\n",
           "IMAGE blank buffer",
           (unsigned)ST_CMD_IMAGE,
           (unsigned)image_cmd[0],
           (unsigned)image_cmd[1]);

    st_image(&s_st,
             s_st.st_functional_addr,
             image_cmd,
             (uint16_t)sizeof(image_cmd));

    if (!prvWaitReplyFrom(s_st.st_functional_addr,
                          &s_reply_msg,
                          pdMS_TO_TICKS(ST16_TEST_IMAGE_TIMEOUT_MS))) {
        printf("[ST16] FAIL: IMAGE blank buffer: no reply from 0x%02X in %u ms\n",
               s_st.st_functional_addr,
               (unsigned)ST16_TEST_IMAGE_TIMEOUT_MS);
        return false;
    }

    prvPrintReply(&s_reply_msg);

    if ((s_reply_msg.control & NSP_CTRL_ACK) == 0u) {
        printf("[ST16] FAIL: IMAGE blank buffer was NACKed (control 0x%02X)\n",
               s_reply_msg.control);
        return false;
    }

    if ((s_reply_msg.data_len < 2u) ||
        (s_reply_msg.data[0] != image_cmd[0]) ||
        (s_reply_msg.data[1] != image_cmd[1])) {
        printf("[ST16] FAIL: IMAGE reply does not echo subcommand %u / buffer %u\n",
               (unsigned)image_cmd[0],
               (unsigned)image_cmd[1]);
        return false;
    }

    printf("[ST16] IMAGE blank buffer accepted (ICD 6.5.16.4)\n");
    return true;
}

/*
 * Classify the identification string a functional processor PING returned
 * (ICD Table 16) - s_reply_msg must hold that reply.
 *
 * The functional processor bootloader and the functional processor application
 * both answer PING, so an answer alone does not show which one is running. The
 * banner is the only visible difference: the bootloader says "bootloader"
 * (22-28 Dec), the application does not. A banner without that word is taken as
 * the application; a NACK is not judged here (the PING that produced the reply
 * was already the pass/fail check).
 */
static bool prvFpBannerIsApp(void)
{
    static const char bootloader[] = "bootloader";
    uint16_t len = s_reply_msg.data_len;
    uint16_t needle = (uint16_t)(sizeof(bootloader) - 1u);
    bool is_bootloader = false;

    for (uint16_t i = 0u; (uint16_t)(i + needle) <= len; i++) {
        if (memcmp(&s_reply_msg.data[i], bootloader, needle) == 0) {
            is_bootloader = true;
            break;
        }
    }

    if (is_bootloader) {
        printf("[ST16] NOTE: functional processor answered with its bootloader banner -\n");
        printf("[ST16]       the Application Module image (NAND block 0x8000, ICD 6.5.13\n");
        printf("[ST16]       bit 1 = 1) did not start; APPLICATION state not proven\n");
        return false;
    }

    printf("[ST16] Functional processor banner is not the bootloader: application running\n");
    return true;
}

/*
 * READ RESULT of one chunk of the result structure (ICD 6.5.15, short command:
 * 2-byte address + 1-byte length), single attempt. On success the payload is in
 * s_reply_msg.data[2..].
 *
 * A NACK here is the documented way of saying "beyond the valid area of the
 * result structure" (ICD 6.6.5, 6.6.6), so it is reported as a NOTE and not as a
 * failure: in the self-test it is how the point where the sequence stalled is
 * found.
 */
static bool prvReadResultRaw(const char *what, uint16_t addr, uint8_t len)
{
    uint8_t cmd[3];
    uint16_t payload;

    cmd[0] = (uint8_t)(addr & 0xFFu);
    cmd[1] = (uint8_t)((addr >> 8) & 0xFFu);
    cmd[2] = len;

    if (!prvSendAndWaitEx(what,
                          s_st.st_supervisor_addr,
                          ST_CMD_READ_RESULT,
                          cmd,
                          (uint16_t)sizeof(cmd),
                          pdMS_TO_TICKS(ST16_TEST_TIMEOUT_MS),
                          true,
                          false,
                          1u)) {
        return false;
    }

    if ((s_reply_msg.data_len < 2u) ||
        (s_reply_msg.data[0] != cmd[0]) ||
        (s_reply_msg.data[1] != cmd[1])) {
        printf("[ST16] WARNING: %s: reply does not echo result address 0x%04X\n",
               what,
               (unsigned)addr);
        return false;
    }

    payload = (uint16_t)(s_reply_msg.data_len - 2u);

    if (payload < (uint16_t)len) {
        printf("[ST16] NOTE: %s: only %u of %u bytes returned\n",
               what,
               (unsigned)payload,
               (unsigned)len);
        return false;
    }

    return true;
}

/*
 * Read RESULT_LEN (EDAC 0x4C, ICD 6.6.4.14) and, if it reports a result, read
 * the first ST16_TEST_RESULT_LEN_MAX bytes of the result structure (ICD 6.5.15,
 * 6.6.5) and decode the primary telemetry block (ICD Table 148).
 *
 * GO zeroes RESULT_LEN, so in Maintenance it is 0 and READ RESULT would NACK
 * (ICD 6.6.5): a normal state, not a failure.
 *
 * RESULT_LEN is read once with ST16_TEST_EDAC_RESULT_LEN_MS and not retried: on
 * 28 Dec the three 500 ms attempts in Maintenance all timed out while the 300 ms
 * probe right after them answered. One attempt with the elapsed time in the
 * print shows whether the field always needs more than 500 ms.
 *
 * Returns false only when a result exists but READ RESULT failed.
 */
static bool prvReadResultSummary(void)
{
    uint32_t elapsed_ms = 0u;
    int result_len_n = prvReadEdacOnceTimed((uint16_t)ST16_TEST_EDAC_ADDR_RESULT_LEN,
                                            (uint8_t)sizeof(uint32_t),
                                            (uint32_t)ST16_TEST_EDAC_RESULT_LEN_MS,
                                            &elapsed_ms);

    if (result_len_n < (int)sizeof(uint32_t)) {
        printf("[ST16] NOTE: RESULT_LEN (EDAC 0x4C) not readable in %lu ms, READ RESULT skipped\n",
               (unsigned long)elapsed_ms);
        prvProbeEdacFields();
        return true;
    }

    int32_t result_len = (int32_t)prvReplyU32(2u);

    printf("[ST16] RESULT_LEN = %ld (0x%lX), answered in %lu ms\n",
           (long)result_len,
           (unsigned long)(uint32_t)result_len,
           (unsigned long)elapsed_ms);

    if (result_len == -1) {
        printf("[ST16] NOTE: RESULT_LEN = -1: out-of-order result packets from the\n");
        printf("[ST16]       functional processor (ICD 6.6.4.14)\n");
        return true;
    }

    if (result_len <= 0) {
        printf("[ST16] NOTE: RESULT_LEN=%ld - no result structure yet (zeroed by GO,\n",
               (long)result_len);
        printf("[ST16]       ICD 6.6.4.14), READ RESULT skipped (it would NACK, 6.6.5)\n");
        return true;
    }

    uint16_t read_len = (uint16_t)result_len;

    if (read_len > (uint16_t)ST16_TEST_RESULT_LEN_MAX) {
        printf("[ST16] NOTE: result is %u bytes, reading the first %u\n",
               (unsigned)read_len,
               (unsigned)ST16_TEST_RESULT_LEN_MAX);
        read_len = (uint16_t)ST16_TEST_RESULT_LEN_MAX;
    }

    uint8_t result_cmd[3];
    result_cmd[0] = (uint8_t)(ST16_TEST_RESULT_ADDR & 0xFF);
    result_cmd[1] = (uint8_t)((ST16_TEST_RESULT_ADDR >> 8) & 0xFF);
    result_cmd[2] = (uint8_t)read_len;

    if (!prvSendAndWait("READ RESULT short",
                        s_st.st_supervisor_addr,
                        ST_CMD_READ_RESULT,
                        result_cmd,
                        (uint16_t)sizeof(result_cmd),
                        pdMS_TO_TICKS(ST16_TEST_TIMEOUT_MS),
                        true,
                        true)) {
        return false;
    }

    /* Reply format Table 117: 2-byte address echo, then the result bytes. */
    if ((s_reply_msg.data_len < 2u) ||
        (s_reply_msg.data[0] != result_cmd[0]) ||
        (s_reply_msg.data[1] != result_cmd[1])) {
        printf("[ST16] FAIL: READ RESULT reply does not echo result address 0x%04X\n",
               (unsigned)ST16_TEST_RESULT_ADDR);
        return false;
    }

    uint16_t got = (uint16_t)(s_reply_msg.data_len - 2u);

    printf("[ST16] READ RESULT returned %u bytes\n", (unsigned)got);

    if (got >= 0x08u) {
        prvPrintSequenceNumber(&s_reply_msg.data[2]);
        prvPrintReturnCode(&s_reply_msg.data[6]);
    }

    if (got >= 0x28u) {
        prvPrintQuaternion(&s_reply_msg.data[10]);
    }

    if (got >= 0x40u) {
        prvPrintRate(&s_reply_msg.data[42]);
    }

    if (got >= 0x48u) {
        prvPrintEpoch(&s_reply_msg.data[66]);
    }

    return true;
}

/*
 * Analog frame of the self-test result (ICD Table 159): eight 32-bit IEEE
 * values - current, bus voltage, Vdd core / MPU / IO, supervisor temperature,
 * supervisor Vdd and detector Vdd. The frame sits at s_reply_msg.data[off]
 * (off = 2, the address echo is skipped). Steps that the self-test skipped
 * because the functional processor was already running contain NaN (ICD 7.2).
 */
static void prvPrintAnalogFrame(uint8_t step, uint16_t off)
{
    static const char *const names[8] = {
        "I", "Vbus", "Vcore", "Vmpu", "Vio", "Tsup", "Vsup", "Vdet"
    };
    static const long scale[8] = {
        1000000L, 1000L, 1000L, 1000L, 1000L, 100L, 1000L, 1000L
    };
    static const char *const unit[8] = {
        "uA", "mV", "mV", "mV", "mV", "Cx100", "mV", "mV"
    };

    printf("[ST16]   step %2u:", (unsigned)step);

    for (uint8_t i = 0u; i < 8u; i++) {
        float value = prvMsgF32(&s_reply_msg.data[off + (uint16_t)(i * 4u)]);

        if (value != value) {
            printf(" %s=NaN", names[i]);
        } else {
            long scaled = (long)((value * (float)scale[i]) + ((value < 0.0f) ? -0.5f : 0.5f));

            printf(" %s=%ld%s", names[i], scaled, unit[i]);
        }
    }

    printf("\n");
}

/*
 * Processing stage: COMBINATION go 0x0B, bitmap 0x00001E (ICD 7.1.2 steps 3-4).
 *
 * The tracker boots the functional processor from NAND, runs one attitude
 * cycle and returns the return code, attitude quaternion, angular velocity and
 * epoch time in the COMBINATION reply (Table 129/131). Bit 2 of the GO code is
 * clear, so the supervisor powers the functional processor off again once the
 * cycle is complete; the result stays readable through READ RESULT.
 *
 * What counts as a pass:
 *   structure : ACKed reply (already checked by prvSendAndCollect), at least the
 *               6 bytes needed for the return code, and 70 payload bytes as
 *               computed for bitmap 0x00001E.
 *   content   : return code bits 4 and 5 set, which ICD 6.6.5.1.3 defines as
 *               "images were taken by the detector, and the processing completed
 *               without aborting". Bit 8 (Master Return) is not required: it
 *               needs at least one GOOD image (6.6.5.1.2), i.e. a star field the
 *               bench does not have. The 28 Dec cycle returned 0x30 with the
 *               quaternion zeroed and omega NaN exactly for that reason.
 */
static bool prvComboProcessing(void)
{
    uint8_t cmd[4];
    uint16_t first_len = 0u;
    uint32_t total = 0u;

    cmd[0] = (uint8_t)ST16_TEST_COMBO_GO_CODE;
    cmd[1] = (uint8_t)(ST16_TEST_COMBO_BITMAP & 0xFFu);
    cmd[2] = (uint8_t)((ST16_TEST_COMBO_BITMAP >> 8) & 0xFFu);
    cmd[3] = (uint8_t)((ST16_TEST_COMBO_BITMAP >> 16) & 0xFFu);

    printf("[ST16] %-24s go=0x%02X bitmap=0x%06lX\n",
           "COMBINATION",
           (unsigned)cmd[0],
           (unsigned long)(uint32_t)ST16_TEST_COMBO_BITMAP);

    if (!prvSendAndCollect("COMBINATION",
                           s_st.st_supervisor_addr,
                           ST_CMD_COMBINATION,
                           cmd,
                           (uint16_t)sizeof(cmd),
                           pdMS_TO_TICKS(ST16_TEST_COMBINATION_TIMEOUT_MS),
                           true,
                           s_combo_first,
                           (uint16_t)sizeof(s_combo_first),
                           &first_len,
                           &total)) {
        return false;
    }

    prvDecodeCombination(s_combo_first, first_len, (uint32_t)ST16_TEST_COMBO_BITMAP);

    if (first_len < (uint16_t)(ST16_TEST_COMBO_RC_OFFSET + sizeof(uint32_t))) {
        printf("[ST16] FAIL: COMBINATION reply is %u bytes, too short for the return code\n",
               (unsigned)first_len);
        return false;
    }

    if (first_len != (uint16_t)ST16_TEST_COMBO_PAYLOAD_LEN) {
        printf("[ST16] NOTE: COMBINATION payload is %u bytes, expected %u for bitmap 0x%06lX\n",
               (unsigned)first_len,
               (unsigned)ST16_TEST_COMBO_PAYLOAD_LEN,
               (unsigned long)(uint32_t)ST16_TEST_COMBO_BITMAP);
    }

    uint32_t rc = prvMsgU32(&s_combo_first[ST16_TEST_COMBO_RC_OFFSET]);

    printf("[ST16] Return code 0x%08lX: detector image %s, full processing %s, Master Return %s\n",
           (unsigned long)rc,
           ((rc & 0x20u) != 0u) ? "yes" : "NO",
           ((rc & 0x10u) != 0u) ? "yes" : "NO",
           ((rc & 0x100u) != 0u) ? "set" : "clear");

    if ((rc & 0x20u) == 0u) {
        printf("[ST16] FAIL: bit 5 (detector image) clear - the detector returned no image\n");
        return false;
    }

    if ((rc & 0x10u) == 0u) {
        printf("[ST16] FAIL: bit 4 (full processing) clear - processing did not complete\n");
        return false;
    }

    if ((rc & 0x100u) != 0u) {
        printf("[ST16] Cycle complete and an attitude solution was returned (Master Return set)\n");
    } else {
        printf("[ST16] NOTE: no star solution (Master Return clear), images taken and processing\n");
        printf("[ST16]       completed without aborting (ICD 6.6.5.1.1 / 6.6.5.1.3) - expected\n");
        printf("[ST16]       with no star field in front of the lens\n");
    }

    return true;
}

/*
 * Self-test stage (ICD 7.2, result structure ICD 6.6.6 / Table 160).
 *
 * GO 0x1B runs the built-in test: the supervisor steps through the power-up
 * sequence logging analog telemetry at every step, has the functional
 * processor read two diagonal test pattern images and compare them, gathers
 * hardware and statistics telemetry, and then powers the functional processor
 * off, because bit 2 of GO 0x1B is clear. SEQUENCE_STATE 0x0C ("functional
 * OFF: completion reported", Table 145) is therefore the success state here and
 * 0x0D..0x16 are the failure states.
 *
 * The supervisor overrides its own timeout to 30 s for the duration of the test
 * (ICD 7.2), which is why the poll budget below is ST16_TEST_SELFTEST_TIMEOUT_MS
 * and not the normal one.
 */
static bool prvSelfTest(void)
{
    uint8_t go_code = (uint8_t)ST16_TEST_GO_CODE_SELFTEST;
    TickType_t start;
    uint8_t last_state = 0xFFu;
    int32_t result_len = -1;
    bool have_result_len = false;
    bool complete = false;

    printf("\n");
    printf("[ST16] Stage SELF-TEST: GO 0x%02X (ICD 7.2, about 35 s)\n", (unsigned)go_code);

    /*
     * The self-test powers the rails up itself and logs analog telemetry at
     * every step. ICD 7.2 skips the steps whose rail is already on, and their
     * frames then contain NaN, so the functional processor has to be off first.
     */
    if (!prvPowerOffFp("GO 0x1B (self-test)")) {
        printf("[ST16] NOTE: continuing with the self-test from the current state\n");
    }

    if (!prvGoOnce("GO self-test", go_code, true)) {
        return false;
    }

    start = xTaskGetTickCount();

    for (;;) {
        int n = prvReadEdacOnce(ST16_TEST_EDAC_ADDR_SEQ_STATE, 1u);
        uint8_t state = (n >= 1) ? s_reply_msg.data[2] : 0xFFu;

        if (state != last_state) {
            if (state == 0xFFu) {
                printf("[ST16]   SEQUENCE_STATE not readable during the self-test\n");
            } else {
                printf("[ST16]   SEQUENCE_STATE 0x%02X: %s\n",
                       state,
                       prvSequenceStateName(state));
            }

            last_state = state;
        }

        if (state == 0x0Cu) {
            printf("[ST16]   functional processor powered off, completion reported\n");
            complete = true;
            break;
        }

        if ((state != 0xFFu) && (state >= 0x0Du)) {
            printf("[ST16] FAIL: self-test ended in SEQUENCE_STATE 0x%02X (%s)\n",
                   state,
                   prvSequenceStateName(state));
            break;
        }

        n = prvReadEdacOnce(ST16_TEST_EDAC_ADDR_RESULT_LEN, (uint8_t)sizeof(uint32_t));

        if (n >= (int)sizeof(uint32_t)) {
            result_len = (int32_t)prvReplyU32(2u);
            have_result_len = true;

            if (result_len >= (int32_t)ST16_TEST_SELFTEST_LEN) {
                printf("[ST16]   RESULT_LEN = %ld: self-test result structure complete\n",
                       (long)result_len);
                complete = true;
                break;
            }
        }

        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(ST16_TEST_SELFTEST_TIMEOUT_MS)) {
            printf("[ST16] FAIL: self-test not finished after %u ms (SEQUENCE_STATE 0x%02X",
                   (unsigned)ST16_TEST_SELFTEST_TIMEOUT_MS,
                   (unsigned)last_state);

            if (have_result_len) {
                printf(", RESULT_LEN %ld", (long)result_len);
            }

            printf(")\n");
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(ST16_TEST_SELFTEST_POLL_MS));
    }

    if (!complete) {
        return false;
    }

    printf("[ST16] Self-test result structure (ICD 6.6.6, Table 160):\n");

    /* Steps 1..11: one analog frame of 0x20 bytes each, from 0x0000. */
    for (uint8_t step = 1u; step <= (uint8_t)ST16_TEST_SELFTEST_FRAME_COUNT; step++) {
        uint16_t addr = (uint16_t)((uint16_t)(step - 1u) * ST16_TEST_SELFTEST_FRAME_LEN);

        if (!prvReadResultRaw("READ RESULT analog frame",
                              addr,
                              (uint8_t)ST16_TEST_SELFTEST_FRAME_LEN)) {
            printf("[ST16] FAIL: structure ends before the analog frame of step %u (0x%04X)\n",
                   (unsigned)step,
                   (unsigned)addr);
            printf("[ST16]       the self-test stalled at this step (ICD 6.6.6)\n");
            return false;
        }

        prvPrintAnalogFrame(step, 2u);
    }

    /* Steps 11-12: the two test pattern comparisons, signed 32-bit ints. */
    if (!prvReadResultRaw("READ RESULT pattern check",
                          ST16_TEST_SELFTEST_PATTERN1_ADDR,
                          (uint8_t)ST16_TEST_SELFTEST_PATTERN_LEN)) {
        printf("[ST16] FAIL: no test pattern comparison in the self-test result\n");
        return false;
    }

    int32_t pattern1 = (int32_t)prvReplyU32(2u);
    int32_t pattern2 = (int32_t)prvReplyU32(6u);

    printf("[ST16]   pattern image 1 vs expected: %ld (%s)\n",
           (long)pattern1,
           (pattern1 == 0) ? "MATCH" : "MISMATCH");
    printf("[ST16]   pattern image 2 vs image 1 : %ld (%s)\n",
           (long)pattern2,
           (pattern2 == 0) ? "MATCH" : "MISMATCH");

    bool pass = (pattern1 == 0) && (pattern2 == 0);

    /* Step 13: hardware telemetry (Table 150), 0x38 bytes at 0x0188. */
    if (prvReadResultRaw("READ RESULT hardware telemetry",
                         ST16_TEST_SELFTEST_HW_TEL_ADDR,
                         (uint8_t)ST16_TEST_SELFTEST_HW_TEL_LEN)) {
        uint16_t fixable = (uint16_t)((uint16_t)s_reply_msg.data[2]
                                      | ((uint16_t)s_reply_msg.data[3] << 8));
        uint16_t unfixable = (uint16_t)((uint16_t)s_reply_msg.data[4]
                                        | ((uint16_t)s_reply_msg.data[5] << 8));
        int16_t det_temp = (int16_t)((uint16_t)s_reply_msg.data[14]
                                     | ((uint16_t)s_reply_msg.data[15] << 8));
        uint16_t fp_temp = (uint16_t)((uint16_t)s_reply_msg.data[16]
                                      | ((uint16_t)s_reply_msg.data[17] << 8));
        uint32_t status = prvReplyU32(18u);
        long det_centi = ((long)det_temp * 100L) / 16L;
        long det_frac = det_centi % 100L;

        printf("[ST16]   hardware telemetry: flash errors fixable=%u unfixable=%u, status 0x%08lX\n",
               (unsigned)fixable,
               (unsigned)unfixable,
               (unsigned long)status);
        printf("[ST16]     detector %ld.%02ld C (%d x 1/16 C), functional processor %u C\n",
               det_centi / 100L,
               (det_frac < 0L) ? -det_frac : det_frac,
               (int)det_temp,
               (unsigned)fp_temp);
    } else {
        printf("[ST16] NOTE: no hardware telemetry in the self-test result\n");
    }

    /* Step 14: statistics telemetry (Table 152), 0xAC bytes at 0x01E0. */
    if (prvReadResultRaw("READ RESULT statistics telemetry",
                         ST16_TEST_SELFTEST_STATS_ADDR,
                         (uint8_t)ST16_TEST_SELFTEST_STATS_LEN)) {
        uint16_t rows1 = (uint16_t)((uint16_t)s_reply_msg.data[2]
                                    | ((uint16_t)s_reply_msg.data[3] << 8));
        uint16_t rows2 = (uint16_t)((uint16_t)s_reply_msg.data[4]
                                    | ((uint16_t)s_reply_msg.data[5] << 8));

        printf("[ST16]   statistics telemetry: good rows image 1 = %u, image 2 = %u\n",
               (unsigned)rows1,
               (unsigned)rows2);
    } else {
        printf("[ST16] NOTE: no statistics telemetry in the self-test result\n");
    }

    printf("[ST16] Self-test %s\n", pass ? "PASS" : "FAIL");

    return pass;
}

/*------------------------------------------------------------------------------------------------------------------------------
 * Public API
 *------------------------------------------------------------------------------------------------------------------------------*/

bool st16_test_init(void)
{
    if (s_ready) {
        return true;
    }

    /*
     * rs485_init() takes over the UART's receive interrupt and allocates the
     * 512-byte receive queue from the FreeRTOS heap, so it must be called with
     * the scheduler running. It returns false only when that allocation fails.
     */
    if (!rs485_init(&s_port, STAR_TRACKER_UART, MSS_UART_115200_BAUD)) {
        printf("[ST16] Test init failed: rs485_init() could not allocate the receive queue\n");
        return false;
    }

    /*
     * No address probe here: st16_test_run() sweeps all four NSP addresses
     * itself (ICD Table 9) and commits the one that answers. 0x0E is the
     * default and the first address it tries.
     */
    st_init(&s_st, &s_port, ST16_TEST_MY_ADDR, ST_SUPERVISOR_ADDR_DEFAULT);

    s_ready = true;

    printf("[ST16] Test driver initialized. my=0x%02X supervisor=0x%02X functional=0x%02X\n",
           s_st.my_nsp_addr,
           s_st.st_supervisor_addr,
           s_st.st_functional_addr);

    return true;
}

/*
 * Outcome of one optional stage, printed per stage and again as a one-line
 * summary at the end of the run.
 *
 *   OFF     : the ST16_TEST_STAGE_* switch is 0, the stage was not attempted
 *   SKIPPED : the stage needs a state an earlier stage did not reach (IMAGE
 *             needs the Application state); does not change the overall result
 *   PASS / FAIL
 */
typedef enum {
    ST16_STAGE_OFF = 0,
    ST16_STAGE_SKIPPED,
    ST16_STAGE_PASS,
    ST16_STAGE_FAIL
} st16_stage_result_t;

static const char *prvStageResultName(st16_stage_result_t result)
{
    switch (result) {
        case ST16_STAGE_OFF:     return "off";
        case ST16_STAGE_SKIPPED: return "SKIPPED";
        case ST16_STAGE_PASS:    return "PASS";
        case ST16_STAGE_FAIL:    return "FAIL";
        default:                 return "?";
    }
}

bool st16_test_run(bool run_optional_commands)
{
    bool pass = true;
    TickType_t timeout = pdMS_TO_TICKS(ST16_TEST_TIMEOUT_MS);
    st16_stage_result_t app_result = ST16_STAGE_OFF;
    st16_stage_result_t image_result = ST16_STAGE_OFF;
    st16_stage_result_t processing_result = ST16_STAGE_OFF;
    st16_stage_result_t selftest_result = ST16_STAGE_OFF;

    if (!st16_test_init()) {
        return false;
    }

    printf("\n");
    printf("========================================\n");
    printf(" ST-16 RS485 / NSP Basic Communication Test\n");
    printf("========================================\n");

    /*
     * 1. Find the supervisor. Nothing else can be addressed until the tracker
     *    has answered on one of the four NSP addresses (ICD Table 9).
     *
     *    0x0E is probed first because that is the address this unit answers on
     *    (22 Dec), so the sweep normally succeeds on the first PING.
     */
    if (!prvDiscoverSupervisor()) {
        printf("\n[ST16] Overall test result: FAIL\n");
        printf("========================================\n\n");
        return false;
    }

    /*
     * 2. PING the supervisor on the discovered address (answered by the
     *    bootloader if the tracker is still in it).
     */
    pass &= prvSendAndWait("PING supervisor",
                           s_st.st_supervisor_addr,
                           ST_CMD_PING,
                           NULL,
                           0,
                           timeout,
                           true,
                           true);

    /*
     * 3. INIT 0x00002000: Bootloader -> Idle (ICD Table 12, Table 17).
     *
     * The reply echoes the 32-bit address of the program that is being
     * started (ICD Table 19), so it should match the value sent.
     *
     * This step is deliberately not fatal: only the bootloader accepts this
     * transition, so if the tracker is already in Idle / Maintenance the
     * supervisor will NACK it and the following steps still work.
     */
    uint8_t init_cmd[4];
    init_cmd[0] = (uint8_t)(ST16_TEST_INIT_IDLE_ADDR & 0xFF);
    init_cmd[1] = (uint8_t)((ST16_TEST_INIT_IDLE_ADDR >> 8) & 0xFF);
    init_cmd[2] = (uint8_t)((ST16_TEST_INIT_IDLE_ADDR >> 16) & 0xFF);
    init_cmd[3] = (uint8_t)((ST16_TEST_INIT_IDLE_ADDR >> 24) & 0xFF);

    printf("[ST16] %-24s INIT 0x%08lX\n",
           "INIT idle",
           (unsigned long)ST16_TEST_INIT_IDLE_ADDR);

    st_send_command(&s_st,
                    s_st.st_supervisor_addr,
                    ST_CMD_INIT,
                    init_cmd,
                    (uint16_t)sizeof(init_cmd),
                    true);

    if (prvWaitReplyFrom(s_st.st_supervisor_addr, &s_reply_msg, timeout)) {
        prvPrintReply(&s_reply_msg);

        if ((s_reply_msg.control & NSP_CTRL_ACK) == 0u) {
            printf("[ST16] NOTE: INIT NACKed - tracker is probably already out of the bootloader\n");
        } else if ((s_reply_msg.data_len >= 4u) &&
                   (s_reply_msg.data[0] == init_cmd[0]) &&
                   (s_reply_msg.data[1] == init_cmd[1]) &&
                   (s_reply_msg.data[2] == init_cmd[2]) &&
                   (s_reply_msg.data[3] == init_cmd[3])) {
            printf("[ST16] INIT accepted, starting program at 0x%08lX\n",
                   (unsigned long)ST16_TEST_INIT_IDLE_ADDR);
        } else {
            printf("[ST16] NOTE: INIT reply does not echo the requested address\n");
        }
    } else {
        printf("[ST16] NOTE: no reply to INIT (continuing)\n");
    }

    /* Give the supervisor application time to come up before PINGing it. */
    vTaskDelay(pdMS_TO_TICKS(ST16_TEST_INIT_SETTLE_MS));

    /*
     * 4. PING the supervisor application, now out of the bootloader.
     */
    pass &= prvSendAndWait("PING supervisor (app)",
                           s_st.st_supervisor_addr,
                           ST_CMD_PING,
                           NULL,
                           0,
                           timeout,
                           true,
                           true);

    /*
     * 5. GO 0x05: Idle -> Maintenance (ICD Table 108, Table 12).
     *    Power on the functional processor and detector, boot it from
     *    supervisor flash and leave it powered once booted.
     *    The reply echoes the GO code being executed (ICD Table 110).
     *
     *    The functional processor is powered off first: bit 0 of the GO code
     *    means "power on", and on 23 and 28 Dec a GO with bit 0 set while the
     *    functional processor was already powered ended in SEQUENCE_STATE 0x12.
     *    After a power cycle the state is 0x0B already, so nothing is sent.
     */
    (void)prvPowerOffFp("GO 0x05 (Maintenance)");

    uint8_t go_code = ST16_TEST_GO_CODE_MAINTENANCE;

    if (prvSendAndWait("GO maintenance",
                       s_st.st_supervisor_addr,
                       ST_CMD_GO,
                       &go_code,
                       (uint16_t)sizeof(go_code),
                       timeout,
                       true,
                       true)) {
        if ((s_reply_msg.data_len >= 1u) && (s_reply_msg.data[0] == go_code)) {
            printf("[ST16] GO 0x%02X accepted, functional processor booting\n", go_code);
        } else {
            printf("[ST16] WARNING: GO reply does not echo the GO code\n");
        }
    } else {
        pass = false;
    }

    /*
     * Loading the functional processor from supervisor flash "takes several
     * seconds" (ICD Table 108 notes). Instead of a blind wait, poll
     * SEQUENCE_STATE (EDAC 0x5C, Table 145) through the supervisor until it
     * reports that the functional processor software is running (0x0A). This is
     * the real proof that the tracker reached Maintenance, independent of the
     * functional processor's own NSP reply quirks.
     */
    pass &= prvWaitFpRunning();

    /*
     * 6. PING the functional processor (supervisor address + 1, Table 10).
     */
    pass &= prvSendAndWait("PING functional",
                           s_st.st_functional_addr,
                           ST_CMD_PING,
                           NULL,
                           0,
                           timeout,
                           true,
                           true);

    /*
     * 7. PEEK the functional processor (read-only, informational): confirms it
     *    executes commands and returns data, not just answers PING.
     */
    prvPeekFp();

    /*
     * 8. READ TIME (ICD 6.5.18). A zero result means the realtime clock has not
     *    been initialised yet (WRITE TIME was never sent), which is expected on
     *    a cold bench unit.
     */
    if (prvSendAndWait("READ TIME",
                       s_st.st_supervisor_addr,
                       ST_CMD_READ_TIME,
                       NULL,
                       0,
                       timeout,
                       true,
                       true)) {
        bool all_zero = (s_reply_msg.data_len > 2u);

        for (uint16_t i = 2u; i < s_reply_msg.data_len; i++) {
            if (s_reply_msg.data[i] != 0u) {
                all_zero = false;
                break;
            }
        }

        if (all_zero) {
            printf("[ST16] NOTE: READ TIME returned zero - realtime clock not yet\n");
            printf("[ST16]       initialised (send WRITE TIME first, ICD 6.5.18)\n");
        }
    } else {
        pass = false;
    }

    /*
     * 9. READ EDAC 0x0000 (short): FLASH_TABLE_CRC (u16) + EDAC_LOAD_SOURCE (u8)
     *    (ICD Table 144). On 22 Dec this returned 2E EA 01 -> CRC 0xEA2E, load
     *    source 1, i.e. the supervisor reads its EDAC from NAND.
     */
    int edac_n = prvReadEdac("READ EDAC short",
                             (uint16_t)ST16_TEST_EDAC_ADDR,
                             (uint8_t)ST16_TEST_EDAC_LEN,
                             true);

    if (edac_n >= 2) {
        uint16_t crc = (uint16_t)(s_reply_msg.data[2] | ((uint16_t)s_reply_msg.data[3] << 8));

        printf("[ST16] FLASH_TABLE_CRC=0x%04X", (unsigned)crc);

        if (edac_n >= 3) {
            printf(" EDAC_LOAD_SOURCE=%u", (unsigned)s_reply_msg.data[4]);
        }

        printf("\n");
    } else {
        pass = false;
    }

    /*
     * 10. READ RESULT: only read what RESULT_LEN (EDAC 0x4C, ICD 6.6.4.14)
     *     says is valid. GO zeroes RESULT_LEN and it stays zero until the
     *     functional processor has produced a result, so in Maintenance
     *     RESULT_LEN == 0 and READ RESULT would NACK (ICD 6.6.5). That is a
     *     normal state, not a failure - hence the separate helper.
     */
    pass &= prvReadResultSummary();

    /*
     * 11. Informational EDAC views: analog telemetry and the functional
     *     processor's own message. Neither can fail the test.
     */
    prvPrintAnalogTelemetry();
    prvPrintFuncMsg();

    if (run_optional_commands) {
        bool stage_pass;

        printf("\n");
        printf("[ST16] Optional stages (ST16_TEST_STAGE_* switches in st16_test.c)\n");

        /*
         * Stage APPLICATION (ICD 7.1, Table 108): the functional processor is
         * powered off first, then GO 0x07 powers the functional processor and
         * detector on, boots the functional processor application from NAND
         * flash and leaves it powered (bit 2 = 1). GO is sent once: a retry
         * would be a second GO and restart the transition.
         */
        if (ST16_TEST_STAGE_APPLICATION != 0) {
            printf("\n[ST16] --- Stage APPLICATION ---\n");

            if (!prvPowerOffFp("GO 0x07 (Application)")) {
                printf("[ST16] NOTE: the GO 0x07 below is sent from the current state\n");
            }

            stage_pass = prvGoOnce("GO application",
                                   (uint8_t)ST16_TEST_GO_CODE_APPLICATION,
                                   true);

            /* Booting the application from NAND takes several seconds. */
            if (stage_pass) {
                stage_pass &= prvWaitFpRunning();
            }

            /*
             * The functional processor application has to answer PING itself,
             * and the banner has to be the application one: the bootloader
             * answers PING too (ICD Table 16).
             */
            if (stage_pass) {
                stage_pass &= prvSendAndWait("PING functional (app)",
                                             s_st.st_functional_addr,
                                             ST_CMD_PING,
                                             NULL,
                                             0,
                                             timeout,
                                             true,
                                             true);

                if (stage_pass) {
                    stage_pass &= prvFpBannerIsApp();
                }
            }

            prvPrintSeqState("after APPLICATION");

            printf("[ST16] Stage APPLICATION: %s\n", stage_pass ? "PASS" : "FAIL");
            app_result = stage_pass ? ST16_STAGE_PASS : ST16_STAGE_FAIL;
            pass &= stage_pass;
        }

        /*
         * Stage IMAGE (ICD 6.5.16.4): only the Application state accepts IMAGE
         * and only the functional processor application answers it, so it sits
         * right after the APPLICATION stage and before the COMBINATION command
         * starts the next cycle. When the Application state was not reached the
         * stage is skipped instead of timing out for 5 s: that timeout on 28 Dec
         * was a consequence of the failed GO 0x03, not an IMAGE fault.
         */
        if (ST16_TEST_STAGE_IMAGE != 0) {
            printf("\n[ST16] --- Stage IMAGE ---\n");

            if ((ST16_TEST_STAGE_APPLICATION != 0) && (app_result != ST16_STAGE_PASS)) {
                image_result = ST16_STAGE_SKIPPED;
                printf("[ST16] Stage IMAGE: SKIPPED (needs the Application state, ICD 6.5.16)\n");
            } else {
                stage_pass = prvImageBlank();

                image_result = stage_pass ? ST16_STAGE_PASS : ST16_STAGE_FAIL;
                printf("[ST16] Stage IMAGE: %s\n", stage_pass ? "PASS" : "FAIL");
                pass &= stage_pass;
            }

            prvPrintSeqState("after IMAGE");
        }

        /*
         * Stage PROCESSING (ICD 7.1.2): COMBINATION go 0x0B bitmap 0x00001E
         * takes the tracker into Processing and returns the result of the cycle
         * in the reply; the same result is also read back with RESULT_LEN +
         * READ RESULT so the readout path of ICD 7.1.1 is checked too.
         *
         * COMBINATION 0x0B powers the functional processor on as well, so it
         * gets the same power-off preparation as the GO commands. Bit 2 of the
         * go code is clear, so the tracker ends in SEQUENCE_STATE 0x0C.
         */
        if (ST16_TEST_STAGE_PROCESSING != 0) {
            printf("\n[ST16] --- Stage PROCESSING ---\n");

            (void)prvPowerOffFp("COMBINATION 0x0B (Processing)");

            stage_pass = prvComboProcessing();

            if (stage_pass) {
                prvPrintSeqState("after PROCESSING (expect 0x0C)");
                stage_pass &= prvReadResultSummary();
            }

            processing_result = stage_pass ? ST16_STAGE_PASS : ST16_STAGE_FAIL;
            printf("[ST16] Stage PROCESSING: %s\n", stage_pass ? "PASS" : "FAIL");
            pass &= stage_pass;
        }

        /*
         * Stage SELF-TEST (ICD 7.2), off by default - see
         * ST16_TEST_STAGE_SELFTEST above.
         */
        if (ST16_TEST_STAGE_SELFTEST != 0) {
            stage_pass = prvSelfTest();

            selftest_result = stage_pass ? ST16_STAGE_PASS : ST16_STAGE_FAIL;
            printf("[ST16] Stage SELFTEST: %s\n", stage_pass ? "PASS" : "FAIL");
            pass &= stage_pass;
        }
    }

    printf("\n");
    prvPrintSeqState("test end");

    if (run_optional_commands) {
        printf("[ST16] Stages: APPLICATION %s, IMAGE %s, PROCESSING %s, SELFTEST %s\n",
               prvStageResultName(app_result),
               prvStageResultName(image_result),
               prvStageResultName(processing_result),
               prvStageResultName(selftest_result));
    }

    printf("[ST16] Overall test result: %s\n", pass ? "PASS" : "FAIL");
    printf("========================================\n\n");

    /*
     * Words of stack never touched by this (ST16Test) task — sanity
     * check on the ST16_TEST_TASK_STACK_WORDS sizing (see st16_test.h).
     */
    printf("[ST16] ST16Test stack headroom: %u words\n",
           (unsigned)uxTaskGetStackHighWaterMark(NULL));

    return pass;
}

void vTaskST16Test(void *pvParameters)
{
    bool run_optional_commands = (pvParameters != NULL);

    if (!st16_test_init()) {
        printToTerminal("[ST16] Test initialization failed\n");
        vTaskDelete(NULL);
        return;
    }

    /*
     * Let the rest of the firmware reach its idle loop before the first line is
     * printed. There is no RX task to wait for any more: the USART1 receive
     * interrupt queues every byte for rs485_read() and st_wait_reply() decodes
     * them in this task.
     */
    vTaskDelay(pdMS_TO_TICKS(100));

    bool pass = st16_test_run(run_optional_commands);

    if (pass) {
        printToTerminal("[ST16] Test task complete: PASS\n");
    } else {
        printToTerminal("[ST16] Test task complete: FAIL\n");
    }

    vTaskDelete(NULL);
}
