//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File: st16_test.h
// Description:
//  Basic RS485 / NSP / ST-16 communication test.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#ifndef ST16_TEST_H
#define ST16_TEST_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>


/*
 * Bind the star tracker driver to STAR_TRACKER_UART and allocate the RS-485
 * receive queue. Must be called once, from task context, before
 * st16_test_run(); vTaskST16Test() calls it and the call is idempotent.
 * Returns false if the receive queue could not be allocated.
 */
bool st16_test_init(void);

/*
 * Run the basic ST-16 communication test on STAR_TRACKER_UART.
 *
 * run_optional_commands:
 *  false: run safe basic commands only (PING / INIT / GO 0x05 / PEEK / READ
 *         TIME / READ EDAC / READ RESULT), leaving the tracker in Maintenance.
 *  true:  additionally run the stages selected by the ST16_TEST_STAGE_* switches
 *         in st16_test.c (Application, IMAGE blank buffer, Processing,
 *         self-test).
 *
 * Returns true if the star tracker accepted every command.
 */
bool st16_test_run(bool run_optional_commands);

/*
 * Value passed as pvParameters to vTaskST16Test() from main.c to enable the
 * optional stages above.
 *
 * NOT WIRED YET: main.c currently passes NULL, so only the safe stages run.
 * Change the xTaskCreate() pvParameters to (void *)ST16_TEST_RUN_OPTIONAL once
 * the basic path is confirmed on the bench.
 */
#define ST16_TEST_RUN_OPTIONAL              1

/*
 * Stack size (in StackType_t words) for the ST-16 test task. main.c currently
 * creates vTaskST16Test with configMINIMAL_STACK_SIZE * 6 = 480 words (1920
 * bytes); this is the documented minimum.
 *
 * The last reply is held in a file-scope nsp_message_t (s_reply_msg in
 * st16_test.c), not on the task stack, so the stack only has to hold printf()'s
 * 256-byte formatting buffer, the 129-byte ASCII dump buffer and the SLIP
 * decoder's frame. The 28 Dec run measured 43 words of high-water mark on the
 * safe path; check the headroom printed at the end of st16_test_run() again
 * whenever a stage is added.
 *
 * There is no separate RX task: the USART receive interrupt queues bytes for
 * rs485_read() and st_wait_reply() decodes them in the test task itself.
 */
#define ST16_TEST_TASK_STACK_WORDS          256

/*
 * Optional FreeRTOS task wrapper.
 *
 * Pass NULL as pvParameters for safe tests only.
 * Pass ST16_TEST_RUN_OPTIONAL (see main.c) to also run the optional stages.
 */
void vTaskST16Test(void *pvParameters);

#endif /* ST16_TEST_H */
