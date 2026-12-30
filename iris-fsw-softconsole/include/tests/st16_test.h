//-------------------------------------------------------------------------------------------------------------------------------------------------------------
// File: st16_test.h
// Description:
//  Basic RS485 / NSP / ST-16 communication test.
//-------------------------------------------------------------------------------------------------------------------------------------------------------------

#ifndef DRIVERS_ST16_TEST_H
#define DRIVERS_ST16_TEST_H

#include <stdbool.h>

/*
 * Everything the test has printed, for reading with a debugger when the
 * debug console is not available. NULL until the test has started.
 */
extern char *st16_test_log;

/*
 * Run the basic ST-16 communication test on STAR_TRACKER_UART.
 *
 * run_optional_commands:
 *  false: run safe basic commands only.
 *  true:  also run GO / COMBINATION, which take an image and process it.
 *
 * Returns true if the star tracker accepted every command.
 */
bool st16_test_run(bool run_optional_commands);

/*
 * Optional FreeRTOS task wrapper.
 *
 * Pass NULL as pvParameters for safe tests only.
 * Pass non-NULL to also run optional GO / COMBINATION commands.
 */
void vTaskST16Test(void *pvParameters);

#endif /* DRIVERS_ST16_TEST_H */
