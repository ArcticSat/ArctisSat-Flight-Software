/*
 * telemetry.h
 *	Note telemetry and command is used interchangably here.
 *  Created on: Mar. 17, 2021
 *      Author: Joseph Howarth
 */

#ifndef INC_TELEMETRY_H_
#define INC_TELEMETRY_H_

//#include <stdint.h>
#include "drivers/device/rtc/rtc_common.h"
#include <csp/csp.h>
#include "tasks/telemetry.h"
#include "queue.h"
#include "drivers/filesystem_driver.h"


//Define the csp address of all devices in the network.
#define POWER_CSP_ADDRESS	2
#define COMMS_CSP_ADDRESS	3
#define CDH_CSP_ADDRESS		4
#define PAYLOAD_CSP_ADDRESS	1
#define GROUND_CSP_ADDRESS	9


//Define the ports we're using
#define CSP_CMD_PORT	7
#define CSP_COMMS_PASSTHROUGH 11
#define CSP_TELEM_PORT	8
#define CSP_UPDATE_PORT	9

// Maximum CSP packet size
#define DLC_MAX 256 // TBC

/***********************************************************/
//File handles for telemetry files
lfs_file_t powerFile;
lfs_file_t adcsFile;
lfs_file_t cdhFile;
lfs_file_t payloadFile;
lfs_file_t genericFile;


/*
FreeRTOS Queues
*/
QueueHandle_t commsTxQueue;
QueueHandle_t commsRxQueue;
QueueHandle_t telemetryQueue;

typedef enum {
    PING_LOST = 0x00,
    PING_FOUND = 0x01
} pingStatus_t;

typedef struct {
	Calendar_t timestamp;
	uint8_t telem_id;
	uint8_t length;
	uint8_t *data;
} telemetryPacket_t;

typedef struct {
    uint32_t header;
    uint8_t length;
    uint8_t reporting_device;
    uint8_t telem_id;
    Calendar_t timestamp;
    uint8_t data[];
} mytelemetryPacket_t;

typedef struct {
	uint16_t type;
    uint8_t len;
    uint8_t continued;
    uint16_t index;
    uint8_t headerStr[10];
    uint8_t data[64];
} radioPacket_t;

typedef struct {
    int len;
    char data[64];
} telemPacket_t;

extern volatile uint8_t flashSystemReady;
int telemReadFlag;

typedef struct {
  uint16_t VOLTAGE_IN;
  uint16_t VOLTAGE_OUT;
  uint16_t CURRENT_OUT;
  uint16_t SW_OVERVOLTAGE_TRIGGER_VALUE;
  uint16_t SW_UNDERVOLTAGE_TRIGGER_VALUE;
  uint16_t SW_UNDERVOLTAGE_RELEASE_VALUE;
  uint16_t SW_OVERCURRENT_TRIGGER_VALUE;
  uint16_t HW_OVERCURRENT_TRIGGER_VALUE;
  uint8_t SWITCH_STATE;
  uint8_t SOFTWARE_PROTECTION_STATE;
  uint8_t SOFTWARE_FAULT_STATE;
  uint8_t HARDWARE_FAULT_STATE;
  uint32_t CCLSM_RESPONSE_TIME; // this value holds the time it takes for the CCLSM to respond in milliseconds (from the latest communication). it is updated in the 1ms timer interrupt.
  uint8_t CCLSM_WAITING_RESPONSE; // this value is set to 0 when a response is received. it is set to 1 when a command is sent to a CCLSM. it is set to 2 when a CCLSM response times out
} CCLSM_DATA_ENTRY;

/***********************************************************/
//Telemetry IDs
typedef enum
{
	/*** POWER TELEMETRY ***/
    POWER_READ_TEMP_ID = 0,
    POWER_READ_SOLAR_CURRENT_ID,
    POWER_READ_LOAD_CURRENT_ID,
    POWER_READ_MSB_VOLTAGE_ID,
    POWER_GET_BATTERY_SOC_ID,
    POWER_GET_SA_CHARGE_STATE_ID,
    POWER_GET_BOOT_COUNT_ID,
    POWER_RESET_LOAD_SWITCH_ID,
    POWER_FRAM_GET_OPMODE_ID,
    POWER_FRAM_GET_SOC_ID,
    POWER_FRAM_GET_BOOT_COUNT_ID,
    POWER_READ_ADC_A_ID,
    POWER_READ_ADC_B_ID,
    // Additional telemetry
    POWER_FRAM_RESULT_ID,
    POWER_CDH_SHUTDOWN_ID,
    POWER_GET_SA_CURRENT_THRESHOLD_ID,
    POWER_GET_ALL_LOAD_CURRENTS_ID,
    POWER_GET_ALL_SOLAR_ARRAY_CURRENTS_ID,
    POWER_TELEMETRY_END,
	/*** PAYLOAD TELEMETRY ***/
	//TBD
	/*** ADCS TELEMETRY ***/
	ADCS_MESAUREMENT_GYRO_ID,
	ADCS_MESAUREMENT_MAGNETOMETER_ID,
	ADCS_GYROSCOPE_DATA_ID,
	ADCS_MAGNETOMETER_DATA_ID,
	ADCS_SS_META_ID,
	ADCS_SS_RAW_ID,
	ADCS_SS_ANGLE_ID,
	ADCS_SS_UNIT_VECTOR_ID,
	ADCS_GET_ECLIPSE_TIME_ID,
	ADCS_TELEMETRY_END,
	/*** CDH TELEMETRY ***/
	CDH_TIME_ID,
	CDH_BOARD_TEMP_ID,
	CDH_TTT_LIST_ID,
	CDH_MSG_ID,
	CDH_FW_STATE_ID,
	CDH_FW_ACK_ID,
	CDH_FW_RQST_ID,
	// Memory manager telemetry
	CDH_SPACECRAFT_STATUS_ID,
	// Control telemetry
	CDH_DETUMBLING_TM_ID,
	CDH_SUN_POINTING_ID,
	CDH_HW_STATUS_ID,
	// CDH telemetry end
	CDH_TELEMETRY_END,
	/*** EVENT TELEMETRY ***/
	EVENT_ID,
	/*** GROUND TELEMETRY ***/
	GND_FRAME_ID,
	GND_TELEMETRY_END,
} TelemetryId_t;
// Command IDs
typedef enum
{
	/*** POWER COMMANDS ***/
	// POWER READ COMMANDS
	POWER_READ_TEMP_CMD = 0,        /* Byte 0: cmd, Byte 1: thermistor ID (0-6). CAN. */
	POWER_READ_SOLAR_CURRENT_CMD,   /* Byte 0: cmd, Byte 1: panel ID (0-6). CAN. */
	POWER_READ_LOAD_CURRENT_CMD,    /* Byte 0: cmd, Byte 1: load ID. CAN. */
	POWER_READ_MSB_VOLTAGE_CMD,     /* Single byte. CAN. */
	// POWER GET COMMANDS
	POWER_GET_MASTER_CURRENT_CMD,   /* Total system master current draw (mA). Single byte. CAN. */
	POWER_GET_BATTERY_SOC_CMD,      /* Fused Battery SoC data. Single byte. CAN. */
	POWER_GET_BATTERY_STATE_CMD,    /* Full BatterySoCState_t telemetry struct. CAN. */
	POWER_GET_SA_CHARGE_STATE_CMD,  /* Solar array charge controller state. Single byte. CAN. */
	POWER_GET_BOOT_COUNT_CMD,       /* EPS boot count. Single byte. CAN. */
	POWER_GET_POW_MODE_STATE_CMD,   /* Current POWER_MODE_STATE_t struct. CAN. */
	POWER_GET_SOLAR_PANEL_DATA_CMD, /* SOLAR_PANEL_DATA_ENTRY for panel. Byte 0: cmd, Byte 1: panel ID. */
	POWER_GET_CCLSM_DATA_CMD,       /* Active runtime telemetry for a CCLSM load. Byte 0: cmd, Byte 1: load ID. */
	// POWER SET COMMANDS
	POWER_SET_LOAD_OFF_CMD,         /* Byte 0: cmd, Byte 1: load ID. CAN. */
	POWER_SET_LOAD_ON_CMD,          /* Byte 0: cmd, Byte 1: load ID. CAN. */
	POWER_SET_SOLAR_OFF_CMD,        /* Byte 0: cmd, Byte 1: panel ID. CAN. */
	POWER_SET_SOLAR_ON_CMD,         /* Byte 0: cmd, Byte 1: panel ID. CAN. */
	POWER_SET_POW_MODE_CMD,         /* Byte 0: cmd, Byte 1: target mode. */
	POWER_REQ_POW_MODE_CHANGE_CMD,  /* EPS requests mode transition approval. Byte 0: cmd, Byte 1: current mode, Byte 2: requested mode. */
	POWER_CDH_DEMAND_POW_MODE_CMD,  /* CDH-forced mode override. Byte 0: cmd, Byte 1: target mode. */
	// POWER RESET COMMAND
	POWER_RESET_LOAD_SWITCH_CMD,
	// POWER FRAM commands
	POWER_FRAM_GET_OPMODE_CMD,
	POWER_FRAM_GET_SOC_CMD,
	POWER_FRAM_GET_BOOT_COUNT_CMD,
	POWER_FRAM_LOG_OPMODE_CMD,
	POWER_FRAM_LOG_SOC_CMD,
	POWER_FRAM_LOG_BOOT_COUNT_CMD,
    POWER_GET_ALL_LOAD_CURRENTS_CMD,
    POWER_GET_ALL_SOLAR_ARRAY_CURRENTS_CMD,
	// POWER ADC commands
	POWER_READ_ADC_A_CMD,
	POWER_READ_ADC_B_CMD,
	// POWER AIT COMMANDS
	POWER_AIT_SET_BATTERY_SOC_CMD,
    // Additional commands
    POWER_SET_CAN_TX_HEADER_CMD,
    POWER_SET_SECONDARY_TXID_CMD,
    POWER_SET_CAN_SECONDARY_HEADER_PARAM_CMD,
    POWER_SET_SECONDARY_RXID_CMD,
    POWER_GET_SA_CURRENT_THRESHOLD_CMD,
    POWER_SET_SA_CURRENT_THRESHOLD_CMD,
	// POWER COMMANDS END
	POWER_COMMANDS_END,
	/*** PAYLOAD COMMANDS ***/
	//TBD
	/*** ADCS COMMANDS ***/
	ADCS_INIT_CMD,
	ADCS_TX_RX_CMD,
	ADCS_PING_CMD,
	ADCS_SPI_SYNC_CMD,
	ADCS_SET_TR_STATE_CMD,
	ADCS_SET_TR_POLARITY_CMD,
	ADCS_SET_TR_PWM_CMD,
	ADCS_SET_GYRO_I2C_ADDRESS_CMD,
	ADCS_GET_MEASUREMENT_GYRO_GENERIC_CMD,
	ADCS_GET_MEASUREMENT_GYRO_CMD,
	ADCS_GET_MEASUREMENT_MAGNETOMETER_CMD,
	ADCS_SUN_SENSOR_SELECT_CMD,
	ADCS_GET_MEASUREMENT_SUN_CMD,
	ADCS_GET_SUN_POINTING_TM_CMD,
	ADCS_GET_ECLIPSE_TIME_CMD,
	ADCS_SET_ECLIPSE_TIME_CMD,
	ADCS_DEPLOY_LEFT_CMD,
	ADCS_STOW_LEFT_CMD,
	ADCS_DEPLOY_RIGHT_CMD,
	ADCS_STOW_RIGHT_CMD,
	ADCS_DEPLOY_BOTH_CMD,
	ADCS_STOW_BOTH_CMD,
	ADCS_COMMANDS_END,
	/*** CDH COMMANDS ***/
	CDH_SCHEDULE_TTT_CMD,
	CDH_SET_TIME_CMD,
	CDH_GET_TIME_CMD,
	CDH_DOWNLOAD_IMAGE_CMD,
	CDH_DOWNLOAD_LOG_FILE_CMD,
	CDH_LIST_FILES_CMD,
	// FW Manager Commands:
	CDH_LIST_FW_CMD,
	CDH_FW_IDLE_CMD,
	CDH_FW_RX_FW_CMD,
	CDH_FW_PRE_VER_CMD,
	CDH_FW_ARM_CMD,
	CDH_FW_EXECUTE_CMD,
	CDH_FW_EXECUTE_CONFIRM_CMD,
	CDH_FW_POST_VER_CMD,
	CDH_FW_PUT_DATA_CMD,
	CDH_FW_GET_STATE_CMD,
	CDH_CHECKSUM_FILE_CMD,
	CDH_MV_FILE_CMD,
	CDH_RM_FILE_CMD,
	CDH_CP_FILE_CMD,
	CDH_CHECKSUM_PGRM_FLASH_CMD,
	CDH_CP_TO_PGRM_FLASH_CMD,
	CDH_GET_SW_VER_CMD,
	CDH_GET_DES_VER_CMD,
	CDH_GET_SPI_DIR_CMD,
	CDH_GET_FS_FREE_SPACE_CMD,
	CDH_FW_UPDATE_SPI_DIR_CMD,
	CDH_FW_CREATE_SPI_DIR_CMD,
	CDH_WRITE_PROG_FLASH_CMD,
	CDH_ERASE_PROG_FLASH_CMD,
	CDH_RESET_FW_MNGR_CMD,
	CDH_FW_SET_CHECKSUM_CMD,
	CDH_FW_SET_DESVER_CMD,
	CDH_FORMAT_FS_CMD,
	CDH_RESET_SYSTEM_CMD,
	CDH_FW_RX_PROGRESS_CMD,
	CDH_FW_PUT_DATA_2_CMD,
	CDH_CHECKSUM_FILE_PART_CMD,
	CDH_FILE_WRITE_CMD,
	CDH_FILE_INSERT_CMD,
	CDH_FILE_DELETE_CMD,
	// Memory manager commands
	CDH_GET_SPACECRAFT_STATUS_CMD,
	CDH_SET_DEPLOYMENT_STARTUP_STATE_CMD,
	CDH_SET_DETUMBLING_STARTUP_STATE_CMD,
	CDH_CLEAR_REBOOT_REASON_CMD,
	CDH_GET_HW_STATUS_CMD,
	CDH_FORCE_FW_STATE_CMD,
	CDH_SET_FW_ARM_TIMEOUT_CMD,
	CDH_WATCHDOG_DISABLE_CMD,
	CDH_RQST_PWR_RESET_LOAD_CMD,

	CDH_COMMANDS_END,
	/*** GROUND COMMANDS ***/
	GND_TM_VERBOSITY_CMD,
	GND_TELEMETRY_REQUEST_CMD,
	/*** ALL COMMANDS END ***/
	IMMED_COMMANDS_END,
} CommandId_t;
// Task IDs

typedef enum {
	MSG_TYPE_TELEMETRY = 0,
	MSG_TYPE_COMMAND = 1,
	MSG_TYPE_DEBUG_STRING = 2,
	MSG_TYPE_POWER_MSB_DATA = 3,
	MSG_TYPE_POWER_CCLSM_DATA = 4,
} SpaceToGroundMessageType_t;
typedef enum {
	// CDH tasks,
	TASK_CDH_END,
	// Power tasks,
	TASK_POWER_READ_TEMP,
	TASK_POWER_READ_SOLAR_CURRENT,
	TASK_POWER_READ_LOAD_CURRENT,
	TASK_POWER_READ_MSB_VOLTAGE,
	TASK_POWER_GET_BATTERY_SOC,
	TASK_POWER_GET_ECLIPSE,
	TASK_POWER_GET_BOOT_COUNT,
	TASK_POWER_SET_LOAD_OFF,
	TASK_POWER_SET_LOAD_ON,
	TASK_POWER_SET_SOLAR_OFF,
	TASK_POWER_SET_SOLAR_ON,
	TASK_POWER_SET_MODE,
	TASK_AIT_POWER_SET_BATTERY_SOC,
	TASK_AIT_POWER_SET_ECLIPSE,
	TASK_POWER_END,
	// Payload tasks
	TASK_TAKE_IMAGE,
	// ADCS tasks,
	TASK_ADCS_INIT,
	TASK_ADCS_ADCS_TX_RX,
	TASK_ADCS_PING,
	TASK_ADCS_SPI_SYNC,
	TASK_ADCS_SET_TR_STATE,
	TASK_ADCS_SET_TR_POLARITY,
	TASK_ADCS_SET_TR_PWM,
	TASK_ADCS_GET_MEASUREMENT_GYRO,
	TASK_ADCS_GET_MEASUREMENT_MAGNETOMETER,
	TASK_ADCS_GET_MEASUREMENT_SUN,
	TASK_ADCS_END,
} TaskId_t;


/**********************************************************/
/*
This function unpacks raw telemetry data into a telemetryPacket_t struct.
Parameters:
	data - pointer to raw telemetry data
	output - pointer to telemetryPacket_t struct to store unpacked data
*/
void unpackTelemetry(uint8_t * data, telemetryPacket_t* output);//Unpacks the telemetry into the telemetry packet struct.

/*
This function sets the CSP initialization state to be used in monitoring functions.
Parameters:
	state - 1 if CSP is initialized, 0 otherwise
*/
void set_csp_init(int state);


/*
This function returns whether the CSP is up.
*/
int is_csp_up();

/*
This function manages telemetry operations including requesting, committing, and downlinking telemetry.
Stack size: STACK_TELEMETRY (600 words). Priority: PRIO_NORMAL.
*/
void telemetryManager(void *pvParameters);

/* Opens all telemetry log files on the LittleFS filesystem. Called once at boot. */
void openFiles(void);

/* Requests fresh telemetry from each subsystem over CSP. */
void requestTelem(void);
void requestTelemPower(void);
void requestTelemADCS(void);
void requestTelemPayload(void);

/* Drains telemetryQueue and appends records to the appropriate log file. */
void commitTelemToFile(void);

/* Reads all telemetry log files and downlinks them over UART, then clears them. */
void downlinkTelem(void);

/*
These functions log telemetry data for specific subsystems.
Parameters:
	data - pointer to telemetry data
	len - length of the telemetry data
*/
void logCDHTelem(char *data, int len);
void logPowerTelem(char*, int);
void logADCSTelem(char*, int);
void logPayloadTelem(char*, int);

/*
This function stores a string in the generic telemetry log.
Parameters:
	data - pointer to null-terminated string to log
*/
void logMessage(char*);


/*
This function synchronizes files. Should be called periodically to ensure data integrity.
*/
void syncFiles();

int preRtosPrintRaw;


int printf(const char *fmt, ...);
void logTelem(char*, int);
void printMsg(char * msg);
void sendTelemetry(telemetryPacket_t * packet);//Sends telemetry to CDH.
void sendTelemetry_direct(telemetryPacket_t * packet,csp_conn_t * conn); //For directly responding to a message.
void sendCommand(telemetryPacket_t * packet,uint8_t addr);//Sends a cmd packet to the cmd port of the subsytem at address addr.
void sendTelemetryAddr(telemetryPacket_t * packet,uint8_t addr); //Sends telemetry directly to a subsystem.

/*
 * NOTE: printToTerminal() and sendRawData() are declared in
 * include/tasks/comms_handler.h (they are implemented in comms_handler.c).
 * Include that header directly when you need them.
 *
 * telemetry.h intentionally does NOT re-declare them here to avoid
 * duplicate-declaration warnings when both headers are included together.
 */


/**********************************************************/

#endif /* INC_TELEMETRY_H_ */
