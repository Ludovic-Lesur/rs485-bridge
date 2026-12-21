/*
 * cli.c
 *
 *  Created on: 25 oct. 2022
 *      Author: Ludo
 */

#include "cli.h"

// Peripherals.
#include "iwdg.h"
#include "lptim.h"
#include "nvic_priority.h"
#include "nvm.h"
#include "nvm_address.h"
#include "pwr.h"
#include "rcc.h"
// Components.
#include "dip_switch.h"
// Utils.
#include "at_slave.h"
#include "error.h"
#include "maths.h"
#include "parser.h"
#include "strings.h"
#include "swreg.h"
#include "terminal_hw.h"
#include "terminal_instance.h"
#include "types.h"
// Middleware.
#include "una.h"
#include "una_at.h"
#include "una_r4s8cr.h"
#include "node.h"
// Applicative.
#include "error_base.h"
#include "rs485_bridge_flags.h"

/*** AT local macros ***/

#define CLI_CHAR_SEPARATOR  STRING_CHAR_COMMA

/*** CLI local structures ***/

/*******************************************************************/
typedef struct {
    volatile uint8_t at_slave_process_flag;
    PARSER_context_t* at_parser_ptr;
} CLI_context_t;

/*** CLI local functions declaration ***/

/*******************************************************************/
static AT_SLAVE_status_t _CLI_z_callback(void);
static AT_SLAVE_status_t _CLI_rcc_callback(void);
static AT_SLAVE_status_t _CLI_adc_callback(void);
#if (((defined DIM) && (defined HW1_0)) || (defined RS485_BRIDGE))
static AT_SLAVE_status_t _CLI_vrs_callback(void);
#endif
static AT_SLAVE_status_t _CLI_node_scan_callback(void);
static AT_SLAVE_status_t _CLI_node_get_protocol_callback(void);
static AT_SLAVE_status_t _CLI_node_set_protocol_callback(void);
static AT_SLAVE_status_t _CLI_node_write_callback(void);
static AT_SLAVE_status_t _CLI_node_read_callback(void);
static AT_SLAVE_status_t _CLI_node_command_callback(void);

/*** CLI local global variables ***/

static const AT_SLAVE_command_t CLI_COMMANDS_LIST[] = {
    {
        .syntax = "Z",
        .parameters = NULL,
        .description = "Reset MCU",
        .callback = &_CLI_z_callback
    },
    {
        .syntax = "$RCC?",
        .parameters = NULL,
        .description = "Get clocks frequency",
        .callback = &_CLI_rcc_callback
    },
    {
        .syntax = "$ADC?",
        .parameters = NULL,
        .description = "Read analog measurements",
        .callback = &_CLI_adc_callback
    },
#if (((defined DIM) && (defined HW1_0)) || (defined RS485_BRIDGE))
    {
        .syntax = "$VRS=",
        .parameters = "state[dec]",
        .description = "RS485 bus power control",
        .callback = &_CLI_vrs_callback
    },
#endif
    {
        .syntax = "$SCAN",
        .parameters = NULL,
        .description = "Scan all slaves connected to the RS485 bus",
        .callback = &_CLI_node_scan_callback
    },
    {
        .syntax = "$PR?",
        .parameters = NULL,
        .description = "Get current node protocol",
        .callback = &_CLI_node_get_protocol_callback
    },
    {
        .syntax = "$PR=",
        .parameters = "protocol[dec],baud_rate[dec]",
        .description = "Set node protocol (0=None, 1=UNA_AT, 2=UNA_R4S8CR) and bus baud rate",
        .callback = &_CLI_node_set_protocol_callback
    },
    {
        .syntax = "$W=",
        .parameters = "node_addr[hex],reg_addr[hex],reg_value[hex](,reg_mask[hex])",
        .description = "Read node register",
        .callback = &_CLI_node_write_callback
    },
    {
        .syntax = "$R=",
        .parameters = "node_addr[hex],reg_addr[hex]",
        .description = "Read node register",
        .callback = &_CLI_node_read_callback
    },
    {
        .syntax = "$NODE=",
        .parameters = "node_address[hex],command[str]",
        .description = "Send node command",
        .callback = &_CLI_node_command_callback
    }
};

static const char_t* const CLI_NODE_PROTOCOL_NAME[NODE_PROTOCOL_LAST] = {
    "NONE",
#ifdef RS485_BRIDGE_ENABLE_UNA_AT
    "UNA_AT",
#endif
#ifdef RS485_BRIDGE_ENABLE_UNA_R4S8CR
    "UNA_RS48CR",
#endif
};

static CLI_context_t cli_ctx = {
    .at_slave_process_flag = 0,
    .at_parser_ptr = NULL
};

/*** CLI local functions ***/

/*******************************************************************/
#define _CLI_check_driver_status(driver_status, driver_success, driver_error_base) { \
    /* Check value */ \
    if (driver_status != driver_success) { \
        /* Stack error */ \
        ERROR_stack_add((ERROR_code_t) (driver_error_base + driver_status)); \
        /* Exit with execution error */ \
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION; \
        goto errors; \
    } \
}

/*******************************************************************/
static void _CLI_at_slave_process_callback(void) {
    // Set local flag.
    cli_ctx.at_slave_process_flag = 1;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_z_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    // Execute command.
    PWR_software_reset();
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_rcc_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    RCC_status_t rcc_status = RCC_SUCCESS;
    char_t* rcc_clock_name[RCC_CLOCK_LAST - 1] = { "SYS", "HSI", "MSI", "HSE", "PLL", "LSI", "LSE" };
    uint8_t rcc_clock_index = 0;
    uint8_t clock_status = 0;
    uint32_t clock_frequency = 0;
    uint8_t idx = 0;
    // Calibrate clocks.
    rcc_status = RCC_calibrate_internal_clocks(NVIC_PRIORITY_CLOCK_CALIBRATION);
    _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
    // Clocks loop.
    for (idx = 0; idx < (RCC_CLOCK_LAST - 1); idx++) {
        // Convert to RCC clock index.
        rcc_clock_index = (RCC_CLOCK_NONE + 1 + idx);
        // Read status.
        rcc_status = RCC_get_status(rcc_clock_index, &clock_status);
        _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
        // Read frequency.
        rcc_status = RCC_get_frequency_hz(rcc_clock_index, &clock_frequency);
        _CLI_check_driver_status(rcc_status, RCC_SUCCESS, ERROR_BASE_RCC);
        // Print data.
        AT_SLAVE_REPLY_ADD_STRING(rcc_clock_name[idx]);
        AT_SLAVE_REPLY_ADD_STRING((clock_status == 0) ? ":OFF:" : ":ON:");
        AT_SLAVE_REPLY_ADD_INTEGER((int32_t) clock_frequency, STRING_FORMAT_DECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING("Hz");
        AT_SLAVE_REPLY_SEND();
    }
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_adc_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    ANALOG_status_t analog_status = ANALOG_SUCCESS;
    int32_t generic_s32 = 0;
    // Turn analog front-end on.
    POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG, LPTIM_DELAY_MODE_ACTIVE);
    // MCU voltage.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_MCU_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_STRING("mcu_voltage=");
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
    // MCU temperature.
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_MCU_TEMPERATURE_DEGREES, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_STRING("mcu_temperature=");
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("dC");
    AT_SLAVE_REPLY_SEND();
    // Source voltage.
    AT_SLAVE_REPLY_ADD_STRING("rs485_bus_voltage=");
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_RS485_BUS_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
    // Supercap voltage.
    AT_SLAVE_REPLY_ADD_STRING("usb_voltage=");
    analog_status = ANALOG_convert_channel(ANALOG_CHANNEL_USB_VOLTAGE_MV, &generic_s32);
    _CLI_check_driver_status(analog_status, ANALOG_SUCCESS, ERROR_BASE_ANALOG);
    AT_SLAVE_REPLY_ADD_INTEGER(generic_s32, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("mV");
    AT_SLAVE_REPLY_SEND();
errors:
    POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_ANALOG);
    return status;
}

#if (((defined DIM) && (defined HW1_0)) || (defined RS485_BRIDGE))
/*******************************************************************/
static AT_SLAVE_status_t _CLI_vrs_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    int32_t state = 0;
    // Parse state.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_BOOLEAN, STRING_CHAR_NULL, &state);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Set state.
    if (state == 0) {
        POWER_disable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_RS485);
    }
    else {
        POWER_enable(POWER_REQUESTER_ID_CLI, POWER_DOMAIN_RS485, LPTIM_DELAY_MODE_SLEEP);
    }
errors:
    return status;
}
#endif

/*******************************************************************/
static AT_SLAVE_status_t _CLI_node_scan_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    uint8_t idx = 0;
    // Check if TX is allowed.
    if (DIP_SWITCH_get_tx_mode() == DIP_SWITCH_TX_MODE_DISABLED) {
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION;
        goto errors;
    }
    // Init screen.
    AT_SLAVE_REPLY_ADD_STRING("Nodes scan running...");
    AT_SLAVE_REPLY_SEND();
    // Perform bus scan.
    node_status = NODE_scan();
    _CLI_check_driver_status(node_status, NODE_SUCCESS, ERROR_BASE_NODE);
    // Print list.
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) NODES_LIST.count, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(" node(s) found");
    AT_SLAVE_REPLY_SEND();
    for (idx = 0; idx < NODES_LIST.count; idx++) {
        // Print address.
        AT_SLAVE_REPLY_ADD_INTEGER(NODES_LIST.list[idx].address, STRING_FORMAT_HEXADECIMAL, 0);
        AT_SLAVE_REPLY_ADD_STRING(":");
        // Print board type.
        if (NODES_LIST.list[idx].board_id == UNA_BOARD_ID_ERROR) {
            AT_SLAVE_REPLY_ADD_STRING("ERROR");
        }
        else {
            if (NODES_LIST.list[idx].board_id >= UNA_BOARD_ID_LAST) {
                AT_SLAVE_REPLY_ADD_INTEGER((int32_t) (NODES_LIST.list[idx].board_id), STRING_FORMAT_HEXADECIMAL, 0);
            }
            else {
                AT_SLAVE_REPLY_ADD_STRING((char_t*) UNA_BOARD_NAME[NODES_LIST.list[idx].board_id]);
            }
        }
        AT_SLAVE_REPLY_SEND();
    }
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_node_get_protocol_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    NODE_protocol_t protocol = NODE_PROTOCOL_NONE;
    uint32_t baud_rate = 0;
    // Read protocol.
    node_status = NODE_get_protocol(&protocol, &baud_rate);
    _CLI_check_driver_status(node_status, NODE_SUCCESS, ERROR_BASE_NODE);
    // Print value.
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) protocol, STRING_FORMAT_DECIMAL, 0);
    // Print name.
    AT_SLAVE_REPLY_ADD_STRING(":");
    AT_SLAVE_REPLY_ADD_STRING((char_t*) CLI_NODE_PROTOCOL_NAME[protocol]);
    // Print baud rate.
    AT_SLAVE_REPLY_ADD_STRING(":");
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) baud_rate, STRING_FORMAT_DECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING("bauds");
    // Send reply.
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_node_set_protocol_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    int32_t protocol = NODE_PROTOCOL_NONE;
    int32_t baud_rate = 0;
    // Parse protocol.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, CLI_CHAR_SEPARATOR, &protocol);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Parse baud rate
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_DECIMAL, STRING_CHAR_NULL, &baud_rate);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Set protocol.
    node_status = NODE_set_protocol((NODE_protocol_t) protocol, (uint32_t) baud_rate);
    _CLI_check_driver_status(node_status, NODE_SUCCESS, ERROR_BASE_NODE);
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_node_write_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    UNA_access_status_t write_status;
    UNA_node_t node;
    int32_t node_addr = 0;
    uint32_t reg_addr = 0;
    uint32_t reg_value = 0;
    uint32_t reg_mask = 0;
    // Check if TX is allowed.
    if (DIP_SWITCH_get_tx_mode() == DIP_SWITCH_TX_MODE_DISABLED) {
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION;
        goto errors;
    }
    // Parse node address.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_HEXADECIMAL, CLI_CHAR_SEPARATOR, &node_addr);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Read address parameter.
    parser_status = SWREG_parse_register(cli_ctx.at_parser_ptr, CLI_CHAR_SEPARATOR, &reg_addr);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // First try with 3 parameters.
    parser_status = SWREG_parse_register(cli_ctx.at_parser_ptr, CLI_CHAR_SEPARATOR, &reg_value);
    if (parser_status == PARSER_SUCCESS) {
        // Try parsing register mask parameter.
        parser_status = SWREG_parse_register(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, &reg_mask);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    }
    else {
        // Try with only 2 parameters.
        parser_status = SWREG_parse_register(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, &reg_value);
        PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
        // Perform full write operation since mask is not given.
        reg_mask = UNA_REGISTER_MASK_ALL;
    }
    // Perform read operation.
    node.address = node_addr;
    node.board_id = UNA_BOARD_ID_ERROR;
    node_status = NODE_write_register(&node, reg_addr, reg_value, reg_mask, &write_status);
    _CLI_check_driver_status(node_status, NODE_SUCCESS, ERROR_BASE_NODE);
    // Print write status.
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) (write_status.all), STRING_FORMAT_HEXADECIMAL, 0);
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_node_read_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    UNA_access_status_t read_status;
    UNA_node_t node;
    int32_t node_addr = 0;
    uint32_t reg_addr = 0;
    uint32_t reg_value = 0;
    uint8_t idx = 0;
    // Check if TX is allowed.
    if (DIP_SWITCH_get_tx_mode() == DIP_SWITCH_TX_MODE_DISABLED) {
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION;
        goto errors;
    }
    // Parse node address.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_HEXADECIMAL, CLI_CHAR_SEPARATOR, &node_addr);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Read address parameter.
    parser_status = SWREG_parse_register(cli_ctx.at_parser_ptr, STRING_CHAR_NULL, &reg_addr);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Perform read operation.
    node.address = node_addr;
    node.board_id = UNA_BOARD_ID_ERROR;
    node_status = NODE_read_register(&node, reg_addr, &reg_value, &read_status);
    _CLI_check_driver_status(node_status, NODE_SUCCESS, ERROR_BASE_NODE);
    // Print read status and register value.
    AT_SLAVE_REPLY_ADD_INTEGER((int32_t) (read_status.all), STRING_FORMAT_HEXADECIMAL, 0);
    if (read_status.flags == 0) {
        AT_SLAVE_REPLY_ADD_STRING(":");
        for (idx = 0; idx < UNA_REGISTER_SIZE_BYTES; idx++) {
            AT_SLAVE_REPLY_ADD_INTEGER((int32_t) ((reg_value >> ((UNA_REGISTER_SIZE_BYTES - 1 - idx) << 3)) & 0xFF), STRING_FORMAT_HEXADECIMAL, 0);
        }
    }
    AT_SLAVE_REPLY_SEND();
errors:
    return status;
}

/*******************************************************************/
static AT_SLAVE_status_t _CLI_node_command_callback(void) {
    // Local variables.
    AT_SLAVE_status_t status = AT_SLAVE_SUCCESS;
    PARSER_status_t parser_status = PARSER_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    UNA_command_parameters_t command_params;
    int32_t node_addr = 0;
    uint8_t command_offset = 0;
    // Check if TX is allowed.
    if (DIP_SWITCH_get_tx_mode() == DIP_SWITCH_TX_MODE_DISABLED) {
        status = AT_SLAVE_ERROR_COMMAND_EXECUTION;
        goto errors;
    }
    // Parse node address.
    parser_status = PARSER_get_parameter(cli_ctx.at_parser_ptr, STRING_FORMAT_HEXADECIMAL, CLI_CHAR_SEPARATOR, &node_addr);
    PARSER_exit_error(AT_SLAVE_ERROR_BASE_PARSER);
    // Set command offset.
    command_offset = ((cli_ctx.at_parser_ptr)->separator_index) + 1;
    // Update parameters.
    command_params.node_addr = (UNA_node_address_t) node_addr;
    command_params.command = (char_t*) &((cli_ctx.at_parser_ptr)->buffer[command_offset]);
    // Print node access.
    AT_SLAVE_REPLY_ADD_INTEGER(UNA_NODE_ADDRESS_RS485_BRIDGE, STRING_FORMAT_HEXADECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(" > ");
    AT_SLAVE_REPLY_ADD_INTEGER(command_params.node_addr, STRING_FORMAT_HEXADECIMAL, 0);
    AT_SLAVE_REPLY_ADD_STRING(" : ");
    AT_SLAVE_REPLY_ADD_STRING(command_params.command);
    AT_SLAVE_REPLY_SEND();
    // Perform read operation.
    node_status = NODE_send_command(&command_params);
    _CLI_check_driver_status(node_status, NODE_SUCCESS, ERROR_BASE_NODE);
errors:
    return status;
}

/*******************************************************************/
static void _CLI_node_print_frame_callback(char_t* frame) {
    AT_SLAVE_REPLY_ADD_STRING(frame);
    AT_SLAVE_REPLY_SEND();
}

/*** AT functions ***/

/*******************************************************************/
CLI_status_t CLI_init(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    AT_SLAVE_configuration_t at_slave_config;
    uint8_t idx = 0;
    // Configuration.
    at_slave_config.terminal_instance = TERMINAL_INSTANCE_CLI;
#ifndef EMBEDDED_UTILS_AT_SLAVE_BAUD_RATE
    at_slave_config.terminal_baud_rate = 9600;
#endif
#ifdef AT_SLAVE_DYNAMIC_COMMAND_TRIGGER
    at_slave_config.command_trigger_cr_enable = 1;
    at_slave_config.command_trigger_lf_enable = 0;
#endif
#ifdef AT_SLAVE_DYNAMIC_REPLY_ENDING
    at_slave_config.reply_ending_cr_enable = 1;
    at_slave_config.reply_ending_lf_enable = 1;
#endif
    at_slave_config.process_callback = &_CLI_at_slave_process_callback;
    // Init AT driver.
    at_slave_status = AT_SLAVE_INIT(&at_slave_config, &(cli_ctx.at_parser_ptr));
    AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    // Register commands.
    for (idx = 0; idx < (sizeof(CLI_COMMANDS_LIST) / sizeof(AT_SLAVE_command_t)); idx++) {
        at_slave_status = AT_SLAVE_REGISTER_COMMAND(&(CLI_COMMANDS_LIST[idx]));
        AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    }
    // Init node layer.
    node_status = NODE_init(&_CLI_node_print_frame_callback);
    NODE_exit_error(CLI_ERROR_BASE_NODE);
errors:
    return status;
}

/*******************************************************************/
CLI_status_t CLI_de_init(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    uint8_t idx = 0;
    // Unregister commands.
    for (idx = 0; idx < (sizeof(CLI_COMMANDS_LIST) / sizeof(AT_SLAVE_command_t)); idx++) {
        at_slave_status = AT_SLAVE_UNREGISTER_COMMAND(&(CLI_COMMANDS_LIST[idx]));
        AT_SLAVE_stack_error(ERROR_BASE_CLI + CLI_ERROR_BASE_AT_SLAVE);
    }
    // Release AT driver.
    at_slave_status = AT_SLAVE_DE_INIT();
    AT_SLAVE_stack_error(ERROR_BASE_CLI + CLI_ERROR_BASE_AT_SLAVE);
    // Release node layer.
    node_status = NODE_de_init();
    NODE_stack_error(ERROR_BASE_CLI + CLI_ERROR_BASE_NODE);
    return status;
}

/*******************************************************************/
CLI_status_t CLI_process(void) {
    // Local variables.
    CLI_status_t status = CLI_SUCCESS;
    AT_SLAVE_status_t at_slave_status = AT_SLAVE_SUCCESS;
    NODE_status_t node_status = NODE_SUCCESS;
    // Check process flag.
    if (cli_ctx.at_slave_process_flag != 0) {
        // Clear flag.
        cli_ctx.at_slave_process_flag = 0;
        // Process AT driver.
        at_slave_status = AT_SLAVE_PROCESS();
        AT_SLAVE_exit_error(CLI_ERROR_BASE_AT_SLAVE);
    }
    // Process bus decoding.
    node_status = NODE_process();
    NODE_exit_error(CLI_ERROR_BASE_NODE);
errors:
    return status;
}
