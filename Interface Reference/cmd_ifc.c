#include <strings.h>
#include "yajl/api/yajl_file_tree.h"
#include "cmd_ifc.h"
#include "cmd_ifc_serialize.h"
#include "cmd_ifc_deserialize.h"
#include "meboware_pub.h"
#include "mem_manager_pub.h"


typedef struct
{
   const char*const func_name;
   void (*const cbk)(cmd_ifc_ctx_t*, yajl_val);
}_client_cbk_tbl_t;

typedef enum
{
   _BIO_GET_VERSION_IDX_ = 0,
   _BIO_GET_SERIAL_IDX_ = 1,
   _GPIO_GET_RAW_IDX_ = 2,
   _GPIO_INPUT_GET_IDX_ = 3,
   _GPIO_OUTPUT_SET_IDX_ = 4,
   _GCODE_PROCESS_COMMAND_IDX_ = 5,
   _GCODE_PROCESS_MACRO_IDX_ = 6,
   _HEATER_PARAM_SET_IDX_ = 7,
   _HEATER_PARAM_GET_IDX_ = 8,
   _HEATER_PARAM_SET_DEFAULTS_IDX_ = 9,
   _HEATER_VAR_SET_DEFAULTS_IDX_ = 10,
   _HEATER_TURN_ON_IDX_ = 11,
   _HEATER_TURN_OFF_IDX_ = 12,
   _HEATER_IN_GUARDBAND_IDX_ = 13,
   _HEATER_STATE_GET_IDX_ = 14,
   _HEATER_FAULT_GET_IDX_ = 15,
   _HEATER_VAR_SET_IDX_ = 16,
   _HEATER_VAR_GET_IDX_ = 17,
   _WIFI_START_WIFI_IDX_ = 18,
   _WIFI_STOP_WIFI_IDX_ = 19,
   _WIFI_CLIENT_CONNECT_IDX_ = 20,
   _WIFI_DISCONNECT_IDX_ = 21,
   _WIFI_CLIENT_GET_STATUS_IDX_ = 22,
   _WIFI_CLIENT_GET_CONFIGURATION_IDX_ = 23,
   _WIFI_SAVE_CONFIGURATION_IDX_ = 24,
   _WIFI_SET_AUTO_START_CONFIGURATION_ITEM_IDX_ = 25,
   _WIFI_SET_AUTO_CONNECT_CONFIGURATION_ITEM_IDX_ = 26,
   _WIFI_SET_AUTO_CONNECT_SSID_CONFIGURATION_ITEM_IDX_ = 27,
   _WIFI_SET_AUTO_CONNECT_KEY_CONFIGURATION_ITEM_IDX_ = 28,
   _WIFI_CLIENT_CONFIGURE_IDX_ = 29,
   _SERVO_DC_CONFIG_GET_IDX_ = 30,
   _SERVO_DC_CONFIG_SET_IDX_ = 31,
   _SERVO_DC_MOVE_DEFAULT_IDX_ = 32,
   _SERVO_DC_MOVE_IDX_ = 33,
   _SERVO_DC_MOVE_START_SYNC_IDX_ = 34,
   _SERVO_DC_MOVE_ACTIVE_IDX_ = 35,
   _SERVO_DC_PUT_IDLE_IDX_ = 36,
   _SERVO_DC_MOVE_MODIFY_IDX_ = 37,
   _SERVO_DC_MOVE_MODIFIER_VALIDATE_IDX_ = 38,
   _SERVO_DC_MOVE_METRICS_GET_IDX_ = 39,
   _SERVO_DC_MOVE_DIR_GET_IDX_ = 40,
   _SERVO_DC_POSITION_GET_IDX_ = 41,
   _SERVO_DC_POSITION_GET_CLIENT_IDX_ = 42,
   _SERVO_DC_POSITION_SET_IDX_ = 43,
   _SERVO_DC_POSITION_SET_CLIENT_IDX_ = 44,
   _SERVO_DC_TARGET_GET_CLIENT_IDX_ = 45,
   _SERVO_DC_UNITS_CLIENT_TO_NATIVE_IDX_ = 46,
   _SERVO_DC_UNITS_NATIVE_TO_CLIENT_IDX_ = 47,
   _SERVO_DC_NAME_STR_GET_IDX_ = 48,
   _SERVO_DC_BACKLASH_SET_IDX_ = 49,
   _SERVO_DC_TRACE_ENABLE_IDX_ = 50,
   _UNLOAD_INITIATE_IDX_ = 51,
   _LOAD_INITIATE_IDX_ = 52,
   _ENTER_DFU_MODE_IDX_ = 53,
   _UI_LED_IDX_ = 54,
   _SD_MMC_WRITE_IDX_ = 55,
   _SD_MMC_WRITE_BYTE_IDX_ = 56,
   _SD_MMC_READ_BYTE_IDX_ = 57,
   _SD_MMC_READ_IDX_ = 58,
   _SD_MMC_GET_STORAGE_INFO_IDX_ = 59,
   _HBRIDGE_DUTY_SET_IDX_ = 60,
   _WIFI_CLIENT_SCAN_REFRESH_IDX_ = 61,
   _WIFI_CLIENT_SCAN_GET_IDX_ = 62,
   _JM_DISABLE_NETWORK_TASKS_IDX_ = 63,
   _JM_ENABLE_NETWORK_TASKS_IDX_ = 64,
   _JM_ARE_NETWORK_TASKS_ENABLED_IDX_ = 65,
   _CHECK_STORE_CONNECTION_IDX_ = 66,
   _RESET_PRINTER_IDX_ = 67,
   _SERVO_DC_POSITION_GET_CLIENT_D_IDX_ = 68,
   _SERVO_DC_POSITION_SET_CLIENT_D_IDX_ = 69,
   _SERVO_DC_TARGET_GET_CLIENT_D_IDX_ = 70,
   _SERVO_DC_UNITS_CLIENT_TO_NATIVE_D_IDX_ = 71,
   _SERVO_DC_UNITS_NATIVE_TO_CLIENT_D_IDX_ = 72,
}_client_cnk_idx_t;

static void _execute_client_bio_get_version(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_bio_get_serial(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_gpio_get_raw(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_gpio_input_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_gpio_output_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_gcode_process_command(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_gcode_process_macro(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_param_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_param_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_param_set_defaults(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_var_set_defaults(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_turn_on(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_turn_off(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_in_guardband(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_state_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_fault_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_var_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_heater_var_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_start_wifi(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_stop_wifi(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_client_connect(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_disconnect(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_client_get_status(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_client_get_configuration(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_save_configuration(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_set_auto_start_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_set_auto_connect_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_set_auto_connect_ssid_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_set_auto_connect_key_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_client_configure(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_config_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_config_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move_default(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move_start_sync(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move_active(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_put_idle(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move_modify(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move_modifier_validate(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move_metrics_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_move_dir_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_position_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_position_get_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_position_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_position_set_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_target_get_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_units_client_to_native(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_units_native_to_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_name_str_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_backlash_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_trace_enable(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_unload_initiate(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_load_initiate(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_Enter_dfu_mode(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_ui_led(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_sd_mmc_write(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_sd_mmc_write_byte(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_sd_mmc_read_byte(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_sd_mmc_read(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_sd_mmc_get_storage_info(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_hbridge_duty_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_client_scan_refresh(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_wifi_client_scan_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_jm_disable_network_tasks(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_jm_enable_network_tasks(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_jm_are_network_tasks_enabled(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_check_store_connection(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_Reset_printer(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_position_get_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_position_set_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_target_get_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_units_client_to_native_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);
static void _execute_client_servo_dc_units_native_to_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command);

static const _client_cbk_tbl_t _cbk_tbl_[] = 
   {
      [_BIO_GET_VERSION_IDX_]={.func_name="bio_get_version",.cbk=&_execute_client_bio_get_version},
      [_BIO_GET_SERIAL_IDX_]={.func_name="bio_get_serial",.cbk=&_execute_client_bio_get_serial},
      [_GPIO_GET_RAW_IDX_]={.func_name="gpio_get_raw",.cbk=&_execute_client_gpio_get_raw},
      [_GPIO_INPUT_GET_IDX_]={.func_name="gpio_input_get",.cbk=&_execute_client_gpio_input_get},
      [_GPIO_OUTPUT_SET_IDX_]={.func_name="gpio_output_set",.cbk=&_execute_client_gpio_output_set},
      [_GCODE_PROCESS_COMMAND_IDX_]={.func_name="gcode_process_command",.cbk=&_execute_client_gcode_process_command},
      [_GCODE_PROCESS_MACRO_IDX_]={.func_name="gcode_process_macro",.cbk=&_execute_client_gcode_process_macro},
      [_HEATER_PARAM_SET_IDX_]={.func_name="heater_param_set",.cbk=&_execute_client_heater_param_set},
      [_HEATER_PARAM_GET_IDX_]={.func_name="heater_param_get",.cbk=&_execute_client_heater_param_get},
      [_HEATER_PARAM_SET_DEFAULTS_IDX_]={.func_name="heater_param_set_defaults",.cbk=&_execute_client_heater_param_set_defaults},
      [_HEATER_VAR_SET_DEFAULTS_IDX_]={.func_name="heater_var_set_defaults",.cbk=&_execute_client_heater_var_set_defaults},
      [_HEATER_TURN_ON_IDX_]={.func_name="heater_turn_on",.cbk=&_execute_client_heater_turn_on},
      [_HEATER_TURN_OFF_IDX_]={.func_name="heater_turn_off",.cbk=&_execute_client_heater_turn_off},
      [_HEATER_IN_GUARDBAND_IDX_]={.func_name="heater_in_guardband",.cbk=&_execute_client_heater_in_guardband},
      [_HEATER_STATE_GET_IDX_]={.func_name="heater_state_get",.cbk=&_execute_client_heater_state_get},
      [_HEATER_FAULT_GET_IDX_]={.func_name="heater_fault_get",.cbk=&_execute_client_heater_fault_get},
      [_HEATER_VAR_SET_IDX_]={.func_name="heater_var_set",.cbk=&_execute_client_heater_var_set},
      [_HEATER_VAR_GET_IDX_]={.func_name="heater_var_get",.cbk=&_execute_client_heater_var_get},
      [_WIFI_START_WIFI_IDX_]={.func_name="wifi_start_wifi",.cbk=&_execute_client_wifi_start_wifi},
      [_WIFI_STOP_WIFI_IDX_]={.func_name="wifi_stop_wifi",.cbk=&_execute_client_wifi_stop_wifi},
      [_WIFI_CLIENT_CONNECT_IDX_]={.func_name="wifi_client_connect",.cbk=&_execute_client_wifi_client_connect},
      [_WIFI_DISCONNECT_IDX_]={.func_name="wifi_disconnect",.cbk=&_execute_client_wifi_disconnect},
      [_WIFI_CLIENT_GET_STATUS_IDX_]={.func_name="wifi_client_get_status",.cbk=&_execute_client_wifi_client_get_status},
      [_WIFI_CLIENT_GET_CONFIGURATION_IDX_]={.func_name="wifi_client_get_configuration",.cbk=&_execute_client_wifi_client_get_configuration},
      [_WIFI_SAVE_CONFIGURATION_IDX_]={.func_name="wifi_save_configuration",.cbk=&_execute_client_wifi_save_configuration},
      [_WIFI_SET_AUTO_START_CONFIGURATION_ITEM_IDX_]={.func_name="wifi_set_auto_start_configuration_item",.cbk=&_execute_client_wifi_set_auto_start_configuration_item},
      [_WIFI_SET_AUTO_CONNECT_CONFIGURATION_ITEM_IDX_]={.func_name="wifi_set_auto_connect_configuration_item",.cbk=&_execute_client_wifi_set_auto_connect_configuration_item},
      [_WIFI_SET_AUTO_CONNECT_SSID_CONFIGURATION_ITEM_IDX_]={.func_name="wifi_set_auto_connect_ssid_configuration_item",.cbk=&_execute_client_wifi_set_auto_connect_ssid_configuration_item},
      [_WIFI_SET_AUTO_CONNECT_KEY_CONFIGURATION_ITEM_IDX_]={.func_name="wifi_set_auto_connect_key_configuration_item",.cbk=&_execute_client_wifi_set_auto_connect_key_configuration_item},
      [_WIFI_CLIENT_CONFIGURE_IDX_]={.func_name="wifi_client_configure",.cbk=&_execute_client_wifi_client_configure},
      [_SERVO_DC_CONFIG_GET_IDX_]={.func_name="servo_dc_config_get",.cbk=&_execute_client_servo_dc_config_get},
      [_SERVO_DC_CONFIG_SET_IDX_]={.func_name="servo_dc_config_set",.cbk=&_execute_client_servo_dc_config_set},
      [_SERVO_DC_MOVE_DEFAULT_IDX_]={.func_name="servo_dc_move_default",.cbk=&_execute_client_servo_dc_move_default},
      [_SERVO_DC_MOVE_IDX_]={.func_name="servo_dc_move",.cbk=&_execute_client_servo_dc_move},
      [_SERVO_DC_MOVE_START_SYNC_IDX_]={.func_name="servo_dc_move_start_sync",.cbk=&_execute_client_servo_dc_move_start_sync},
      [_SERVO_DC_MOVE_ACTIVE_IDX_]={.func_name="servo_dc_move_active",.cbk=&_execute_client_servo_dc_move_active},
      [_SERVO_DC_PUT_IDLE_IDX_]={.func_name="servo_dc_put_idle",.cbk=&_execute_client_servo_dc_put_idle},
      [_SERVO_DC_MOVE_MODIFY_IDX_]={.func_name="servo_dc_move_modify",.cbk=&_execute_client_servo_dc_move_modify},
      [_SERVO_DC_MOVE_MODIFIER_VALIDATE_IDX_]={.func_name="servo_dc_move_modifier_validate",.cbk=&_execute_client_servo_dc_move_modifier_validate},
      [_SERVO_DC_MOVE_METRICS_GET_IDX_]={.func_name="servo_dc_move_metrics_get",.cbk=&_execute_client_servo_dc_move_metrics_get},
      [_SERVO_DC_MOVE_DIR_GET_IDX_]={.func_name="servo_dc_move_dir_get",.cbk=&_execute_client_servo_dc_move_dir_get},
      [_SERVO_DC_POSITION_GET_IDX_]={.func_name="servo_dc_position_get",.cbk=&_execute_client_servo_dc_position_get},
      [_SERVO_DC_POSITION_GET_CLIENT_IDX_]={.func_name="servo_dc_position_get_client",.cbk=&_execute_client_servo_dc_position_get_client},
      [_SERVO_DC_POSITION_SET_IDX_]={.func_name="servo_dc_position_set",.cbk=&_execute_client_servo_dc_position_set},
      [_SERVO_DC_POSITION_SET_CLIENT_IDX_]={.func_name="servo_dc_position_set_client",.cbk=&_execute_client_servo_dc_position_set_client},
      [_SERVO_DC_TARGET_GET_CLIENT_IDX_]={.func_name="servo_dc_target_get_client",.cbk=&_execute_client_servo_dc_target_get_client},
      [_SERVO_DC_UNITS_CLIENT_TO_NATIVE_IDX_]={.func_name="servo_dc_units_client_to_native",.cbk=&_execute_client_servo_dc_units_client_to_native},
      [_SERVO_DC_UNITS_NATIVE_TO_CLIENT_IDX_]={.func_name="servo_dc_units_native_to_client",.cbk=&_execute_client_servo_dc_units_native_to_client},
      [_SERVO_DC_NAME_STR_GET_IDX_]={.func_name="servo_dc_name_str_get",.cbk=&_execute_client_servo_dc_name_str_get},
      [_SERVO_DC_BACKLASH_SET_IDX_]={.func_name="servo_dc_backlash_set",.cbk=&_execute_client_servo_dc_backlash_set},
      [_SERVO_DC_TRACE_ENABLE_IDX_]={.func_name="servo_dc_trace_enable",.cbk=&_execute_client_servo_dc_trace_enable},
      [_UNLOAD_INITIATE_IDX_]={.func_name="unload_initiate",.cbk=&_execute_client_unload_initiate},
      [_LOAD_INITIATE_IDX_]={.func_name="load_initiate",.cbk=&_execute_client_load_initiate},
      [_ENTER_DFU_MODE_IDX_]={.func_name="Enter_dfu_mode",.cbk=&_execute_client_Enter_dfu_mode},
      [_UI_LED_IDX_]={.func_name="ui_led",.cbk=&_execute_client_ui_led},
      [_SD_MMC_WRITE_IDX_]={.func_name="sd_mmc_write",.cbk=&_execute_client_sd_mmc_write},
      [_SD_MMC_WRITE_BYTE_IDX_]={.func_name="sd_mmc_write_byte",.cbk=&_execute_client_sd_mmc_write_byte},
      [_SD_MMC_READ_BYTE_IDX_]={.func_name="sd_mmc_read_byte",.cbk=&_execute_client_sd_mmc_read_byte},
      [_SD_MMC_READ_IDX_]={.func_name="sd_mmc_read",.cbk=&_execute_client_sd_mmc_read},
      [_SD_MMC_GET_STORAGE_INFO_IDX_]={.func_name="sd_mmc_get_storage_info",.cbk=&_execute_client_sd_mmc_get_storage_info},
      [_HBRIDGE_DUTY_SET_IDX_]={.func_name="hbridge_duty_set",.cbk=&_execute_client_hbridge_duty_set},
      [_WIFI_CLIENT_SCAN_REFRESH_IDX_]={.func_name="wifi_client_scan_refresh",.cbk=&_execute_client_wifi_client_scan_refresh},
      [_WIFI_CLIENT_SCAN_GET_IDX_]={.func_name="wifi_client_scan_get",.cbk=&_execute_client_wifi_client_scan_get},
      [_JM_DISABLE_NETWORK_TASKS_IDX_]={.func_name="jm_disable_network_tasks",.cbk=&_execute_client_jm_disable_network_tasks},
      [_JM_ENABLE_NETWORK_TASKS_IDX_]={.func_name="jm_enable_network_tasks",.cbk=&_execute_client_jm_enable_network_tasks},
      [_JM_ARE_NETWORK_TASKS_ENABLED_IDX_]={.func_name="jm_are_network_tasks_enabled",.cbk=&_execute_client_jm_are_network_tasks_enabled},
      [_CHECK_STORE_CONNECTION_IDX_]={.func_name="check_store_connection",.cbk=&_execute_client_check_store_connection},
      [_RESET_PRINTER_IDX_]={.func_name="Reset_printer",.cbk=&_execute_client_Reset_printer},
      [_SERVO_DC_POSITION_GET_CLIENT_D_IDX_]={.func_name="servo_dc_position_get_client_d",.cbk=&_execute_client_servo_dc_position_get_client_d},
      [_SERVO_DC_POSITION_SET_CLIENT_D_IDX_]={.func_name="servo_dc_position_set_client_d",.cbk=&_execute_client_servo_dc_position_set_client_d},
      [_SERVO_DC_TARGET_GET_CLIENT_D_IDX_]={.func_name="servo_dc_target_get_client_d",.cbk=&_execute_client_servo_dc_target_get_client_d},
      [_SERVO_DC_UNITS_CLIENT_TO_NATIVE_D_IDX_]={.func_name="servo_dc_units_client_to_native_d",.cbk=&_execute_client_servo_dc_units_client_to_native_d},
      [_SERVO_DC_UNITS_NATIVE_TO_CLIENT_D_IDX_]={.func_name="servo_dc_units_native_to_client_d",.cbk=&_execute_client_servo_dc_units_native_to_client_d},
   };


#define _CMD_IFC_REQUEST_ "request"
#define _CMD_IFC_RESPONSE_ "response"
#define _CMD_IFC_ONEWAY_ "oneway"
#define _CMD_IFC_TWOWAY_ "twoway"
#define _CMD_IFC_ACK_ "ack"

#define ARENA_SIZE 1024
#define ARENA_ALIGNMENT 8
#define PROXY_HEAP_SIZE 4096
#define PROXY_HEAP_SLOT_SIZE 16

_Static_assert(sizeof(struct yajl_val_s) <= PROXY_HEAP_SLOT_SIZE, "yajl_val_s does not fit in proxy heap slot");

//Base paths
static const char* _base_transport_path_[] = {"transport", NULL};
static const char* _base_data_path_[] = {"data", NULL};

//Static vars
static pool_allocator pool_alloc = 0;

static int32_t _cmd_ifc_parse_transport(yajl_val transport_yajl, transport_t* transport);
static int32_t _cmd_ifc_process_data(yajl_val data_yajl, cmd_ifc_ctx_t* ctx);
static void* _cmd_ifc_yajl_malloc(void *ctx, size_t sz);
static void* _cmd_ifc_yajl_realloc(void *ctx, void * ptr, size_t sz);
static void _cmd_ifc_yajl_free(void *ctx, void * ptr);

/*******cmd_ifc interface functions*******/

//Init cmd ifc
void cmd_ifc_init(void)
{
    pool_alloc = pool_allocator_init(PROXY_HEAP_SLOT_SIZE, PROXY_HEAP_SIZE/PROXY_HEAP_SLOT_SIZE);
    assert(pool_alloc);
}

#define IFC_EXEC_TMP_BUF_SIZE 20

//Handle general json
const char* cmd_ifc_execute(const char* json)
{
   yajl_context_t yajl_ctx = {0};
   yajl_status status = yajl_status_ok;
   yajl_val yajl_json = 0;
   cmd_ifc_ctx_t ctx;
   char tmp_buf[IFC_EXEC_TMP_BUF_SIZE] = {0};
   transport_t transport = {0};

   //Allocation functions
   yajl_alloc_funcs alloc_funcs =
         {
              .malloc = _cmd_ifc_yajl_malloc,
              .realloc = _cmd_ifc_yajl_realloc,
              .free = _cmd_ifc_yajl_free,
              .ctx = pool_alloc,
         };

   //Parse the json
   yajl_handle handle = yajl_inc_tree_parse_start(&yajl_ctx, &alloc_funcs);
   assert(handle);

   //Parse the JSON
   //NOTE: This can incrementally parse if needed
   status = yajl_inc_tree_parse(handle, json, strlen(json));
   assert(yajl_status_ok == status);
   yajl_json = yajl_inc_tree_parse_complete(handle);
   assert(yajl_json);

   //Get transport information
   yajl_val transport_yajl = yajl_file_tree_get(yajl_json, _base_transport_path_, yajl_t_object);
   assert(transport_yajl);

   //Parse the transport info
   assert(_cmd_ifc_parse_transport(transport_yajl, &transport) >= 0);

   //Only support request types from the client for now
   if (!(transport.attrs & T_REQUEST))
   {
      assert(0);
      yajl_inc_tree_free(handle);
      return 0;
   }

   //Initialize cmd ifc context
   cmd_ifc_ctx_init(&ctx);

   //Prepare transport for return if two way
   if (transport.attrs & T_TWOWAY)
   {
      //Make sure the yajl state and data is clear
      yajl_gen_clear(ctx.yajl_gen);
      yajl_gen_reset(ctx.yajl_gen, 0);

      //Create transport object
      yajl_gen_map_open(ctx.yajl_gen);
      GEN_CONST_STRING(ctx.yajl_gen, "transport");
      yajl_gen_map_open(ctx.yajl_gen);
      GEN_CONST_STRING(ctx.yajl_gen, "id");
      snprintf(tmp_buf, IFC_EXEC_TMP_BUF_SIZE, "%u", (unsigned int)transport.msg_id);
      GEN_NUMBER(ctx.yajl_gen, tmp_buf);
      GEN_CONST_STRING(ctx.yajl_gen, "attrs");
      yajl_gen_array_open(ctx.yajl_gen);

      //Populate transport attributes
      if (transport.attrs & T_REQUEST)
      {
         //Two way request, this must be a response
         GEN_CONST_STRING(ctx.yajl_gen, _CMD_IFC_RESPONSE_);
         //All responses are one way for now
         //NOTE: In the future, a response can be a two way,
         //      which would result in the firmware waiting for
         //      an ack from the client
          GEN_CONST_STRING(ctx.yajl_gen, _CMD_IFC_ONEWAY_);
      }

      yajl_gen_array_close(ctx.yajl_gen);
      yajl_gen_map_close(ctx.yajl_gen);
      GEN_CONST_STRING(ctx.yajl_gen, "data");
      yajl_gen_map_open(ctx.yajl_gen);
   }

   //Get the data segment of the message
   yajl_val data_yajl = yajl_file_tree_get(yajl_json, _base_data_path_, yajl_t_object);
   assert(data_yajl);

   //Process the data segment
   _cmd_ifc_process_data(data_yajl, &ctx);

   //Complete return if two way
   if (transport.attrs & T_TWOWAY)
   {
      char* ret_data = 0;
      size_t ret_length = 0;

      //Close the initial transport layer brackets
      yajl_gen_map_close(ctx.yajl_gen);
      yajl_gen_map_close(ctx.yajl_gen);

      //Generate the return data
      yajl_gen_get_buf(ctx.yajl_gen, (const uint8_t**)&ret_data, &ret_length);
      assert(ret_data);

      //Send the return data
      meboware_function_return_send(ret_data);
   }

   //Free the context data
   cmd_ifc_ctx_deinit(&ctx);

   //Cleanup yajl tree
   yajl_inc_tree_free(handle);

   return 0;
}

/******Internal cmd_ifc functions********/

//Initialize a context for first use
void cmd_ifc_ctx_init(cmd_ifc_ctx_t* ctx)
{
   assert(ctx);

   if (!ctx)
   {
      return;
   }

   //Zero out all data
   bzero(ctx, sizeof(cmd_ifc_ctx_t));

   // Init allocation arena
   ctx->alloc_arena = malloc(ARENA_SIZE);
   ctx->arena_size = ARENA_SIZE;
   ctx->alloc_offset = 0;

   //Allocation functions
   const yajl_alloc_funcs _yajl_alloc_funcs =
         {
              .malloc = _cmd_ifc_yajl_malloc,
              .realloc = _cmd_ifc_yajl_realloc,
              .free = _cmd_ifc_yajl_free,
              .ctx = pool_alloc,
         };

   //Prepare yajl generator
   ctx->yajl_gen = yajl_gen_alloc(&_yajl_alloc_funcs);
   assert(ctx->yajl_gen);
}

//De-initialize/cleanup context when done using it
void cmd_ifc_ctx_deinit(cmd_ifc_ctx_t* ctx)
{
   if (!ctx)
   {
      return;
   }

   //Reset the allocation arena
   free(ctx->alloc_arena);
   ctx->alloc_arena = 0;
   ctx->alloc_offset = 0;
   ctx->arena_size = 0;

   //Release yajl generator
   yajl_gen_free(ctx->yajl_gen);
}

//Allocate memory function
void* cmd_ifc_alloc(cmd_ifc_ctx_t* ctx, uint32_t size)
{
   // ensure alignment
   size = (size + ARENA_ALIGNMENT-1) & ~(ARENA_ALIGNMENT-1);
   assert(ctx->alloc_offset + size < ctx->arena_size);
   void *ptr = ctx->alloc_arena + ctx->alloc_offset;
   ctx->alloc_offset += size;
   return ptr;
}

static int32_t _cmd_ifc_parse_transport(yajl_val transport_yajl, transport_t* transport)
{
   int32_t status = -1;
   yajl_val transport_yajl_array = 0;
   yajl_val transport_yajl_msg_id = 0;

   assert(transport_yajl);
   assert(transport);

   //Get the transport attributes
   transport_yajl_array = yajl_file_tree_get(transport_yajl, (const char*[]){"attrs", NULL}, yajl_t_array);
   assert(transport_yajl_array);

   //Get the transport message ID
   transport_yajl_msg_id = yajl_file_tree_get(transport_yajl, (const char*[]){"id", NULL}, yajl_t_number);
   assert(transport_yajl_msg_id);

   //Iterate the attributes
   for (int i = 0; i < transport_yajl_array->u.array.len; i++)
   {
      if (0 == strcmp(transport_yajl_array->u.array.values[i]->u.string, _CMD_IFC_REQUEST_))
      {
         transport->attrs |= T_REQUEST;
      }
      else if (0 == strcmp(transport_yajl_array->u.array.values[i]->u.string, _CMD_IFC_RESPONSE_))
      {
         transport->attrs |= T_RESPONSE;
      }
      else if (0 == strcmp(transport_yajl_array->u.array.values[i]->u.string, _CMD_IFC_ONEWAY_))
      {
         transport->attrs |= T_ONEWAY;
      }
      else if (0 == strcmp(transport_yajl_array->u.array.values[i]->u.string, _CMD_IFC_TWOWAY_))
      {
         transport->attrs |= T_TWOWAY;
      }
      else if (0 == strcmp(transport_yajl_array->u.array.values[i]->u.string, _CMD_IFC_ACK_))
      {
         transport->attrs |= T_ACK;
      }
   }

   //Get the message ID
   transport->msg_id = YAJL_GET_INTEGER(transport_yajl_msg_id);

   //Success
   status = 0;

   return status;
}

static int32_t _cmd_ifc_process_data(yajl_val data_yajl, cmd_ifc_ctx_t* ctx)
{
   //Paths based on data object
   static const char* command_path[] = {"command", NULL};
   static const char* idx_path[] = {"idx", NULL};
   static const char* name_path[] = {"name", NULL};

   /*************************Command data type processing**************************************/

   //Start the command map for the response
   GEN_CONST_STRING(ctx->yajl_gen, "command");
   yajl_gen_map_open(ctx->yajl_gen);

   //Get the command object
   yajl_val yajl_command_obj = yajl_file_tree_get(data_yajl, command_path, yajl_t_object);
   assert(yajl_command_obj);

   //Get the command index
   yajl_val yajl_cmd_idx = yajl_file_tree_get(yajl_command_obj, idx_path, yajl_t_number);
   assert(yajl_cmd_idx);
   assert(YAJL_GET_INTEGER(yajl_cmd_idx) <= (sizeof(_cbk_tbl_)/sizeof(_client_cbk_tbl_t)));

   //Get the command name
   yajl_val yajl_cmd_name = yajl_file_tree_get(yajl_command_obj, name_path, yajl_t_string);
   assert(yajl_cmd_name);

   //Check indexed command name matches name in callback array
   assert(0 == memcmp(yajl_cmd_name->u.string, _cbk_tbl_[YAJL_GET_INTEGER(yajl_cmd_idx)].func_name, strlen(_cbk_tbl_[YAJL_GET_INTEGER(yajl_cmd_idx)].func_name)));

   //Generate command name and idx of response (this is just an echo back of the request)
   GEN_CONST_STRING(ctx->yajl_gen, "name");
   GEN_STRING(ctx->yajl_gen, yajl_cmd_name->u.string);
   GEN_CONST_STRING(ctx->yajl_gen, "idx");
   yajl_gen_integer(ctx->yajl_gen, YAJL_GET_INTEGER(yajl_cmd_idx));

   //Call associated command directly
   _cbk_tbl_[YAJL_GET_INTEGER(yajl_cmd_idx)].cbk(ctx, yajl_command_obj);

   //Close the generated command data
   yajl_gen_map_close(ctx->yajl_gen);

   /******************************************************************************************/

   return 0;
}

static void* _cmd_ifc_yajl_malloc(void *ctx, size_t sz)
{
    return pool_malloc((pool_allocator)ctx, sz);
}

static void* _cmd_ifc_yajl_realloc(void *ctx, void * ptr, size_t sz)
{
    return pool_realloc((pool_allocator)ctx, ptr, sz);
}

static void _cmd_ifc_yajl_free(void *ctx, void * ptr)
{
    return pool_free((pool_allocator)ctx, ptr);
}



static void _execute_client_bio_get_version(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   char * *ret = (char **)cmd_ifc_alloc(ctx, sizeof(char *));

   //Execute interface function
   *ret = (char *)bio_get_version();

   //Serialize all possible return data
   cmd_ifc_serialize_char_ptr(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_bio_get_serial(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   char * *ret = (char **)cmd_ifc_alloc(ctx, sizeof(char *));

   //Execute interface function
   *ret = (char *)bio_get_serial();

   //Serialize all possible return data
   cmd_ifc_serialize_char_ptr(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_gpio_get_raw(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   _Bool *ret = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));
   gpio_name_t* gpio = (gpio_name_t*)cmd_ifc_alloc(ctx, sizeof(gpio_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_gpio_name_t(ctx, yajl_args, "gpio", gpio);

   //Execute interface function
   *ret = (_Bool)gpio_get_raw(*gpio);

   //Serialize all possible return data
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_gpio_name_t(ctx->yajl_gen, "gpio", gpio);
}

static void _execute_client_gpio_input_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   input_state_t *ret = (input_state_t*)cmd_ifc_alloc(ctx, sizeof(input_state_t));
   gpio_input_name_t* pin = (gpio_input_name_t*)cmd_ifc_alloc(ctx, sizeof(gpio_input_name_t));
   _Bool* debounce = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_gpio_input_name_t(ctx, yajl_args, "pin", pin);
   cmd_ifc_deserialize__Bool(ctx, yajl_args, "debounce", debounce);

   //Execute interface function
   *ret = (input_state_t)gpio_input_get(*pin, *debounce);

   //Serialize all possible return data
   cmd_ifc_serialize_input_state_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_gpio_input_name_t(ctx->yajl_gen, "pin", pin);
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "debounce", debounce);
}

static void _execute_client_gpio_output_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   gpio_name_t* pin = (gpio_name_t*)cmd_ifc_alloc(ctx, sizeof(gpio_name_t));
   _Bool* value = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_gpio_name_t(ctx, yajl_args, "pin", pin);
   cmd_ifc_deserialize__Bool(ctx, yajl_args, "value", value);

   //Execute interface function
   (void)gpio_output_set(*pin, *value);

   //Serialize all possible return data
   cmd_ifc_serialize_gpio_name_t(ctx->yajl_gen, "pin", pin);
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "value", value);
}

static void _execute_client_gcode_process_command(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   gcode_process_result_t *ret = (gcode_process_result_t*)cmd_ifc_alloc(ctx, sizeof(gcode_process_result_t));
   char ** command = (char **)cmd_ifc_alloc(ctx, sizeof(char *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_char_ptr(ctx, yajl_args, "command", command);

   //Execute interface function
   *ret = (gcode_process_result_t)gcode_process_command(*command);

   //Serialize all possible return data
   cmd_ifc_serialize_gcode_process_result_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_char_ptr(ctx->yajl_gen, "command", command);
}

static void _execute_client_gcode_process_macro(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   gcode_process_result_t *ret = (gcode_process_result_t*)cmd_ifc_alloc(ctx, sizeof(gcode_process_result_t));
   char ** macro = (char **)cmd_ifc_alloc(ctx, sizeof(char *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_char_ptr(ctx, yajl_args, "macro", macro);

   //Execute interface function
   *ret = (gcode_process_result_t)gcode_process_macro(*macro);

   //Serialize all possible return data
   cmd_ifc_serialize_gcode_process_result_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_char_ptr(ctx->yajl_gen, "macro", macro);
}

static void _execute_client_heater_param_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int16_t *ret = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));
   heater_params_t* param_num = (heater_params_t*)cmd_ifc_alloc(ctx, sizeof(heater_params_t));
   float* param_val = (float*)cmd_ifc_alloc(ctx, sizeof(float));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_heater_params_t(ctx, yajl_args, "param_num", param_num);
   cmd_ifc_deserialize_float(ctx, yajl_args, "param_val", param_val);

   //Execute interface function
   *ret = (int16_t)heater_param_set(*param_num, *param_val);

   //Serialize all possible return data
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_heater_params_t(ctx->yajl_gen, "param_num", param_num);
   cmd_ifc_serialize_float(ctx->yajl_gen, "param_val", param_val);
}

static void _execute_client_heater_param_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int16_t *ret = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));
   heater_params_t* param_num = (heater_params_t*)cmd_ifc_alloc(ctx, sizeof(heater_params_t));
   float ** param_val = (float **)cmd_ifc_alloc(ctx, sizeof(float *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_heater_params_t(ctx, yajl_args, "param_num", param_num);
   cmd_ifc_deserialize_float_ptr(ctx, yajl_args, "param_val", param_val);

   //Execute interface function
   *ret = (int16_t)heater_param_get(*param_num, *param_val);

   //Serialize all possible return data
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_heater_params_t(ctx->yajl_gen, "param_num", param_num);
   cmd_ifc_serialize_float_ptr(ctx->yajl_gen, "param_val", param_val);
}

static void _execute_client_heater_param_set_defaults(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Execute interface function
   (void)heater_param_set_defaults();
}

static void _execute_client_heater_var_set_defaults(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Execute interface function
   (void)heater_var_set_defaults();
}

static void _execute_client_heater_turn_on(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   int16_t *ret = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));

   //Execute interface function
   *ret = (int16_t)heater_turn_on();

   //Serialize all possible return data
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_heater_turn_off(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   int16_t *ret = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));

   //Execute interface function
   *ret = (int16_t)heater_turn_off();

   //Serialize all possible return data
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_heater_in_guardband(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   heater_guardband_t *ret = (heater_guardband_t*)cmd_ifc_alloc(ctx, sizeof(heater_guardband_t));

   //Execute interface function
   *ret = (heater_guardband_t)heater_in_guardband();

   //Serialize all possible return data
   cmd_ifc_serialize_heater_guardband_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_heater_state_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   heater_state_t *ret = (heater_state_t*)cmd_ifc_alloc(ctx, sizeof(heater_state_t));

   //Execute interface function
   *ret = (heater_state_t)heater_state_get();

   //Serialize all possible return data
   cmd_ifc_serialize_heater_state_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_heater_fault_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   heater_fault_t *ret = (heater_fault_t*)cmd_ifc_alloc(ctx, sizeof(heater_fault_t));

   //Execute interface function
   *ret = (heater_fault_t)heater_fault_get();

   //Serialize all possible return data
   cmd_ifc_serialize_heater_fault_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_heater_var_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int16_t *ret = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));
   HEATER_VARS_m* var_num = (HEATER_VARS_m*)cmd_ifc_alloc(ctx, sizeof(HEATER_VARS_m));
   float* var_val = (float*)cmd_ifc_alloc(ctx, sizeof(float));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_HEATER_VARS_m(ctx, yajl_args, "var_num", var_num);
   cmd_ifc_deserialize_float(ctx, yajl_args, "var_val", var_val);

   //Execute interface function
   *ret = (int16_t)heater_var_set(*var_num, *var_val);

   //Serialize all possible return data
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_HEATER_VARS_m(ctx->yajl_gen, "var_num", var_num);
   cmd_ifc_serialize_float(ctx->yajl_gen, "var_val", var_val);
}

static void _execute_client_heater_var_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int16_t *ret = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));
   HEATER_VARS_m* var_num = (HEATER_VARS_m*)cmd_ifc_alloc(ctx, sizeof(HEATER_VARS_m));
   float ** var_val = (float **)cmd_ifc_alloc(ctx, sizeof(float *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_HEATER_VARS_m(ctx, yajl_args, "var_num", var_num);
   cmd_ifc_deserialize_float_ptr(ctx, yajl_args, "var_val", var_val);

   //Execute interface function
   *ret = (int16_t)heater_var_get(*var_num, *var_val);

   //Serialize all possible return data
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_HEATER_VARS_m(ctx->yajl_gen, "var_num", var_num);
   cmd_ifc_serialize_float_ptr(ctx->yajl_gen, "var_val", var_val);
}

static void _execute_client_wifi_start_wifi(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);

   //Execute interface function
   *ret = (int32_t)wifi_start_wifi(*interface_t);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
}

static void _execute_client_wifi_stop_wifi(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);

   //Execute interface function
   *ret = (int32_t)wifi_stop_wifi(*interface_t);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
}

static void _execute_client_wifi_client_connect(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));
   wifi_client_connect_t* connect_t = (wifi_client_connect_t*)cmd_ifc_alloc(ctx, sizeof(wifi_client_connect_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);
   cmd_ifc_deserialize_wifi_client_connect_t(ctx, yajl_args, "connect_t", connect_t);

   //Execute interface function
   *ret = (int32_t)wifi_client_connect(*interface_t, *connect_t);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
   cmd_ifc_serialize_wifi_client_connect_t(ctx->yajl_gen, "connect_t", connect_t);
}

static void _execute_client_wifi_disconnect(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);

   //Execute interface function
   *ret = (int32_t)wifi_disconnect(*interface_t);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
}

static void _execute_client_wifi_client_get_status(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   wifi_status_t *ret = (wifi_status_t*)cmd_ifc_alloc(ctx, sizeof(wifi_status_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);

   //Execute interface function
   *ret = (wifi_status_t)wifi_client_get_status(*interface_t);

   //Serialize all possible return data
   cmd_ifc_serialize_wifi_status_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
}

static void _execute_client_wifi_client_get_configuration(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   wifi_config_t *ret = (wifi_config_t*)cmd_ifc_alloc(ctx, sizeof(wifi_config_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);

   //Execute interface function
   *ret = (wifi_config_t)wifi_client_get_configuration(*interface_t);

   //Serialize all possible return data
   cmd_ifc_serialize_wifi_config_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
}

static void _execute_client_wifi_save_configuration(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);

   //Execute interface function
   *ret = (int32_t)wifi_save_configuration(*interface_t);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
}

static void _execute_client_wifi_set_auto_start_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));
   _Bool* auto_start = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);
   cmd_ifc_deserialize__Bool(ctx, yajl_args, "auto_start", auto_start);

   //Execute interface function
   *ret = (int32_t)wifi_set_auto_start_configuration_item(*interface_t, *auto_start);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "auto_start", auto_start);
}

static void _execute_client_wifi_set_auto_connect_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));
   _Bool* auto_connect = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);
   cmd_ifc_deserialize__Bool(ctx, yajl_args, "auto_connect", auto_connect);

   //Execute interface function
   *ret = (int32_t)wifi_set_auto_connect_configuration_item(*interface_t, *auto_connect);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "auto_connect", auto_connect);
}

static void _execute_client_wifi_set_auto_connect_ssid_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));
   char ** auto_connect_ssid = (char **)cmd_ifc_alloc(ctx, sizeof(char *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);
   cmd_ifc_deserialize_char_ptr(ctx, yajl_args, "auto_connect_ssid", auto_connect_ssid);

   //Execute interface function
   *ret = (int32_t)wifi_set_auto_connect_ssid_configuration_item(*interface_t, *auto_connect_ssid);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
   cmd_ifc_serialize_char_ptr(ctx->yajl_gen, "auto_connect_ssid", auto_connect_ssid);
}

static void _execute_client_wifi_set_auto_connect_key_configuration_item(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));
   char ** auto_connect_key = (char **)cmd_ifc_alloc(ctx, sizeof(char *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);
   cmd_ifc_deserialize_char_ptr(ctx, yajl_args, "auto_connect_key", auto_connect_key);

   //Execute interface function
   *ret = (int32_t)wifi_set_auto_connect_key_configuration_item(*interface_t, *auto_connect_key);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
   cmd_ifc_serialize_char_ptr(ctx->yajl_gen, "auto_connect_key", auto_connect_key);
}

static void _execute_client_wifi_client_configure(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));
   int32_t* cmd = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_config_t ** config = (wifi_config_t **)cmd_ifc_alloc(ctx, sizeof(wifi_config_t *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);
   cmd_ifc_deserialize_int32_t(ctx, yajl_args, "cmd", cmd);
   cmd_ifc_deserialize_wifi_config_t_ptr(ctx, yajl_args, "config", config);

   //Execute interface function
   *ret = (int32_t)wifi_client_configure(*interface_t, *cmd, *config);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "cmd", cmd);
   cmd_ifc_serialize_wifi_config_t_ptr(ctx->yajl_gen, "config", config);
}

static void _execute_client_servo_dc_config_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_client_config_t *ret = (servo_dc_client_config_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_client_config_t));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (servo_dc_client_config_t)servo_dc_config_get(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_client_config_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_config_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   servo_dc_client_config_t* config = (servo_dc_client_config_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_client_config_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_servo_dc_client_config_t(ctx, yajl_args, "config", config);

   //Execute interface function
   (void)servo_dc_config_set(*servo_name, *config);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_servo_dc_client_config_t(ctx->yajl_gen, "config", config);
}

static void _execute_client_servo_dc_move_default(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   servo_dc_move_config_t *ret = (servo_dc_move_config_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_move_config_t));

   //Execute interface function
   *ret = (servo_dc_move_config_t)servo_dc_move_default();

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_move_config_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_servo_dc_move(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_move_call_result_t *ret = (servo_move_call_result_t*)cmd_ifc_alloc(ctx, sizeof(servo_move_call_result_t));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   servo_dc_move_config_t ** move_config = (servo_dc_move_config_t **)cmd_ifc_alloc(ctx, sizeof(servo_dc_move_config_t *));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_servo_dc_move_config_t_ptr(ctx, yajl_args, "move_config", move_config);

   //Execute interface function
   *ret = (servo_move_call_result_t)servo_dc_move(*servo_name, *move_config);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_move_call_result_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_servo_dc_move_config_t_ptr(ctx->yajl_gen, "move_config", move_config);
}

static void _execute_client_servo_dc_move_start_sync(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Execute interface function
   (void)servo_dc_move_start_sync();
}

static void _execute_client_servo_dc_move_active(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   _Bool *ret = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (_Bool)servo_dc_move_active(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_put_idle(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   _Bool *ret = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (_Bool)servo_dc_put_idle(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_move_modify(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   uint8_t *ret = (uint8_t*)cmd_ifc_alloc(ctx, sizeof(uint8_t));
   servo_dc_move_modifier_data_t ** modifer_data = (servo_dc_move_modifier_data_t **)cmd_ifc_alloc(ctx, sizeof(servo_dc_move_modifier_data_t *));
   uint32_t* count = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));
   _Bool* validate = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_move_modifier_data_t_ptr(ctx, yajl_args, "modifer_data", modifer_data);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "count", count);
   cmd_ifc_deserialize__Bool(ctx, yajl_args, "validate", validate);

   //Execute interface function
   *ret = (uint8_t)servo_dc_move_modify(*modifer_data, *count, *validate);

   //Serialize all possible return data
   cmd_ifc_serialize_uint8_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_move_modifier_data_t_ptr(ctx->yajl_gen, "modifer_data", modifer_data);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "count", count);
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "validate", validate);
}

static void _execute_client_servo_dc_move_modifier_validate(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   _Bool *ret = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));
   servo_dc_move_modifier_data_t ** modifier_data = (servo_dc_move_modifier_data_t **)cmd_ifc_alloc(ctx, sizeof(servo_dc_move_modifier_data_t *));
   uint32_t* count = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_move_modifier_data_t_ptr(ctx, yajl_args, "modifier_data", modifier_data);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "count", count);

   //Execute interface function
   *ret = (_Bool)servo_dc_move_modifier_validate(*modifier_data, *count);

   //Serialize all possible return data
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_move_modifier_data_t_ptr(ctx->yajl_gen, "modifier_data", modifier_data);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "count", count);
}

static void _execute_client_servo_dc_move_metrics_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_move_metrics_t *ret = (servo_dc_move_metrics_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_move_metrics_t));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (servo_dc_move_metrics_t)servo_dc_move_metrics_get(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_move_metrics_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_move_dir_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_move_dir_t *ret = (servo_dc_move_dir_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_move_dir_t));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (servo_dc_move_dir_t)servo_dc_move_dir_get(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_move_dir_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_position_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (int32_t)servo_dc_position_get(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_position_get_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   float *ret = (float*)cmd_ifc_alloc(ctx, sizeof(float));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (float)servo_dc_position_get_client(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_float(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_position_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   int32_t* position = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_int32_t(ctx, yajl_args, "position", position);

   //Execute interface function
   (void)servo_dc_position_set(*servo_name, *position);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "position", position);
}

static void _execute_client_servo_dc_position_set_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   float* position = (float*)cmd_ifc_alloc(ctx, sizeof(float));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_float(ctx, yajl_args, "position", position);

   //Execute interface function
   (void)servo_dc_position_set_client(*servo_name, *position);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_float(ctx->yajl_gen, "position", position);
}

static void _execute_client_servo_dc_target_get_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   float *ret = (float*)cmd_ifc_alloc(ctx, sizeof(float));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (float)servo_dc_target_get_client(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_float(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_units_client_to_native(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   float* pos_client = (float*)cmd_ifc_alloc(ctx, sizeof(float));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_float(ctx, yajl_args, "pos_client", pos_client);

   //Execute interface function
   *ret = (int32_t)servo_dc_units_client_to_native(*servo_name, *pos_client);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_float(ctx->yajl_gen, "pos_client", pos_client);
}

static void _execute_client_servo_dc_units_native_to_client(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   float *ret = (float*)cmd_ifc_alloc(ctx, sizeof(float));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   int32_t* pos_native = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_int32_t(ctx, yajl_args, "pos_native", pos_native);

   //Execute interface function
   *ret = (float)servo_dc_units_native_to_client(*servo_name, *pos_native);

   //Serialize all possible return data
   cmd_ifc_serialize_float(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "pos_native", pos_native);
}

static void _execute_client_servo_dc_name_str_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   char * *ret = (char **)cmd_ifc_alloc(ctx, sizeof(char *));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (char *)servo_dc_name_str_get(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_char_ptr(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_backlash_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   int16_t* backlash_value = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));
   _Bool* flush = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_int16_t(ctx, yajl_args, "backlash_value", backlash_value);
   cmd_ifc_deserialize__Bool(ctx, yajl_args, "flush", flush);

   //Execute interface function
   (void)servo_dc_backlash_set(*servo_name, *backlash_value, *flush);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "backlash_value", backlash_value);
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "flush", flush);
}

static void _execute_client_servo_dc_trace_enable(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   _Bool* enable = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize__Bool(ctx, yajl_args, "enable", enable);

   //Execute interface function
   (void)servo_dc_trace_enable(*servo_name, *enable);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "enable", enable);
}

static void _execute_client_unload_initiate(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   uint8_t *ret = (uint8_t*)cmd_ifc_alloc(ctx, sizeof(uint8_t));

   //Execute interface function
   *ret = (uint8_t)unload_initiate();

   //Serialize all possible return data
   cmd_ifc_serialize_uint8_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_load_initiate(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   uint8_t *ret = (uint8_t*)cmd_ifc_alloc(ctx, sizeof(uint8_t));

   //Execute interface function
   *ret = (uint8_t)load_initiate();

   //Serialize all possible return data
   cmd_ifc_serialize_uint8_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_Enter_dfu_mode(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Execute interface function
   (void)Enter_dfu_mode();
}

static void _execute_client_ui_led(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   ui_led_t* led = (ui_led_t*)cmd_ifc_alloc(ctx, sizeof(ui_led_t));
   int16_t* on_count = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));
   int16_t* off_count = (int16_t*)cmd_ifc_alloc(ctx, sizeof(int16_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_ui_led_t(ctx, yajl_args, "led", led);
   cmd_ifc_deserialize_int16_t(ctx, yajl_args, "on_count", on_count);
   cmd_ifc_deserialize_int16_t(ctx, yajl_args, "off_count", off_count);

   //Execute interface function
   (void)ui_led(*led, *on_count, *off_count);

   //Serialize all possible return data
   cmd_ifc_serialize_ui_led_t(ctx->yajl_gen, "led", led);
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "on_count", on_count);
   cmd_ifc_serialize_int16_t(ctx->yajl_gen, "off_count", off_count);
}

static void _execute_client_sd_mmc_write(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   uint32_t* offset = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));
   uint8_t ** buf = (uint8_t **)cmd_ifc_alloc(ctx, sizeof(uint8_t *));
   uint32_t* length = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "offset", offset);
   cmd_ifc_deserialize_uint8_t_ptr(ctx, yajl_args, "buf", buf);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "length", length);

   //Execute interface function
   *ret = (int32_t)sd_mmc_write(*offset, *buf, *length);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "offset", offset);
   cmd_ifc_serialize_uint8_t_ptr(ctx->yajl_gen, "buf", buf);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "length", length);
}

static void _execute_client_sd_mmc_write_byte(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   write_byte_return_t *ret = (write_byte_return_t*)cmd_ifc_alloc(ctx, sizeof(write_byte_return_t));
   uint32_t* offset = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));
   uint8_t* write_buf = (uint8_t*)cmd_ifc_alloc(ctx, sizeof(uint8_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "offset", offset);
   cmd_ifc_deserialize_uint8_t(ctx, yajl_args, "write_buf", write_buf);

   //Execute interface function
   *ret = (write_byte_return_t)sd_mmc_write_byte(*offset, *write_buf);

   //Serialize all possible return data
   cmd_ifc_serialize_write_byte_return_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "offset", offset);
   cmd_ifc_serialize_uint8_t(ctx->yajl_gen, "write_buf", write_buf);
}

static void _execute_client_sd_mmc_read_byte(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   read_byte_return_t *ret = (read_byte_return_t*)cmd_ifc_alloc(ctx, sizeof(read_byte_return_t));
   uint32_t* offset = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "offset", offset);

   //Execute interface function
   *ret = (read_byte_return_t)sd_mmc_read_byte(*offset);

   //Serialize all possible return data
   cmd_ifc_serialize_read_byte_return_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "offset", offset);
}

static void _execute_client_sd_mmc_read(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   uint32_t* offset = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));
   uint8_t ** read_buf = (uint8_t **)cmd_ifc_alloc(ctx, sizeof(uint8_t *));
   uint32_t* length = (uint32_t*)cmd_ifc_alloc(ctx, sizeof(uint32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "offset", offset);
   cmd_ifc_deserialize_uint8_t_ptr(ctx, yajl_args, "read_buf", read_buf);
   cmd_ifc_deserialize_uint32_t(ctx, yajl_args, "length", length);

   //Execute interface function
   *ret = (int32_t)sd_mmc_read(*offset, *read_buf, *length);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "offset", offset);
   cmd_ifc_serialize_uint8_t_ptr(ctx->yajl_gen, "read_buf", read_buf);
   cmd_ifc_serialize_uint32_t(ctx->yajl_gen, "length", length);
}

static void _execute_client_sd_mmc_get_storage_info(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   storage_info_t *ret = (storage_info_t*)cmd_ifc_alloc(ctx, sizeof(storage_info_t));

   //Execute interface function
   *ret = (storage_info_t)sd_mmc_get_storage_info();

   //Serialize all possible return data
   cmd_ifc_serialize_storage_info_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_hbridge_duty_set(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   hbridge_name_t* hbridge = (hbridge_name_t*)cmd_ifc_alloc(ctx, sizeof(hbridge_name_t));
   int32_t* duty = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_hbridge_name_t(ctx, yajl_args, "hbridge", hbridge);
   cmd_ifc_deserialize_int32_t(ctx, yajl_args, "duty", duty);

   //Execute interface function
   (void)hbridge_duty_set(*hbridge, *duty);

   //Serialize all possible return data
   cmd_ifc_serialize_hbridge_name_t(ctx->yajl_gen, "hbridge", hbridge);
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "duty", duty);
}

static void _execute_client_wifi_client_scan_refresh(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);

   //Execute interface function
   *ret = (int32_t)wifi_client_scan_refresh(*interface_t);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
}

static void _execute_client_wifi_client_scan_get(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   wifi_scan_network_t *ret = (wifi_scan_network_t*)cmd_ifc_alloc(ctx, sizeof(wifi_scan_network_t));
   wifi_interface_t* interface_t = (wifi_interface_t*)cmd_ifc_alloc(ctx, sizeof(wifi_interface_t));
   uint8_t* index = (uint8_t*)cmd_ifc_alloc(ctx, sizeof(uint8_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_wifi_interface_t(ctx, yajl_args, "interface_t", interface_t);
   cmd_ifc_deserialize_uint8_t(ctx, yajl_args, "index", index);

   //Execute interface function
   *ret = (wifi_scan_network_t)wifi_client_scan_get(*interface_t, *index);

   //Serialize all possible return data
   cmd_ifc_serialize_wifi_scan_network_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_wifi_interface_t(ctx->yajl_gen, "interface_t", interface_t);
   cmd_ifc_serialize_uint8_t(ctx->yajl_gen, "index", index);
}

static void _execute_client_jm_disable_network_tasks(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   uint8_t *ret = (uint8_t*)cmd_ifc_alloc(ctx, sizeof(uint8_t));

   //Execute interface function
   *ret = (uint8_t)jm_disable_network_tasks();

   //Serialize all possible return data
   cmd_ifc_serialize_uint8_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_jm_enable_network_tasks(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Execute interface function
   (void)jm_enable_network_tasks();
}

static void _execute_client_jm_are_network_tasks_enabled(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   _Bool *ret = (_Bool*)cmd_ifc_alloc(ctx, sizeof(_Bool));

   //Execute interface function
   *ret = (_Bool)jm_are_network_tasks_enabled();

   //Serialize all possible return data
   cmd_ifc_serialize__Bool(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_check_store_connection(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Create argument memory
   uint8_t *ret = (uint8_t*)cmd_ifc_alloc(ctx, sizeof(uint8_t));

   //Execute interface function
   *ret = (uint8_t)check_store_connection();

   //Serialize all possible return data
   cmd_ifc_serialize_uint8_t(ctx->yajl_gen, "__return__", ret);
}

static void _execute_client_Reset_printer(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   //Execute interface function
   (void)Reset_printer();
}

static void _execute_client_servo_dc_position_get_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   double *ret = (double*)cmd_ifc_alloc(ctx, sizeof(double));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (double)servo_dc_position_get_client_d(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_double(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_position_set_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   double* position = (double*)cmd_ifc_alloc(ctx, sizeof(double));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_double(ctx, yajl_args, "position", position);

   //Execute interface function
   (void)servo_dc_position_set_client_d(*servo_name, *position);

   //Serialize all possible return data
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_double(ctx->yajl_gen, "position", position);
}

static void _execute_client_servo_dc_target_get_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   double *ret = (double*)cmd_ifc_alloc(ctx, sizeof(double));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);

   //Execute interface function
   *ret = (double)servo_dc_target_get_client_d(*servo_name);

   //Serialize all possible return data
   cmd_ifc_serialize_double(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
}

static void _execute_client_servo_dc_units_client_to_native_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   int32_t *ret = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   double* pos_client = (double*)cmd_ifc_alloc(ctx, sizeof(double));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_double(ctx, yajl_args, "pos_client", pos_client);

   //Execute interface function
   *ret = (int32_t)servo_dc_units_client_to_native_d(*servo_name, *pos_client);

   //Serialize all possible return data
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_double(ctx->yajl_gen, "pos_client", pos_client);
}

static void _execute_client_servo_dc_units_native_to_client_d(cmd_ifc_ctx_t* ctx, yajl_val yajl_command)
{
   yajl_val yajl_args = 0;

   //Create argument memory
   double *ret = (double*)cmd_ifc_alloc(ctx, sizeof(double));
   servo_dc_name_t* servo_name = (servo_dc_name_t*)cmd_ifc_alloc(ctx, sizeof(servo_dc_name_t));
   int32_t* pos_native = (int32_t*)cmd_ifc_alloc(ctx, sizeof(int32_t));

   //De-serialize argument JSON and populate C arguments
   yajl_args = yajl_file_tree_get(yajl_command, (const char*[]){"args", NULL}, yajl_t_object);
   assert(yajl_args);
   assert(yajl_args->u.object.len > 0);
   cmd_ifc_deserialize_servo_dc_name_t(ctx, yajl_args, "servo_name", servo_name);
   cmd_ifc_deserialize_int32_t(ctx, yajl_args, "pos_native", pos_native);

   //Execute interface function
   *ret = (double)servo_dc_units_native_to_client_d(*servo_name, *pos_native);

   //Serialize all possible return data
   cmd_ifc_serialize_double(ctx->yajl_gen, "__return__", ret);
   cmd_ifc_serialize_servo_dc_name_t(ctx->yajl_gen, "servo_name", servo_name);
   cmd_ifc_serialize_int32_t(ctx->yajl_gen, "pos_native", pos_native);
}
