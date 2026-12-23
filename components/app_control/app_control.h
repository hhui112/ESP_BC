/*
 * @Author: fzh fzh@keeson.com
 * @Date: 2022-06-18 09:19:43
 * @LastEditors: fzh fzh@keeson.com
 * @LastEditTime: 2026-11-20 15:23:00
 * @FilePath: /smart-air-bed-board-program/components/app_control/app_control.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/*
 *                        _oo0oo_
 *                       o8888888o
 *                       88" . "88
 *                       (| -_- |)
 *                       0\  =  /0
 *                     ___/`---'\___
 *                   .' \\|     |// '.
 *                  / \\|||  :  |||// \
 *                 / _||||| -:- |||||- \
 *                |   | \\\  - /// |   |
 *                | \_|  ''\---/''  |_/ |
 *                \  .-\__  '-'  ___/-. /
 *              ___'. .'  /--.--\  `. .'___
 *           ."" '<  `.___\_<|>_/___.' >' "".
 *          | | :  `- \`.;`\ _ /`;.`/ - ` : | |
 *          \  \ `_.   \_ __\ /__ _/   .-` /  /
 *      =====`-.____`.___ \_____/___.-`___.-'=====
 *                        `=---='
 * 
 * 
 *      ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
 * 
 *            佛祖保佑     永不宕机     永无BUG
 */

/*
 * @Author: fzh fzh@keeson.com
 * @Date: 2022-06-18 09:19:43
 * @LastEditors: fzh fzh@keeson.com
 * @LastEditTime: 2026-11-20 15:23:00
 * @FilePath: /smart-air-bed-board-program/components/app_control/app_control.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef APP_CONTROL_H_
#define APP_CONTROL_H_
#include <stdio.h>
#include <stdlib.h>
#include "esp_err.h"
#include "common.h"
#include "su2_link.h"

void app_control_server(void);
uint16_t crc16_compute(uint8_t const *p_data, uint32_t size);
uint8_t get_sleep_up_flag(void);
void set_sleep_up_flag(uint8_t data);
void set_ota_now_flag(uint8_t data);
uint8_t get_ota_now_flag(void);
/* 创建 OTA 任务前删掉报告、实时和气囊等业务任务，把栈还给内部 RAM。调用后成功或失败都要重启。 */
void ota_release_business_tasks(void);
void set_report_cli(uint8_t data1,uint8_t data2);
void set_cli_report_name(char* data,char len);
/* 报告名必须是一行「序号 + YYYY-MM-DD HH:MM:SS + 编号」。含换行或分隔符错位时返回 false */
bool report_name_ok(const char *name);
uint8_t get_devic_id_flag(void);
void sensor_reboot_config(void);
const char *get_sensor_version(void);
void set_sensor_version(const char *ver);
/** 云端下载完成后，经 UART port4 刷写 SU2（set mode 3 → 清盘/分包/结束） */
esp_err_t sensor_ota_flash(const uint8_t *fw, size_t fw_len);
void set_mode_flag_config(uint8_t data);
uint8_t get_mode_flag_config(void);
int mqtt_ble_data_parser_cb(uint8_t *data);
#endif
