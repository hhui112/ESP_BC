/*
 * @Author: fzh fzh@keeson.com
 * @Date: 2022-06-17 18:19:35
 * @LastEditors: fzh fzh@keeson.com
 * @LastEditTime: 2026-11-30 08:50:00
 * @FilePath: /smart-air-bed-board-program/components/app_control/app_control.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "app_control.h"
#include "common.h"
#include <stdio.h>
#include <stdlib.h>
#include "cJSON.h"
#include "use_wifi.h"
#include "esp_spi_flash.h"
#include "nvs_flash.h"
#include <string.h>
#include "esp_wifi.h"
#include "esp_gatts_api.h"
#include "esp_log.h"
#include "sntp.h"
#include <time.h>
#include "use_uart.h"
#include "driver/uart.h"
#include "qs_protobuf.h"
#include "mqtt_client.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "use_mfp.h"
#include "use_ota.h"
#include "lcd_panel.h"

// ==================== 调试配置开关 ====================
// 量产时将下面的宏改为 0，调试时改为 1
/* 数据打印和任务统计合成一个任务，少占一份任务栈；量产关闭 */
#define ENABLE_DEBUG_MONITOR    1   // 1=调试显示+任务统计  0=关闭（量产）
#define ENABLE_MFP_DETAIL_LOG   0   // 1=启用MFP详细日志  0=仅错误日志（量产）
// ======================================================

static const char *TAG = "control";
extern device_info_t *device_info;
extern esp_mqtt_client_handle_t client;
extern char user_5s_data_publish_topic[64];
extern char user_60s_data_publish_topic[64];
extern char user_sa_data_publish_topic[64];
extern char user_sleep_data_publish_topic[64];
extern char mc_cli_data_publish_topic[64];

extern qs_pb_msg_sensor_1min_info *user_60s_sensor_info;
extern qs_pb_msg_sensor_5sec_info *user_5s_sensor_info;
time_t now;
static uint16_t human_year;
static uint8_t human_mon;
struct tm ti;
bool get_5s_flag = false;

char json_report_name[32] = {0};

static char device_version[32] = {0}, set_rtc_flag = 0, devic_id_flag = 0;   /* 传感器 reboot 后清零，重新 set addr / rtc */
static char sleep_up_flag = 0,ota_now_flag = 0,sensor_upgrade_flag = 0;//sleep_up睡眠报告上传进行中、esp32固件升级、SU2 传感器升级标志
static uint8_t set_mode_flag = 2;   // xinzeng:set_mode_flag 强制生成报告
static char report_cli_data[2]={0},cli_report_name[32]={0};
static snore_parameters_t snore_parameters_demo = {0};    //打鼾干预延时流程参数
static uint32_t snore_blocked_until_s = 0;                //闹钟指令后 120s 内禁止打鼾干预（开机秒数）

#define ECHO_TEST_TXD (19)
#define ECHO_TEST_RXD (25)
#define ECHO_TEST_RTS (UART_PIN_NO_CHANGE)
#define ECHO_TEST_CTS (UART_PIN_NO_CHANGE)

#define ECHO_UART_PORT_NUM      (2)
#define ECHO_TASK_STACK_SIZE    (4096)

#define BUF_SIZE (512)

/* MFP(UART2) 事件接收：1=每次 UART_DATA 打印 read 长度（流量大，默认 0） */
#define DEBUG_MFP_UART_RX_LOG   0

static QueueHandle_t uart2_queue;

union SyncCommunicationData_t g_Sync_TX;
union SyncCommunicationData_t g_Sync_RX;
g_system_flag_t g_system_flag;

// MFP解析缓冲区 - 独立于接收缓冲区,避免数据被清零
static uint8_t g_MFP_Parsed_Frame[256];      // 存储最近一次完整解析的帧
static uint16_t g_MFP_Parsed_Len = 0;        // 已解析帧的长度
static SemaphoreHandle_t g_MFP_Parsed_Mutex = NULL;  // 线程安全保护

void set_cli_report_name(char* data,char len)
{
    size_t n = ((uint8_t)len < sizeof(cli_report_name)) ? (uint8_t)len : sizeof(cli_report_name) - 1;

    memset(cli_report_name, 0, sizeof(cli_report_name));
    memcpy(cli_report_name, data, n);
}

/* 目的：调用方能知道这条 JSON 有没有交给已连接的 MQTT。
   QoS 0 成功时返回 0；返回 -1 或当前未连接则一个字节都不会进云端。
   未连接时 IDF 4.4.8 对 QoS 0 仍可能返回 0，所以发完再看一次连接标志。 */
static bool mqtt_publish_json(const char *topic, const char *json)
{
    int msg_id;

    if (!get_mqtt_status() || client == NULL || topic == NULL || json == NULL) {
        return false;
    }
    msg_id = esp_mqtt_client_publish(client, topic, json, strlen(json), 0, 0);
    return msg_id >= 0 && get_mqtt_status();
}

static void ble_send_json(const char *json)
{
    if (get_ble_status()) {
                esp_ble_gatts_send_indicate(device_info->ble->gatts_if,
                                            device_info->ble->conn_id,
                                            device_info->ble->handle,
                                    strlen(json), (uint8_t *)json, false);
    }
}

/* BLE type 3：配网，收到 ssid/passwd 后重启 WiFi */
static void ble_set_wifi(cJSON *cmd)
{
    cJSON *ssid = cJSON_GetObjectItem(cmd, "ssid");
    cJSON *passwd = cJSON_GetObjectItem(cmd, "passwd");

    if (!cJSON_IsString(ssid) || !cJSON_IsString(passwd)) {
        return;
    }
    strlcpy(device_info->wifi.one_key_config.ssid, ssid->valuestring, sizeof(device_info->wifi.one_key_config.ssid));
    strlcpy(device_info->wifi.one_key_config.passwd, passwd->valuestring, sizeof(device_info->wifi.one_key_config.passwd));
    /* 握手中 mqtt 标志仍是 0。客户端已经在跑也要先停，避免拆 Wi-Fi 时把这次连接报成失败。
       stop 会等到当前这次连接尝试结束，蓝牙任务最多堵住约 10 秒。 */
    if (client != NULL) {
        use_wifi_begin_prov_mqtt_silent();
        esp_err_t stop_err = esp_mqtt_client_stop(client);
        if (stop_err != ESP_OK && stop_err != ESP_FAIL) {
            ESP_LOGW(TAG, "配网停止 MQTT: %s", esp_err_to_name(stop_err));
        }
                set_mqtt_status(0);
            }
    if (get_wifi_status()) {
                ESP_ERROR_CHECK(esp_wifi_disconnect());
            }
            set_wifi_status(WIFI_STATUS_WAITING);
    memset(wifi_config.sta.ssid, 0, sizeof(wifi_config.sta.ssid));
    memset(wifi_config.sta.password, 0, sizeof(wifi_config.sta.password));
            strncpy((char *)wifi_config.sta.ssid, device_info->wifi.one_key_config.ssid, sizeof(wifi_config.sta.ssid) - 1);
            strncpy((char *)wifi_config.sta.password, device_info->wifi.one_key_config.passwd, sizeof(wifi_config.sta.password) - 1);
    printf("ble set ssid = %s, passwd = %s\n", wifi_config.sta.ssid, wifi_config.sta.password);
            ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

            set_one_key_config_wifi_status(1);          // 参数已设置完成后再标记改变
            ESP_ERROR_CHECK(esp_wifi_stop());           // 停 WiFi 前，确保 config 数据已更新
            s_retry_num = 0;
    ESP_ERROR_CHECK(esp_wifi_start());
}

/* BLE type 12：十六进制字符串床控命令，转二进制后走 MQTT/BLE 公共解析 */
static void ble_bed_cmd(const char *hex)
        {
            uint8_t cmd_bin[64] = {0}; 
            int cmd_len = 0;

    while (hex[0] && hex[1] && cmd_len < (int)sizeof(cmd_bin)) {
        char byte_str[3] = { hex[0], hex[1], '\0' };
                cmd_bin[cmd_len++] = (uint8_t)strtol(byte_str, NULL, 16);
        hex += 2;
    }
    if (cmd_len > 0 && cmd_bin[0] == 0xAA) {
                mqtt_ble_data_parser_cb(cmd_bin);
    } else {
                printf("head error\n");
            }
        }

static void ble_handle_json(cJSON *root)
{
    cJSON *id = cJSON_GetObjectItem(root, "id");
    cJSON *type = cJSON_GetObjectItem(root, "type");
    cJSON *cmd = cJSON_GetObjectItem(root, "cmd");
    char json[256];

    if (!cJSON_IsString(id) || strcmp(id->valuestring, device_info->id) != 0 || !cJSON_IsNumber(type)) {
        return;
    }
    switch (type->valueint) {
    case 3:
        if (cmd != NULL) {
            ble_set_wifi(cmd);
        }
        break;
    case 4:
        if (cJSON_IsString(cmd) && strcmp(cmd->valuestring, "sensorVersion") == 0) {
            snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":4,\"version\":\"%s\"}",
                     device_info->id, device_info->utc.time_stamp, device_version);
            printf("sensorVersion = %s\n", json);
            ble_send_json(json);
        }
                break;
    case 12:
        if (cJSON_IsString(cmd)) {
            ble_bed_cmd(cmd->valuestring);
        }
                break;
    case 18:    /* 查询板端 + SU2 固件版本 */
        snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":18,\"esp\":\"%s\",\"su2\":\"%s\"}",
                 device_info->id, device_info->utc.time_stamp,
                 device_info->ota.running_version[0] ? device_info->ota.running_version : INIT_VERSION,
                 device_version);
        printf("fwVersion = %s\n", json);
        ble_send_json(json);
                break;
            default:
                break;
            }
}

//蓝牙数据解析
int ble_data_parser_cb(uint8_t *data)
{
    cJSON *root = cJSON_Parse((char *)data);

    if (root != NULL) {
        ble_handle_json(root);
        cJSON_Delete(root);
    }
    return 0;
}

/* 配网过程状态通过 BLE 回给 APP */
void one_key_config_wifi_task(void *pv)
{
    static const char *const state_name[] = {
        [wifi_ok] = "wifiOk", [wifi_fail] = "wifiFail", [mqtt_ok] = "mqttOk", [mqtt_fail] = "mqttFail",
    };
    uint8_t evt;
    char json[100];

    while (1) {
        if (xQueueReceive(device_info->wifi.one_key_config.xQueue, &evt, portMAX_DELAY) != pdTRUE
            || evt >= sizeof(state_name) / sizeof(state_name[0]) || state_name[evt] == NULL) {
                continue;
            }
        snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":3,\"state\":\"%s\"}",
                 device_info->id, device_info->utc.time_stamp, state_name[evt]);
        printf("%s\n", json);
        ble_send_json(json);
    }
}

void ble_data_parser_task(void *pv)
{
    while (1)
    {   
        if (xQueueReceive(device_info->ble->xQueue, device_info->ble->data_rec.value, portMAX_DELAY))
        {
            // printf("ble:%s\n",device_info->ble->data_rec.value);
            ble_data_parser_cb(device_info->ble->data_rec.value);
        }
    }
    vTaskDelete(NULL);
}

uint16_t crc16_compute(uint8_t const *p_data, uint32_t size)
{
	uint16_t crc = 0xFFFF;
	for (uint32_t i = 0; i < size; i++)
	{
		crc = (uint8_t)(crc >> 8) | (crc << 8);
		crc ^= p_data[i];
		crc ^= (uint8_t)(crc & 0xFF) >> 4;
		crc ^= (crc << 8) << 4;
		crc ^= ((crc & 0xFF) << 4) << 1;
	}
	return crc;
}

#define REPORT_PACKET_LEN       200     /* 每包采样点数 */
#define REPORT_JSON_MAX         1200    /* 200 个 0~255 数值 + 包头 */

/* 原始序列按 200 点分包上报，最后一包可能不足 200。有一包没发出去就返回 false */
static bool report_to_aliyun(uint8_t type, const uint8_t *value, uint16_t len, const char *report_name)
{
    uint16_t packet_num = (len + REPORT_PACKET_LEN - 1) / REPORT_PACKET_LEN;
    char *json = malloc(REPORT_JSON_MAX);
    bool ok = true;

    if (json == NULL) {
        printf("report_to_aliyun: malloc fail\n");
        return false;
    }
    printf("report_to_aliyun type=0x%02x len=%u packets=%u\n", type, len, packet_num);
    for (uint16_t i = 0; i < packet_num; i++) {
        uint16_t off = i * REPORT_PACKET_LEN;
        uint16_t n = (len - off < REPORT_PACKET_LEN) ? (len - off) : REPORT_PACKET_LEN;
        cJSON *root = cJSON_CreateObject();
        cJSON *data;
        cJSON *values;

        cJSON_AddStringToObject(root, "id", device_info->id);
        cJSON_AddNumberToObject(root, "ts", device_info->utc.time_stamp);
        cJSON_AddNumberToObject(root, "type", type);
        cJSON_AddStringToObject(root, "report", report_name);
        data = cJSON_AddObjectToObject(root, "data");
        cJSON_AddNumberToObject(data, "len", len);
        cJSON_AddNumberToObject(data, "allPacket", packet_num);
        cJSON_AddNumberToObject(data, "packet", i);
        cJSON_AddNumberToObject(data, "packetLen", n);
        values = cJSON_AddArrayToObject(data, "value");
        for (uint16_t j = 0; j < n; j++) {
            cJSON_AddItemToArray(values, cJSON_CreateNumber(value[off + j]));
        }
        if (cJSON_PrintPreallocated(root, json, REPORT_JSON_MAX, false)) {
            if (!mqtt_publish_json(user_sleep_data_publish_topic, json)) {
                ok = false;
            }
        } else {
            printf("report_to_aliyun: json too long, packet=%u\n", i);
            ok = false;
        }
        cJSON_Delete(root);
    }
    free(json);
    return ok;
}

/* ---------- 睡眠报告上报队列：串口任务只入队，report_up_task 负责组包和 MQTT ---------- */
#define REPORT_UP_QUEUE_LEN     16
#define REPORT_TYPE_SUMMARY     0x05    /* data 是已拼好的 JSON 字符串 */

typedef struct {
    uint8_t  type;          /* 0x05 综合 JSON；0x06~0x0c 原始序列 */
    uint16_t len;
    uint8_t *data;          /* malloc，report_up_task 用完释放 */
    char     report[32];    /* 入队时的报告名，避免补传下一份时被覆盖 */
} report_up_job_t;

static QueueHandle_t s_report_up_queue = NULL;
static TaskHandle_t  s_report_up_task  = NULL;
static TaskHandle_t  s_realtime_up_task = NULL;

static bool report_up_enqueue(uint8_t type, const uint8_t *data, uint16_t len)
{
    report_up_job_t job = { .type = type, .len = len };

    if (s_report_up_queue == NULL || data == NULL || len == 0) {
        return false;
    }
    job.data = malloc(len + 1);
    if (job.data == NULL) {
        printf("report_up: malloc fail type=%u len=%u\n", type, len);
        return false;
    }
    memcpy(job.data, data, len);
    job.data[len] = '\0';
    strlcpy(job.report, json_report_name, sizeof(job.report));
    if (xQueueSend(s_report_up_queue, &job, 0) != pdTRUE) {
        printf("report_up: queue full, drop type=%u\n", type);
        free(job.data);
        return false;
    }
    return true;
}

#define REPORT_TYPE_LAST        0x0c    /* 完整报告的最后一段 */

static volatile bool s_report_up_busy = false;      /* report_up_task 正在处理一段 */
static volatile bool s_report_last_done = false;    /* 当前报告的最后一段已上报 */
static volatile bool s_report_pub_fail = false;     /* 本份报告有分包没进 MQTT */

static void report_up_task(void *pv)
{
    report_up_job_t job;

    while (1) {
        if (xQueueReceive(s_report_up_queue, &job, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        s_report_up_busy = true;
        if (job.type == REPORT_TYPE_SUMMARY) {
            if (!mqtt_publish_json(user_sleep_data_publish_topic, (const char *)job.data)) {
                s_report_pub_fail = true;
            }
        } else if (!report_to_aliyun(job.type, job.data, job.len, job.report)) {
            s_report_pub_fail = true;
        }
        /* 只认当前报告的最后一段，上一份超时后迟到的 0x0c 不算 */
        if (job.type == REPORT_TYPE_LAST && strcmp(job.report, json_report_name) == 0) {
            s_report_last_done = true;
        }
        free(job.data);
        s_report_up_busy = false;
    }
}

static bool report_upload_idle(void)
{
    return uxQueueMessagesWaiting(s_report_up_queue) == 0 && !s_report_up_busy;
}

/* 5s / 60s 数据解析完成后通知 realtime_up_task */
#define REALTIME_EVT_5S         (1UL << 0)
#define REALTIME_EVT_60S        (1UL << 1)

static void realtime_up_notify(uint32_t evt)
{
    if (s_realtime_up_task != NULL) {
        xTaskNotify(s_realtime_up_task, evt, eSetBits);
    }
}
/* 传感器主动推送的 CLI（list updata / hello 等），只打印 */
static void sensor_cli_parse(uint8_t *value, uint16_t len)
{
    qs_pb_msg_cli_command *msg = calloc(1, sizeof(*msg));

    if (msg == NULL) {
        return;
    }
    if (qs_pb_cli_command_decode((char *)value, len, msg) == QS_SUCCESS) {
        printf("sensor cli push: %s\n", msg->command);
    }
    free(msg);
}

/* 0x05 综合报告：转成 JSON 入队 */
static void sleep_summary_parse(uint8_t *value, uint16_t len)
{
    qs_pb_msg_sleep_cycle_repo *m = calloc(1, sizeof(*m));
    char json[1024];

    if (m == NULL) {
        return;
    }
    if (qs_pb_sleep_cycle_repo_decode((char *)value, len, m) == QS_SUCCESS) {
        lcd_panel_set_sleep_score((m->sleep_quality > 100) ? 100 : (uint8_t)m->sleep_quality);
        snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":5,\"report\":\"%s\",\"data\":{\"calResult\":%d,\"startTime\":%d,\"totalSleepTime\":%d,\"sleepEfficiency\":%d,\"sleepQuality\":%d,\"turnoverTimes\":%d,\"sleepLatency\":%d,\"offBedTimes\":%d,\"cRSD\":%d,\"slop1\":%d,\"slop2\":%d,\"osaTimes\":%d,\"avgSA\":%d,\"maxSA\":%d}}",
                 device_info->id, device_info->utc.time_stamp, json_report_name,
                 m->cal_result, m->start_time, m->total_sleep_time, m->sleep_efficiency,
                 m->sleep_quality, m->turnover_times, m->sleep_latency, m->off_bed_times,
                 m->cRSD, m->slop1, m->slop2, m->oSA_times, m->Ave_SA_time, m->Longest_SA_time);
        if (!report_up_enqueue(REPORT_TYPE_SUMMARY, (uint8_t *)json, strlen(json))) {
            s_report_pub_fail = true;
        }
    }
    free(m);
}

/* 0x06~0x0c 线格式相同（deviceID/timestamp/data/data_len），统一按 state_raw_data 解 */
static void report_raw_parse(uint8_t type, uint8_t *value, uint16_t len)
{
    qs_pb_msg_state_raw_data *raw = calloc(1, sizeof(*raw));

    if (raw == NULL) {
        return;
    }
    if (qs_pb_state_raw_data_decode((char *)value, len, raw) == QS_SUCCESS
        && raw->data_len > 0 && raw->data_len <= (int32_t)sizeof(raw->data)) {
        printf("report type=0x%02x len=%d\n", type, raw->data_len);
        if (!report_up_enqueue(type, raw->data, (uint16_t)raw->data_len)) {
            s_report_pub_fail = true;
        }
    }
    free(raw);
}

static void realtime_5s_parse(uint8_t *value, uint16_t len)
{
    qs_pb_msg_sensor_5sec_info *m = calloc(1, sizeof(*m));

    if (m == NULL) {
        return;
    }
    if (qs_pb_sensor_5sec_info_decode((char *)value, len, m) == QS_SUCCESS) {
        get_5s_flag = true;
        memcpy(user_5s_sensor_info, m, sizeof(*m));
        realtime_up_notify(REALTIME_EVT_5S);
    }
    free(m);
}

static void realtime_60s_parse(uint8_t *value, uint16_t len)
{
    qs_pb_msg_sensor_1min_info *m = calloc(1, sizeof(*m));
    // printf("60s get: %s\n", (char *)value);
    if (m == NULL) {
        return;
    }
    if (qs_pb_sensor_1min_info_decode((char *)value, len, m) == QS_SUCCESS) {
        memcpy(user_60s_sensor_info, m, sizeof(*m));
        realtime_up_notify(REALTIME_EVT_60S);
    }
    free(m);
}

/* 0x0f 呼吸暂停事件：量小，直接发 */
static void sleep_apnea_parse(uint8_t *value, uint16_t len)
{
    qs_pb_msg_sleep_apnea_info *m = calloc(1, sizeof(*m));
    char json[128];

    if (m == NULL) {
        return;
    }
    if (qs_pb_sleep_apnea_info_decode((char *)value, len, m) == QS_SUCCESS) {
        snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":15,\"data\":{\"status_flag\":%d}}",
                 device_info->id, device_info->utc.time_stamp, m->status_flag);
        printf("sleep apnea: %s\n", json);
        mqtt_publish_json(user_sa_data_publish_topic, json);
        ble_send_json(json);
    }
    free(m);
}

/* su2_link 接收任务回调：按 topic 分发 */
static void single_cmd_parse(uint8_t *value, uint16_t len, uint8_t type)
{
    switch (type) {
    case 0x04: sensor_cli_parse(value, len); break;
    case 0x05: sleep_summary_parse(value, len); break;
    case 0x06: case 0x07: case 0x08: case 0x09: case 0x0a: case 0x0b: case 0x0c:
        report_raw_parse(type, value, len);
        break;
    case 0x0d: realtime_5s_parse(value, len); break;
    case 0x0e: realtime_60s_parse(value, len); break;
    case 0x0f: sleep_apnea_parse(value, len); break;
    default: break;
    }
}

/* 学到设备号后发 set addr 3 / set mode 4，完成后 utc_get_task 再发 set rtc / version */
static void sensor_link_init_poll(void)
{
    char rsp[64];

    if (devic_id_flag || su2_link_device_id()[0] == '\0') {
        return;
    }
    printf("sensor init, device_id=%s\n", su2_link_device_id());
    su2_cli_exec("set addr 3", rsp, sizeof(rsp), 1000);
    printf("set addr 3 = %s\n", rsp);
    su2_cli_exec("set mode 4", rsp, sizeof(rsp), 1000);
    printf("set mode 4 = %s\n", rsp);
                        devic_id_flag = 1;
}

void snoring_detection_func(void)
{
    uint8_t count_in_block = 0;

    /* 默认关闭。未由云端打开时不判定、不抬床，避免误触发 */
    if (device_info->snore->enable == 0) {
        device_info->snore->snore_state.triggered_flag = false;
        return;
    }
    
    // 统计当前5秒数据中，体动值为4的次数
    for (int i = 0; i < 5; i++) {
        if (user_5s_sensor_info->status[i] == 4) {
            count_in_block++;
        }
    }

    // 如果5秒内体动值为4的次数大于等于4，则认为本次数据块为打鼾包，记为1；否则为0
    uint8_t block_value = (count_in_block >= device_info->snore->snore_parameters.threshold_5s) ? 1 : 0;
    
    // 更新循环缓冲区：记录本次5秒数据块的打鼾状态
    // printf("block_index : %d, block_value : %d\n", device_info->snore->snore_state.block_index, block_value);
    device_info->snore->snore_state.snoring_block[device_info->snore->snore_state.block_index] = block_value;
    device_info->snore->snore_state.block_index = (device_info->snore->snore_state.block_index + 1) % device_info->snore->snore_state.block_size;
    
    
    // 计算最近2分钟内（24个数据块）打鼾包的数量
    uint16_t total_count = 0;
    for (int i = 0; i < device_info->snore->snore_state.block_size; i++) {
        total_count += device_info->snore->snore_state.snoring_block[i];
    }
    
    // 若2分钟内打鼾包数量达到阈值，则触发打鼾事件
    if (total_count >= device_info->snore->snore_parameters.threshold) {
        device_info->snore->snore_state.triggered_flag = true;
    }

}

// 系统控制任务（LED指示灯 + 打鼾检测）
// 这个任务独立于调试显示，量产时必须保留
void system_control_task(void *pv)
{
    while(1)
    {
        /* 低电平点亮。绿灯只表示 MQTT 已连上，红灯表示 MQTT 未连上（含 WiFi 已关联但 TCP 未通） */
        gpio_set_level(LED_RED, device_info->aliyun.flag ? 1 : 0);
        gpio_set_level(LED_GREEN, device_info->aliyun.flag ? 0 : 1);

        // 打鼾检测逻辑
        snoring_detection_func();

        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
}

#if ENABLE_DEBUG_MONITOR
/* 任务列表缓冲放 PSRAM。原先两块 static 各 1KB 在内部 RAM，TLS 握手用不上那块空间 */
#define DEBUG_LIST_BUF_SIZE     2048

/* 调试任务：每 5s 打印传感器数据，每 30s 顺带打印任务列表。原先是两个任务、两份 4KB 栈 */
static void debug_monitor_task(void *pv)
{
    char *list_buf = heap_caps_malloc(DEBUG_LIST_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    unsigned loops = 0;

    while (1) {
        ESP_LOGI(TAG, "/*===========================data display==========================*/");
        ESP_LOGI(TAG, "heap_size:%d,version:%s,id:%s,dataUpOn %d,sleepUping %d,sensorOta %d,current_report:%s",
                 esp_get_free_heap_size(), device_info->ota.running_version,
                 device_info->id, device_info->data_up_switch,
                 sleep_up_flag, sensor_upgrade_flag, device_info->report);
        ESP_LOGI(TAG, "5s-->num:%d\tstatus:[%d][%d][%d][%d][%d]\theart:%d\tbreath:%d dev-time:%d id:%s",
                 user_5s_sensor_info->sequence,
                 user_5s_sensor_info->status[0], user_5s_sensor_info->status[1],
                 user_5s_sensor_info->status[2], user_5s_sensor_info->status[3],
                                                                                                user_5s_sensor_info->status[4],
                 user_5s_sensor_info->heartbeat, user_5s_sensor_info->breathRate,
                 user_5s_sensor_info->timestamp, user_5s_sensor_info->device_id);
        ESP_LOGI(TAG, "60s-->num:%d\ton_off_bed:%d\theart:%d\tbreath:%d\tMmin:%d\tMmean:%d\tNSD:%d\tNpd:%d\tSBP:%d\tDBP:%d", 
                 user_60s_sensor_info->sequence, user_60s_sensor_info->on_off_bed,
                 user_60s_sensor_info->heartbeat, user_60s_sensor_info->breath_rate,
                 user_60s_sensor_info->Mmin, user_60s_sensor_info->Mmean,
                 user_60s_sensor_info->NSD, user_60s_sensor_info->Npd,
                 user_60s_sensor_info->SBP, user_60s_sensor_info->DBP);
        /* 打印前刷新。未关联时接口失败，rssi 记 0 */
        {
            wifi_ap_record_t ap;
            device_info->wifi.rssi = (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) ? ap.rssi : 0;
        }
        ESP_LOGI(TAG, "wifi:%d\trssi:%d\tmqtt:%d\tble:%d\ttime:%d\tbc_device_id:%d",
                 device_info->wifi.flag, device_info->wifi.rssi,
                 device_info->aliyun.flag, device_info->ble->flag,
                 device_info->utc.flag, devic_id_flag);
        if (device_info->utc.flag) {
            ESP_LOGI(TAG, "%d-%02d-%02d %02d:%02d:%02d  %02d %d",
                     human_year, human_mon, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec,
                     ti.tm_wday, device_info->utc.time_stamp);
        }

        /* 与原先 vlsit_task 一样 30s 一次；两份统计先后共用同一缓冲
        if (list_buf != NULL && (loops % 6U) == 0U) {
            vTaskList(list_buf);
            printf("Task Name\tStatus\tPrio\tStack\tTaskNum\n%s\n", list_buf);
            vTaskGetRunTimeStats(list_buf);
            printf("Task Name\tTime\t\tPercent\n%s\n", list_buf);
        }
        */
        loops++;
        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
}
#endif

#define SU2_OTA_CHUNK            128U
#define SU2_OTA_DATA_PDU_LEN     0x83U
#define SU2_OTA_ERASE_TIMEOUT_MS 12000U
#define SU2_OTA_DATA_TIMEOUT_MS  800U
#define SU2_OTA_FINISH_TIMEOUT_MS 5000U
#define SU2_OTA_PKT_RETRY        5
#define SU2_OTA_ERASE_RESTART    2
#define SU2_OTA_RX_BUF           1024U

static uint8_t *s_ota_rx;   /* 升级期间 su2_link 已暂停，ACK 由这里直接读 UART1 */

const char *get_sensor_version(void)
{
    return device_version;
}

void set_sensor_version(const char *ver)
{
    if (ver == NULL) {
        return;
    }
    memset(device_version, 0, sizeof(device_version));
    strncpy(device_version, ver, sizeof(device_version) - 1U);
}

/* port4 应答：PDU 内 ID[10]+'M'+cmd(+status/seq) */
static bool su2_ota_parse_ack(const uint8_t *buf, int len, uint8_t expect_cmd,
                              uint8_t *status, uint16_t *seq)
{
    int i;
    int j;

    if (buf == NULL || len < 8) {
        return false;
    }
    for (i = 0; i + 8 <= len; i++) {
        uint8_t pdu_len;
        const uint8_t *pdu;

        if (buf[i] != 0xAA || buf[i + 1] != 0x55) {
            continue;
        }
        pdu_len = buf[i + 3];
        if (i + 6 + (int)pdu_len > len) {
            continue;
        }
        pdu = &buf[i + 6];
        for (j = 0; j + 1 < (int)pdu_len; j++) {
            if (pdu[j] != (uint8_t)'M') {
                continue;
            }
            if (pdu[j + 1] != expect_cmd) {
                continue; /* 可能夹杂旧帧，继续找下一帧 */
            }
            if (expect_cmd == 0x01U) {
                if (j + 4 >= (int)pdu_len) {
                    return false;
                }
                if (status) {
                    *status = pdu[j + 2];
                }
                if (seq) {
                    *seq = (uint16_t)pdu[j + 3] | ((uint16_t)pdu[j + 4] << 8);
                }
            } else if (expect_cmd == 0x02U) {
                if (j + 2 >= (int)pdu_len) {
                    return false;
                }
                if (status) {
                    *status = pdu[j + 2];
                }
            } else if (status) {
                *status = 0;
            }
            return true;
        }
    }
    return false;
}

static void su2_ota_send_pdu(const uint8_t *pdu, uint8_t size)
{
    char cmd[256];

    memset(cmd, 0, sizeof(cmd));
    cmd[0] = (char)0xAA;
    cmd[1] = (char)0x55;
    cmd[2] = 0x01;
    cmd[3] = (char)size;
    cmd[4] = 0x47;
	cmd[5] = 0x43;
    memcpy(cmd + 6, pdu, size);
    {
        uint16_t crc16 = crc16_compute((uint8_t const *)cmd, (uint32_t)size + 6U);
        cmd[size + 6] = (char)(crc16 & 0xFF);
        cmd[size + 7] = (char)((crc16 >> 8) & 0xFF);
    }
    uart_write_bytes(UART_NUM_1, cmd, size + 8);
}

static esp_err_t su2_ota_tx_wait(const uint8_t *pdu, uint8_t size, uint8_t expect_cmd,
                                 uint32_t timeout_ms, uint8_t *status, uint16_t *seq)
{
    TickType_t start;
    TickType_t to;
    int total = 0;
    int k;

    if (s_ota_rx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    su2_ota_send_pdu(pdu, size);

    /* 按「有多少读多少」轮询：不能一次要读满缓冲区，否则 ACK 只有几十字节也会空等满 timeout */
    start = xTaskGetTickCount();
    to = pdMS_TO_TICKS(timeout_ms);
    while ((xTaskGetTickCount() - start) < to) {
        size_t avail = 0;
        size_t room = (size_t)SU2_OTA_RX_BUF - (size_t)total;
        int n;

        if (room == 0U) {
            break;
        }
        uart_get_buffered_data_len(UART_NUM_1, &avail);
        if (avail == 0U) {
            n = uart_read_bytes(UART_NUM_1, s_ota_rx + total, 1,
                                pdMS_TO_TICKS(20));
        } else {
            if (avail > room) {
                avail = room;
            }
            n = uart_read_bytes(UART_NUM_1, s_ota_rx + total, avail, 0);
        }
        if (n > 0) {
            total += n;
            if (su2_ota_parse_ack(s_ota_rx, total, expect_cmd, status, seq)) {
                return ESP_OK;
            }
        }
    }
    if (total > 0) {
        ESP_LOGW(TAG, "sensor ota: ack parse fail cmd=0x%02X rx=%d",
                 expect_cmd, total);
        for (k = 0; k < total && k < 24; k++) {
            printf("%02X ", s_ota_rx[k]);
        }
        printf("\n");
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t su2_ota_set_mode3(void)
{
    char rsp[64];
    int i;

    for (i = 0; i < 10; i++) {
        su2_cli_exec("set mode 3", rsp, sizeof(rsp), 1500);
        if (strncmp(rsp, "ok", 2) == 0) {
            ESP_LOGI(TAG, "sensor ota: set mode 3 ok");
            return ESP_OK;
        }
        ESP_LOGW(TAG, "sensor ota: set mode 3 fail rsp=\"%.16s\"", rsp);
        vTaskDelay(300 / portTICK_PERIOD_MS);
    }
    return ESP_FAIL;
}

static esp_err_t su2_ota_transfer(const uint8_t *fw, size_t fw_len)
{
    uint16_t pkt_total;
    uint16_t pkt_idx;
    uint8_t pdu[SU2_OTA_DATA_PDU_LEN];
    uint8_t status;
    uint16_t ack_seq;
    esp_err_t err;
    int erase_round;
    int retry;
    size_t off;
    size_t copy_len;
    uint32_t last_log_pct = (uint32_t)-1;

    pkt_total = (uint16_t)((fw_len + SU2_OTA_CHUNK - 1U) / SU2_OTA_CHUNK);
    if (pkt_total == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGI(TAG, "sensor ota: flash start len=%u pkts=%u",
             (unsigned)fw_len, (unsigned)pkt_total);

    for (erase_round = 0; erase_round <= SU2_OTA_ERASE_RESTART; erase_round++) {
        pdu[0] = 0x00;
        pdu[1] = (uint8_t)(pkt_total & 0xFFU);
        pdu[2] = (uint8_t)((pkt_total >> 8) & 0xFFU);
        err = ESP_FAIL;
        for (retry = 0; retry < SU2_OTA_PKT_RETRY; retry++) {
            status = 0xFF;
            err = su2_ota_tx_wait(pdu, 0x03, 0x00, SU2_OTA_ERASE_TIMEOUT_MS,
                                  &status, &ack_seq);
            if (err == ESP_OK) {
                    break;
                }
            ESP_LOGW(TAG, "sensor ota: erase retry=%d err=%s",
                     retry + 1, esp_err_to_name(err));
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "sensor ota: erase fail");
            return err;
        }
        ESP_LOGI(TAG, "sensor ota: erase ok");

        for (pkt_idx = 0; pkt_idx < pkt_total; pkt_idx++) {
            off = (size_t)pkt_idx * SU2_OTA_CHUNK;
            copy_len = fw_len - off;
            if (copy_len > SU2_OTA_CHUNK) {
                copy_len = SU2_OTA_CHUNK;
            }
            memset(pdu, 0xFF, sizeof(pdu));
            pdu[0] = 0x01;
            pdu[1] = (uint8_t)(pkt_idx & 0xFFU);
            pdu[2] = (uint8_t)((pkt_idx >> 8) & 0xFFU);
            memcpy(&pdu[3], &fw[off], copy_len);

            for (retry = 0; retry < SU2_OTA_PKT_RETRY; retry++) {
                status = 0xFF;
                ack_seq = 0xFFFF;
                err = su2_ota_tx_wait(pdu, SU2_OTA_DATA_PDU_LEN, 0x01,
                                      SU2_OTA_DATA_TIMEOUT_MS, &status, &ack_seq);
                if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_NOT_FOUND) {
                    continue; /* 超时或夹杂旧帧：重发本包 */
                }
                if (err != ESP_OK) {
                    return err;
                }
                if (status == 0x00U) {
                    break;
                }
                if (status == 0x01U) {
                    continue;
                }
                if (status == 0x02U) {
                    goto su2_ota_restart_erase;
                }
            }
            if (err != ESP_OK || status != 0x00U) {
                ESP_LOGE(TAG, "sensor ota: pkt %u fail", (unsigned)pkt_idx);
                return ESP_FAIL;
            }
            {
                uint32_t pct = ((uint32_t)(pkt_idx + 1U) * 100U) / (uint32_t)pkt_total;
                if (pct > 100U) {
                    pct = 100U;
                }
                if (pct != last_log_pct) {
                    last_log_pct = pct;
                    ESP_LOGI(TAG, "传感器刷写进度 %3u%%  (%u/%u)",
                             (unsigned)pct,
                             (unsigned)(pkt_idx + 1U),
                             (unsigned)pkt_total);
                }
            }
        }

        pdu[0] = 0x02;
        for (retry = 0; retry < SU2_OTA_PKT_RETRY; retry++) {
            status = 0xFF;
            err = su2_ota_tx_wait(pdu, 0x01, 0x02, SU2_OTA_FINISH_TIMEOUT_MS,
                                  &status, &ack_seq);
            if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_NOT_FOUND) {
                continue;
            }
            if (err != ESP_OK) {
                return err;
            }
            if (status == 0x00U) {
                ESP_LOGI(TAG, "sensor ota: flash finish ok");
                return ESP_OK;
            }
            if (status == 0x01U) {
                goto su2_ota_restart_erase;
            }
        }
        return ESP_FAIL;

su2_ota_restart_erase:
        ESP_LOGW(TAG, "sensor ota: restart erase");
        last_log_pct = (uint32_t)-1;
        continue;
    }
    return ESP_FAIL;
}

esp_err_t sensor_ota_flash(const uint8_t *fw, size_t fw_len)
{
    esp_err_t err;
    char rsp[32];

    if (fw == NULL || fw_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (get_sleep_up_flag()) {
        ESP_LOGE(TAG, "sensor ota: sleep report busy");
        return ESP_ERR_INVALID_STATE;
    }

    err = su2_ota_set_mode3();
    if (err != ESP_OK) {
        return err;
    }
    s_ota_rx = heap_caps_malloc(SU2_OTA_RX_BUF, MALLOC_CAP_SPIRAM);
    if (s_ota_rx == NULL) {
        ESP_LOGE(TAG, "sensor ota: no memory for rx buffer");
        su2_cli_exec("set mode 2", rsp, sizeof(rsp), 1500);
        return ESP_ERR_NO_MEM;
    }

    sensor_upgrade_flag = 1;
    su2_link_pause(true);
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    uart_flush(UART_NUM_1);
    vTaskDelay(200 / portTICK_PERIOD_MS);

    err = su2_ota_transfer(fw, fw_len);

    su2_link_pause(false);
    sensor_upgrade_flag = 0;
    free(s_ota_rx);
    s_ota_rx = NULL;

    if (err == ESP_OK) {
        sensor_reboot_config();
    } else {
        su2_cli_exec("set mode 2", rsp, sizeof(rsp), 1500);
        ESP_LOGE(TAG, "sensor ota fail, restore mode2 rsp=\"%.16s\"", rsp);
    }
    return err;
}

/* 报告名末尾 23 字符为 "YYYY-MM-DD HH:MM:SS xxx"，解析失败返回 0。
   时分秒先做范围检查：冒号变成数字时分钟会读成 02614，mktime 会把它折到几十小时以后。 */
uint32_t find_report_time(char *report_name, uint8_t len)
{
    struct tm stm = {0};
    const char *t;
    int hour;
    int min;
    int sec;
    uint32_t ts;

    if (report_name == NULL || len < 23) {
        return 0; 
    }
    t = report_name + len - 23;
    hour = atoi(t + 11);
    min = atoi(t + 14);
    sec = atoi(t + 17);
    if (hour < 0 || hour > 23 || min < 0 || min > 59 || sec < 0 || sec > 59) {
        return 0;
    }
    stm.tm_year = atoi(t) - 1900;
    stm.tm_mon  = atoi(t + 5) - 1;
    stm.tm_mday = atoi(t + 8);
    stm.tm_hour = hour;
    stm.tm_min  = min;
    stm.tm_sec  = sec;
    ts = (uint32_t)mktime(&stm);
    return (ts > 1262304000UL && ts < 2147483647UL) ? ts : 0;
}

/* ---------- 睡眠报告补传：只在 report_sync_task 里执行，一份一份串行 ---------- */
#define REPORT_LIST_MAX         30
#define REPORT_NAME_MAX         30
#define REPORT_DONE_TIMEOUT_MS  15000               /* 报告可能不完整，超时也算本份结束 */
#define REPORT_FETCH_MAX_MS     45000               /* 慢网兜底：超时后等队列清空最多到这里 */
#define REPORT_FIRST_SYNC_MS    (35 * 1000)         /* 开机后首次补传 */
#define REPORT_RETRY_MS         (30 * 1000)         /* 未校时/未联网时重试间隔 */
#define REPORT_SYNC_PERIOD_MS   (10 * 60 * 1000)    /* 定时补传周期 */

/* list 回复按行切成报告名（去掉 \r），返回条数 */
static int report_parse_list(const char *text, char names[][REPORT_NAME_MAX], int max_n)
{
    int n = 0;

    while (*text != '\0' && n < max_n) {
        const char *eol = strchr(text, '\n');
        size_t len = eol ? (size_t)(eol - text) : strlen(text);

        while (len > 0 && text[len - 1] == '\r') {
            len--;
        }
        if (len >= REPORT_NAME_MAX) {
            len = REPORT_NAME_MAX - 1;
        }
        if (len > 0) {
            memcpy(names[n], text, len);
            names[n][len] = '\0';
            n++;
        }
        if (eol == NULL) {
            break;
        }
        text = eol + 1;
    }
    return n;
}

/* 坏名字或被折到一天以后的时间不能写入游标，否则新报告会一直被当成已经传过 */
static bool report_cursor_time_ok(const char *report_name, uint32_t *ts_out)
{
    uint32_t ts;
    uint32_t now;

    if (!report_name_ok(report_name)) {
        return false;
    }
    ts = find_report_time((char *)report_name, (uint8_t)strlen(report_name));
    now = device_info->utc.time_stamp;
    if (ts == 0 || (now > 1262304000UL && ts > now + 24UL * 3600UL)) {
        return false;
    }
    if (ts_out != NULL) {
        *ts_out = ts;
    }
    return true;
}

static void report_save_cursor(const char *report_name)
{
    nvs_handle h;

    if (!report_cursor_time_ok(report_name, NULL)) {
        printf("report cursor not saved\n");
        return;
    }
    strlcpy(device_info->report, report_name, sizeof(device_info->report));
    if (nvs_open("config_cfg", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_str(h, "report", report_name);
    nvs_commit(h);
    nvs_close(h);
}

/* 末尾 23 字符必须是 YYYY-MM-DD HH:MM:SS xxx，且整行只有数字、空格、减号、冒号。
   换行、回车，或冒号被改成数字，都会在这里被拒绝，不再发给云端。 */
bool report_name_ok(const char *name)
{
    size_t len;
    size_t i;
    const char *t;
    int month;
    int day;

    if (name == NULL) {
        return false;
    }
    len = strlen(name);
    if (len < 23 || len > 64) {
        return false;
    }
    for (i = 0; i < len; i++) {
        unsigned char c = (unsigned char)name[i];

        if (!((c >= '0' && c <= '9') || c == ' ' || c == '-' || c == ':')) {
            return false;
        }
    }
    t = name + len - 23;
    if (t[4] != '-' || t[7] != '-' || t[10] != ' ' || t[13] != ':' || t[16] != ':' || t[19] != ' ') {
        return false;
    }
    for (i = 0; i < 23; i++) {
        if (i == 4 || i == 7 || i == 10 || i == 13 || i == 16 || i == 19) {
            continue;
        }
        if (t[i] < '0' || t[i] > '9') {
            return false;
        }
    }
    month = (t[5] - '0') * 10 + (t[6] - '0');
    day = (t[8] - '0') * 10 + (t[9] - '0');
    if (month < 1 || month > 12 || day < 1 || day > 31) {
        return false;
    }
    return find_report_time((char *)name, (uint8_t)len) != 0;
}

/* 逐字节打出报告名。冒号是 3A，数字 6 是 36，用来确认 list 原文里的时间有没有变成 6。 */
static void report_name_dump(const char *tag, const char *name)
{
    size_t n = (name != NULL) ? strlen(name) : 0;

    printf("report name [%s] len=%u text=[%s] hex=", tag, (unsigned)n, (name != NULL) ? name : "");
    for (size_t i = 0; i < n; i++) {
        printf("%02X", (unsigned char)name[i]);
    }
    printf("\n");
}

/* 返回 true 表示报告头已交给当前连接。没连上或 publish 失败时云端收不到，不能记游标 */
static bool report_publish_header(const char *report_name)
{
    char json[160];

    if (!report_name_ok(report_name)) {
        printf("report name rejected\n");
        report_name_dump("reject", report_name);
        return false;
    }
    report_name_dump("upload", report_name);
    snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":4,\"report\":\"%s\",\"data\":\"%s\"}",
             device_info->id, device_info->utc.time_stamp, report_name, report_name);
    return mqtt_publish_json(user_sleep_data_publish_topic, json);
}

/* 发 report N 后等本份结束：
 * 最后一段(0x0c)已上报且队列空 → 完成；15s 到且队列空 → 报告不完整；45s → 慢网兜底 */
static void report_fetch(const char *report_name, int report_index)
{
    char cmd[16];
    TickType_t start;
    TickType_t used;

                    sleep_up_flag = 1;
    strlcpy(json_report_name, report_name, sizeof(json_report_name));
    s_report_last_done = false;
    s_report_pub_fail = false;
    snprintf(cmd, sizeof(cmd), "report %d", report_index);
    /* 云端 report 命令和自动补传都会进这里，方便直接下发后看报告名原文 */
    report_name_dump("report", report_name);
    printf("report start: %s (%s)\n", cmd, report_name);
    su2_cli_fire(cmd);

    start = xTaskGetTickCount();
    while (1) {
        used = xTaskGetTickCount() - start;
        if (s_report_last_done && report_upload_idle()) {
            printf("report done: %s\n", report_name);
            break;
        }
        if (used >= pdMS_TO_TICKS(REPORT_DONE_TIMEOUT_MS) && report_upload_idle()) {
            printf("report incomplete, timeout: %s\n", report_name);
            break;
        }
        if (used >= pdMS_TO_TICKS(REPORT_FETCH_MAX_MS)) {
            printf("report upload slow, left=%u: %s\n",
                   (unsigned)uxQueueMessagesWaiting(s_report_up_queue), report_name);
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
                    sleep_up_flag = 0;
                }

/* 云端下发的 report N（MQTT 回调已发报告头并置 sleep_up_flag） */
static void report_cli_up(void)
{
    if (report_cli_data[0] != 2) {
        return;
    }
    report_cli_data[0] = 0;
    report_fetch(cli_report_name, report_cli_data[1]);
}

/* 发 list，比 NVS 记录新的报告逐份补传；NVS 为 NONE 时全部补传；报告名里解析不出时间的跳过。
   返回 false：这份头或正文没发出去，游标保持原样，调用方缩短下次补传。 */
static bool report_sync_new(void)
{
    char list[1024];
    char names[REPORT_LIST_MAX][REPORT_NAME_MAX];
    uint32_t last_ts = 0;
    int count;

    if (su2_cli_exec("list", list, sizeof(list), 1000) != ESP_OK) {
        printf("list no reply\n");
        return true;
    }
    printf("report list:\n%s\n", list);
    if (strstr(list, "NONE")) {
        printf("no report\n");
        return true;
    }
    count = report_parse_list(list, names, REPORT_LIST_MAX);
    /* 已存的坏游标不参与比较。合格报告会再传一轮，成功后游标改回最新的合格名字 */
    if (strstr(device_info->report, "NONE") == NULL) {
        uint32_t saved_ts = 0;

        if (report_cursor_time_ok(device_info->report, &saved_ts)) {
            last_ts = saved_ts;
        } else if (device_info->report[0] != '\0') {
            printf("report cursor ignored\n");
        }
    }
    printf("report list=%d, last=%s\n", count, device_info->report);

    for (int i = 0; i < count; i++) {
        uint32_t ts;

        report_name_dump("list", names[i]);
        /* 名字里有换行或时间分隔符错了就不发。游标不动，下轮 list 正常后再传 */
        if (!report_cursor_time_ok(names[i], &ts)) {
            printf("report name bad, skip\n");
            continue;
        }
        if (ts <= last_ts) {
            continue;
        }
        /* 头或正文没进 MQTT 就停。不写游标，后面更新的报告也不能先记，否则这份会被跳过 */
        if (!report_publish_header(names[i])) {
            printf("report header not sent, retry later: %s\n", names[i]);
            return false;
        }
        report_fetch(names[i], atoi(names[i]));
        if (s_report_pub_fail || !report_upload_idle()) {
            printf("report body not sent, retry later: %s\n", names[i]);
            return false;
        }
        report_save_cursor(names[i]);
        last_ts = ts;
        report_cli_up();    /* 两份之间穿插处理云端 report N，不必等整批补传完 */
    }
    return true;
}

static bool report_sync_ready(void)
{
    return device_info->utc.flag && get_5s_flag && get_wifi_status() && get_mqtt_status()
           && device_info->data_up_switch && !ota_now_flag && !sensor_upgrade_flag;
}

/* 常驻任务：每秒检查云端 report N；开机 35s 后、之后每 10 分钟或收到 set mode 0 时补传 */
static void report_sync_task(void *pv)
{
    TickType_t next_sync = xTaskGetTickCount() + pdMS_TO_TICKS(REPORT_FIRST_SYNC_MS);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        report_cli_up();
        if (get_mode_flag_config() != 0 && (int32_t)(xTaskGetTickCount() - next_sync) < 0) {
            continue;
        }
        if (!report_sync_ready()) {
            next_sync = xTaskGetTickCount() + pdMS_TO_TICKS(REPORT_RETRY_MS);
            continue;
        }
        set_mode_flag_config(2);
        if (!report_sync_new()) {
            /* 没发出去，30 秒后再试，不要等 10 分钟 */
            next_sync = xTaskGetTickCount() + pdMS_TO_TICKS(REPORT_RETRY_MS);
        } else {
            next_sync = xTaskGetTickCount() + pdMS_TO_TICKS(REPORT_SYNC_PERIOD_MS);
        }
    }
}

/* 传感器上电或重启后：同步 RTC、读版本并上报 */
static void sensor_sync_rtc_version(void)
{
    char cmd[32];
    char rsp[64];

    snprintf(cmd, sizeof(cmd), "set rtc %u", (unsigned)device_info->utc.time_stamp);
    su2_cli_exec(cmd, rsp, sizeof(rsp), 300);
    printf("[UTC] %s = %s\n", cmd, rsp);
    set_rtc_flag = 1;

    su2_cli_exec("version", device_version, sizeof(device_version), 300);
    printf("[UTC] bc version = %s\n", device_version);
    if (device_version[0] != '\0') {
        sensor_ota_report_version_on_mqtt();
    }
    airbag_report_versions();
}

/* 每 5s 刷新本地时间；传感器就绪（devic_id_flag）且未校时则校时 */
void utc_get_task(void *pv)
{
    /* SNTP 在 use_wifi GOT_IP → start_sntp_once → on_sntp_synced 中启动 */
        while (device_info->utc.flag == false) {
            vTaskDelay(200 / portTICK_PERIOD_MS);
        }
        if (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED) {
            printf("[UTC] SNTP 同步失败 or 未完成\n");
            vTaskDelay(5000 / portTICK_PERIOD_MS);
            esp_restart();
    }
    printf("[UTC] SNTP 同步成功\n");

    while (1) {
        time(&now);
        localtime_r(&now, &ti);
        device_info->utc.time_stamp = (uint32_t)now;
        human_year = ti.tm_year + 1900;
        human_mon  = ti.tm_mon + 1;
        device_info->utc.time[0] = human_year;
        device_info->utc.time[1] = human_mon;
        device_info->utc.time[2] = ti.tm_mday;
        device_info->utc.time[3] = ti.tm_hour;
        device_info->utc.time[4] = ti.tm_min;
        device_info->utc.time[5] = ti.tm_sec;

        sensor_link_init_poll();
        if (set_rtc_flag == 0 && devic_id_flag != 0) {
            sensor_sync_rtc_version();
        }
        /* 未完成传感器初始化时 1s 轮询；完成后 5s 刷新时间即可 */
        vTaskDelay(pdMS_TO_TICKS((devic_id_flag && set_rtc_flag) ? 5000 : 1000));
    }
}
#define REALTIME_WAIT_MS        5000
#define HEAP_LOG_PERIOD_MS      30000

/* 内部 RAM 决定任务栈、TLS 能否申请成功；min 为开机以来最低值 */
static void log_heap_usage(void)
{
    printf("[HEAP] internal free=%u min=%u largest=%u | psram free=%u largest=%u | tasks=%u | stack_left realtime_up=%u report_up=%u | su2_crc_err=%u\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM),
           (unsigned)uxTaskGetNumberOfTasks(),
           (unsigned)uxTaskGetStackHighWaterMark(NULL),
           s_report_up_task ? (unsigned)uxTaskGetStackHighWaterMark(s_report_up_task) : 0U,
           (unsigned)su2_link_crc_errors());
}

/* 睡眠报告上传、ESP32 OTA、传感器升级期间不上报实时数据 */
static void realtime_send(const char *topic, const char *json)
{
    if (!device_info->data_up_switch || sleep_up_flag || sensor_upgrade_flag || ota_now_flag) {
        return;
    }
    if (get_mqtt_status()) {
        /* QoS 0 入队报文号都是 0。5s 与 60s 连着入队时，先发出的那条会把下一条标成已发送。
           publish 在返回前写完当前这一包，不进入这条队列。 */
        esp_mqtt_client_publish(client, topic, json, strlen(json), 0, 0);
    }
    ble_send_json(json);
}

/* ts：ESP 上报时刻；data.sensor_ts：传感器侧该条包的时间戳，供云端对齐业务时间 */
static void publish_5s_data(char *buf, size_t size)
{
    snprintf(buf, size, "{\"id\":\"%s\",\"ts\":%d,\"type\":1,\"data\":{\"sensor_ts\":%d,\"heart\":%d,\"breath\":%d,\"status\":[%d,%d,%d,%d,%d]}}",
                                                                                                            device_info->id,
                                                                                                            device_info->utc.time_stamp,
                                                                                                            (int)user_5s_sensor_info->timestamp,
                                                                                                            user_5s_sensor_info->heartbeat,
                                                                                                            user_5s_sensor_info->breathRate,
                                                                                                            user_5s_sensor_info->status[0],
                                                                                                            user_5s_sensor_info->status[1],
                                                                                                            user_5s_sensor_info->status[2],
                                                                                                            user_5s_sensor_info->status[3],
                                                                                                            user_5s_sensor_info->status[4]);
    realtime_send(user_5s_data_publish_topic, buf);
}

static void publish_60s_data(char *buf, size_t size)
{
    snprintf(buf, size, "{\"id\":\"%s\",\"ts\":%d,\"type\":2,\"data\":{\"sensor_ts\":%d,\"bed\":%d,\"heart\":%d,\"breath\":%d,\"Mmin\":%d,\"Mmean\":%d,\"NSD\":%d,\"NPD\":%d,\"SBP\":%d,\"DBP\":%d}}",
                                                                                                                device_info->id,
                                                                                                                device_info->utc.time_stamp,
                                                                                                                (int)user_60s_sensor_info->timestamp,
                                                                                                                user_60s_sensor_info->on_off_bed,
                                                                                                                user_60s_sensor_info->heartbeat,
                                                                                                                user_60s_sensor_info->breath_rate,
                                                                                                                user_60s_sensor_info->Mmin,
                                                                                                                user_60s_sensor_info->Mmean,
                                                                                                                user_60s_sensor_info->NSD,
                                                                                                                user_60s_sensor_info->Npd,
                                                                                                                user_60s_sensor_info->SBP,
                                                                                                                user_60s_sensor_info->DBP);
    realtime_send(user_60s_data_publish_topic, buf);
}

/* 常驻任务：等 5s/60s 数据到达的通知再上报；最多等 5s，顺带打印内存日志 */
static void realtime_up_task(void *pv)
{
    static char json[512];
    TickType_t last_heap_log = 0;
    uint32_t evt;

    while (1) {
        evt = 0;
        xTaskNotifyWait(0, 0xFFFFFFFF, &evt, pdMS_TO_TICKS(REALTIME_WAIT_MS));
        if (evt & REALTIME_EVT_5S) {
            publish_5s_data(json, sizeof(json));
        }
        if (evt & REALTIME_EVT_60S) {
            publish_60s_data(json, sizeof(json));
        }
        if ((xTaskGetTickCount() - last_heap_log) >= pdMS_TO_TICKS(HEAP_LOG_PERIOD_MS)) {
            last_heap_log = xTaskGetTickCount();
            log_heap_usage();
        }
    }
}

/*
// 函数：根据当前 g_Sync_TX.BcPlugInPacket 设置填充发送的数据包（如键值等）
// 参数：type：数据包类型
// 参数：keys：键值 pwm：缓启动速度 tmr：缓启动时间
// 返回：无
*/
void prepare_mfp_command(uint8_t type, uint32_t keys, uint8_t pwm, uint8_t tmr)
{
    // 清零发送数据包缓存
    memset(g_Sync_TX.rawData, 0, sizeof(g_Sync_TX.rawData));

    switch(type) {
        case KEYS_TYPE_NORMAL:
            printf("KEYS_TYPE_NORMAL\n");
            g_Sync_TX.PlugInPacket_Normal.length   = 0x05;  // 数据部分长度
            g_Sync_TX.PlugInPacket_Normal.type     = 0x01;  // 固定类型
            g_Sync_TX.PlugInPacket_Normal.keys     = keys;  // 设置不同的命令键值
            g_Sync_TX.PlugInPacket_Normal.ctrlMode = 0x00;
            g_Sync_TX.PlugInPacket_Normal.checksum = syncCalcCheckSum();
            break;

        case KEYS_TYPE_SOFT_START:
            printf("KEYS_TYPE_SOFT_START\n");
            g_Sync_TX.PlugInPacket_SlowStart.length   = 0x07;  // 数据部分长度
            g_Sync_TX.PlugInPacket_SlowStart.type     = 0x01;  // 固定类型
            g_Sync_TX.PlugInPacket_SlowStart.keys     = keys;  // 设置不同的命令键值
            g_Sync_TX.PlugInPacket_SlowStart.cmd      = 0x00;
            g_Sync_TX.PlugInPacket_SlowStart.pwm      = pwm;   // 设置传入的 pwm
            if(keys == KEY_HEAD_LOWER){
                g_Sync_TX.PlugInPacket_SlowStart.tmr = (tmr + 5 > 0xFF) ? 0xFF : (tmr + 5);  // 头部放下，时间增加5秒
            }else{
                g_Sync_TX.PlugInPacket_SlowStart.tmr  = tmr;  // 使用传入的 tmr
            }
            g_Sync_TX.PlugInPacket_SlowStart.checksum = syncCalcCheckSum();
            break;

        case KEYS_TYPE_MASSAGE:
            printf("KEYS_TYPE_MASSAGE\n");
            g_Sync_TX.PlugInPacket_MASSAGE.length   = 0x0a;     // 数据部分长度
            g_Sync_TX.PlugInPacket_MASSAGE.type     = 0x01;     // 固定类型
            g_Sync_TX.PlugInPacket_MASSAGE.keys     = keys;     // 设置不同的命令键值
            g_Sync_TX.PlugInPacket_MASSAGE.reserve1 = 0x0000;
            g_Sync_TX.PlugInPacket_MASSAGE.cmd      = 0x00;
            g_Sync_TX.PlugInPacket_MASSAGE.ctrcmd   = 0x00;
            g_Sync_TX.PlugInPacket_MASSAGE.reserve2 = 0x0000;
            g_Sync_TX.PlugInPacket_MASSAGE.checksum = syncCalcCheckSum();
            break;

        default:
            return;
    }
}


/*
* 打鼾干预/演示 MQTT上报
*/
static void snore_report_publish(const snore_parameters_t *params, const char *tag)
{
    const snore_state_t *st = &device_info->snore->snore_state;
    char json[512];

    snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":16,\"report\":\"snore_param\",\"data\":{"
             "\"triggered_flag\":%d,\"triggered_flag_demo\":%d,\"upHoldTime\":%d,\"threshold\":%d,"
             "\"threshold5s\":%d,\"pwm\":%d,\"tmr\":%d,\"lastTriggeredTime\":%d,\"isIntervening\":%d,"
             "\"enable\":%d}}",
             device_info->id, device_info->utc.time_stamp,
             st->triggered_flag, st->triggered_flag_demo, params->up_hold_time_s, params->threshold,
             params->threshold_5s, params->pwm, params->tmr, st->last_triggered_time_s, st->is_intervening,
             device_info->snore->enable);
    printf("%s: %s\n", tag, json);
    mqtt_publish_json(mc_cli_data_publish_topic, json);
}

static void snore_clear_trigger(bool is_demo)
{
                if (is_demo) {
                    device_info->snore->snore_state.triggered_flag_demo = false;
                } else {
                    device_info->snore->snore_state.triggered_flag = false;
    }
}

/* 未干预：发抬升命令（连发 3 次后进入干预）；干预中：保持时间到后发放平命令（连发 3 次后结束） */
static void handle_snore_trigger(bool is_demo)
{
    static uint8_t send_attempts = 0;
    snore_state_t *st = &device_info->snore->snore_state;
    const snore_parameters_t *params = is_demo ? &snore_parameters_demo : &device_info->snore->snore_parameters;

    if (!is_demo && device_info->snore->enable == 0) {
        st->triggered_flag = false;
        return;
    }
#if BOARD_HAS_LCD
    /* UART2 已接圆形屏，抬床命令会写乱屏幕 */
    (void)params;
    snore_clear_trigger(is_demo);
    return;
#endif

    if (!st->is_intervening) {
        /* 闹钟指令后 120s 内不执行新打鼾干预 */
        if ((uint32_t)(xTaskGetTickCount() / pdMS_TO_TICKS(1000)) < snore_blocked_until_s) {
            snore_clear_trigger(is_demo);
            return;
        }
        printf("触发打鼾干预%s\n", is_demo ? "(演示)" : "");
        prepare_mfp_command(KEYS_TYPE_SOFT_START, KEY_MEMORY4, params->pwm, params->tmr);
        mfp_dateSend();
        if (++send_attempts >= 3) {
            send_attempts = 0;
            st->is_intervening = true;
            st->last_triggered_time_s = device_info->utc.time_stamp;
            snore_report_publish(params, "上报打鼾干预数据");
        }
        return;
    }

    if (device_info->utc.time_stamp - st->last_triggered_time_s < params->up_hold_time_s) {
        return;
    }
    printf("打鼾干预结束%s\n", is_demo ? "(演示)" : "");
            prepare_mfp_command(KEYS_TYPE_SOFT_START, KEY_ALLFATE, params->pwm, params->tmr);
            mfp_dateSend();
    if (++send_attempts >= 3) {
                send_attempts = 0;
        st->is_intervening = false;
        snore_clear_trigger(is_demo);
        snore_report_publish(params, "上报打鼾干预数据(结束)");
    }
}

/* 查询主控盒状态：最近一帧转十六进制（空格分隔），BLE + MQTT 回复 */
static void controlbox_report(void)
{
    char hex[256];
    char json[512];
    char *p = hex;
    uint16_t len;

    if (g_MFP_Parsed_Mutex == NULL || xSemaphoreTake(g_MFP_Parsed_Mutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        ESP_LOGW(TAG, "controlbox: mutex busy");
        return;
    }
    len = g_MFP_Parsed_Len;
    for (uint16_t i = 0; i < len && (size_t)(p - hex) + 4 <= sizeof(hex); i++) {
        p += sprintf(p, "%02X ", g_MFP_Parsed_Frame[i]);
    }
    *p = '\0';
            xSemaphoreGive(g_MFP_Parsed_Mutex);
    if (len == 0) {
        ESP_LOGW(TAG, "controlbox: no frame yet");
            return;
        }
        
    snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":12,\"data_hex\":\"%s\"}",
             device_info->id, device_info->utc.time_stamp, hex);
    if (sensor_upgrade_flag == 0) {
        ble_send_json(json);
    }
    mqtt_publish_json(mc_cli_data_publish_topic, json);
}

void mfp_datareceive_handler(uint8_t *p, uint16_t len)
{
    static uint32_t count = 0;
    uint8_t checkSum = 0, checkSum1 = 0;
    const uint32_t MAX_BUF_SIZE = sizeof(g_Sync_RX.rawData);  // 1024字节

#if ENABLE_MFP_DETAIL_LOG
    static uint32_t rx_count = 0;
    printf("[RX#%u] recv %d bytes, total=%d\n", ++rx_count, len, count + len);
#endif

    // 缓冲区溢出保护（防御性编程）
    if (count + len > MAX_BUF_SIZE) {
        printf("[MFP_RX] ERROR: Buffer overflow! count=%d + len=%d > %d, reset\n", 
               count, len, MAX_BUF_SIZE);
        count = 0;
        memset(g_Sync_RX.rawData, 0, sizeof(g_Sync_RX.rawData));
        return;
    }

    memcpy(g_Sync_RX.rawData + count, p, len);
    count += len;

    // 判断是否至少收到了 "帧头+长度字段"
    if (count >= 2) {
        uint16_t frame_len = g_Sync_RX.Syncdata.length;

        // 长度范围判断，防止乱包
        if (frame_len > 80 || frame_len < 30) {
            printf("[MFP_RX] ERROR: Invalid frame_len=%d! Reset (probable stray byte)\n", frame_len);
            count = 0;
            memset(g_Sync_RX.rawData, 0, sizeof(g_Sync_RX.rawData));
            return;
        }

        // 收够了（长度+校验+帧头等）
        if (count >= frame_len + 3) {
            checkSum  = rxCalcCheckSum();
            checkSum1 = g_Sync_RX.Syncdata.data[frame_len];

            if (checkSum == checkSum1 && g_Sync_RX.rawData[0] != 0) {
                /* 打印校验通过的主控盒原始帧，便于对照 data_hex。长度 30～80，一行即可。 */
                // printf("校验通过的主控盒原始帧: len=%u ", (unsigned)(frame_len + 3));
                // for (uint16_t pi = 0; pi < frame_len + 3; pi++) {
                //     printf("%02X ", g_Sync_RX.rawData[pi]);
                // }
                // printf("\n");
                // 校验通过，保存到独立的解析缓冲区（带线程安全保护）
                if (g_MFP_Parsed_Mutex != NULL && 
                    xSemaphoreTake(g_MFP_Parsed_Mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    g_MFP_Parsed_Len = frame_len + 3;
                    memcpy(g_MFP_Parsed_Frame, g_Sync_RX.rawData, g_MFP_Parsed_Len);
                    xSemaphoreGive(g_MFP_Parsed_Mutex);
#if ENABLE_MFP_DETAIL_LOG
                   //  printf("[RX#%u] CRC OK, saved to parsed buffer, len=%d\n", rx_count, g_MFP_Parsed_Len);
#endif
                } else {
                    printf("[MFP_RX] WARNING: Failed to acquire mutex or mutex not initialized\n");
                }
                
                mfp_queue_pop_send();
            } else {
                printf("[MFP_RX] CRC FAIL! calc=%02X recv=%02X\n", checkSum, checkSum1);
            }
            
            // 清空接收缓冲区，为下一帧做准备
            count = 0;
            memset(g_Sync_RX.rawData, 0, sizeof(g_Sync_RX.rawData));
        }
#if ENABLE_MFP_DETAIL_LOG
        else {
            printf("[RX#%u] Wait more: %d < %d\n", rx_count, count, frame_len + 3);
        }
#endif
    }
}

static void MFP_DataReceive_task(void *arg)
{
    /* Configure parameters of an UART driver,
     * communication pins and install the driver */
    uart_config_t uart_config={
        .baud_rate = 38400,
        .data_bits = UART_DATA_8_BITS,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
#if BOARD_HAS_LCD
        .parity = UART_PARITY_DISABLE,                  /* 圆形屏 8N1 */
#else
        .parity = UART_PARITY_EVEN,                     /* 床控盒 8E1 */
#endif
        .stop_bits = UART_STOP_BITS_1
    };

    uart_event_t event;

    ESP_ERROR_CHECK(uart_driver_install(ECHO_UART_PORT_NUM, BUF_SIZE * 2, 512, 20, &uart2_queue, 0));
    ESP_ERROR_CHECK(uart_param_config(ECHO_UART_PORT_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(ECHO_UART_PORT_NUM, ECHO_TEST_TXD, ECHO_TEST_RXD, ECHO_TEST_RTS, ECHO_TEST_CTS));    // 设置接收超时，减少数据分帧（主控盒49字节需约12ms，设置为20个字符时间约5ms）
    ESP_ERROR_CHECK(uart_set_rx_timeout(ECHO_UART_PORT_NUM, 20));
    // Configure a temporary buffer for the incoming data
    uint8_t *dtmp  = (uint8_t *) malloc(BUF_SIZE);

    while (1)
    {
        //Waiting for UART event.
        if (xQueueReceive(uart2_queue, (void *)&event, (TickType_t)portMAX_DELAY)) 
        {
            // ESP_LOGI("UART", "UART event received: %d", event.type);
            memset(dtmp, 0, BUF_SIZE);
            //ESP_LOGI(TAG, "uart[%d] event:", ECHO_UART_PORT_NUM);
            switch (event.type)
            {
            //Event of UART receving data
            case UART_DATA:
#if DEBUG_MFP_UART_RX_LOG
                printf("MFP_U2 UART_DATA read_bytes=%d (buf_max=%d)\n", (int)event.size, BUF_SIZE);
#endif
                uart_read_bytes(ECHO_UART_PORT_NUM, dtmp, event.size, portMAX_DELAY);
#if BOARD_HAS_LCD
                if (lcd_panel_on_rx(dtmp, event.size)) {
                    break;
                }
#else
                mfp_datareceive_handler(dtmp,event.size);
#endif
               // ESP_LOGI(TAG, "[DATA EVT]:");
                //uart_write_bytes(ECHO_UART_PORT_NUM, (const char*) dtmp, event.size);
                break;
            //Event of HW FIFO overflow detected
            case UART_FIFO_OVF:
                ESP_LOGI(TAG, "hw fifo overflow");
                // If fifo overflow happened, you should consider adding flow control for your application.
                // The ISR has already reset the rx FIFO,
                // As an example, we directly flush the rx buffer here in order to read more data.
                uart_flush_input(ECHO_UART_PORT_NUM);
                xQueueReset(uart2_queue);
                break;
            //Event of UART ring buffer full
            case UART_BUFFER_FULL:
                ESP_LOGI(TAG, "ring buffer full");
                // If buffer full happened, you should consider increasing your buffer size
                // As an example, we directly flush the rx buffer here in order to read more data.
                uart_flush_input(ECHO_UART_PORT_NUM);
                xQueueReset(uart2_queue);
                break;
            //Event of UART RX break detected
            case UART_BREAK:
                ESP_LOGI(TAG, "uart rx break");
                break;
            //Event of UART parity check error
            case UART_PARITY_ERR:
                ESP_LOGI(TAG, "uart parity error");
                // uart_flush_input(ECHO_UART_PORT_NUM);  // 清空当前错误帧
                break;
            //Event of UART frame error
            case UART_FRAME_ERR:
                ESP_LOGI(TAG, "uart frame error");
                break;
            //UART_PATTERN_DET
            case UART_PATTERN_DET:
                ESP_LOGI(TAG, "uart pattern detected");
                break;
            //Others
            default:
                ESP_LOGI(TAG, "uart event type: %d", event.type);
                break;
            }
        }            
    }
}

static void handle_snore_trigger_task(void *arg)
{
    while (1) 
    {       
 
        if (device_info->snore->snore_state.triggered_flag || device_info->snore->snore_state.triggered_flag_demo) // 处理打鼾干预（不重复发就不清 mfp_tx_ready） 
        {
            if (device_info->snore->snore_state.triggered_flag) {
                handle_snore_trigger(false);
            } else {
                // printf("demo triggerd \r\n");
                handle_snore_trigger(true);
            }
            g_system_flag.mfp_tx_ready = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    vTaskDelete(NULL);
}


/* 打鼾参数帧：[5..8] 保持时间(大端) [9] 5s 阈值 [10] 2 分钟阈值 [11] pwm [12] tmr */
static void snore_params_from_frame(snore_parameters_t *p, const uint8_t *data)
{
    p->up_hold_time_s = ((uint32_t)data[5] << 24) | ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 8) | data[8];
    p->threshold_5s = data[9];
    p->threshold = data[10];
    p->pwm = data[11];
    p->tmr = data[12];
    printf("snore param: up_hold_time_s = %u, threshold_5s = %d, threshold = %d, pwm = %d, tmr = %d\n",
           (unsigned)p->up_hold_time_s, p->threshold_5s, p->threshold, p->pwm, p->tmr);
}

static void snore_params_save(void)
{
    nvs_handle h;

    if (nvs_open("config_cfg", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "snore param: nvs open fail");
        return;
    }
    nvs_set_blob(h, "snore_param", &device_info->snore->snore_parameters, sizeof(snore_parameters_t));
    nvs_set_u8(h, "snore_en", device_info->snore->enable);
    nvs_commit(h);
    nvs_close(h);
}

static void snore_state_clear(void)
{
    snore_state_t *st = &device_info->snore->snore_state;

    st->triggered_flag = false;
    st->triggered_flag_demo = false;
    st->is_intervening = false;
    st->last_triggered_time_s = 0;
}

/*
 *  解析 MQTT/BLE 床控数据包：AA [1]类型 [2]床控数据长度 [3..]床控数据
 *  data: AA010805010100000000f8XX
 */
int mqtt_ble_data_parser_cb(uint8_t *data)
{
    uint32_t key_value;

    if (data[0] != 0xAA) {
        return 0;
    }
    switch (data[1]) {
    case 0x00:      /* [4] 01 打鼾参数查询 / 02 主控盒状态查询 / 04 闹钟指令 */
        if (data[4] == 0x01) {
            snore_report_publish(&device_info->snore->snore_parameters, "mqtt put打鼾干预参数");
        } else if (data[4] == 0x02) {
            controlbox_report();
        } else if (data[4] == 0x04) {
            printf("闹钟指令控制\n");
                    /* APP 下发闹钟指令后，120s 内禁止新的打鼾干预触发（不打断当前干预） */
                    snore_blocked_until_s = (uint32_t)(xTaskGetTickCount() / pdMS_TO_TICKS(1000)) + 120;
                }
                break;

    case 0x01:      /* 床控按键；键值 0x40 / 0x08 同时清除打鼾干预状态 */
        key_value = ((uint32_t)data[5] << 24) | ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 8) | data[8];
        if (key_value == 0x00000040 || key_value == 0x00000008) {
            snore_state_clear();
        }
        mfp_queue_push(&data[3], data[2], 2);
                break;

    case 0x02:      /* 演示流程 */
        printf("演示流程\n");
        snore_params_from_frame(&snore_parameters_demo, data);
        device_info->snore->snore_state.triggered_flag_demo = true;
                break;
                
    case 0x03:      /* 打鼾参数设置；阈值为 0 视为关闭 */
        printf("参数设置\n");
        snore_params_from_frame(&device_info->snore->snore_parameters, data);
        device_info->snore->enable = (device_info->snore->snore_parameters.threshold == 0) ? 0 : 1;
        printf("snore: enable = %d\n", device_info->snore->enable);
        snore_params_save();
                break;

    case 0x04:      /* 床控停止：先清空队列，避免停止命令排在后面 */
        printf("床控停止\n");
        mfp_tx_queue_clear();
        mfp_queue_push(&data[3], data[2], 2);
                break;

            case 0x05:
        printf("停止命令\n");
        mfp_tx_queue_clear();
                break;

            default:
                return -2;
        }
    return 0;
}

void mqtt_key_parser_task(void *pv)
{
    while (1)
    {
        if (xQueueReceive(device_info->mqtt_key->xQueue, device_info->mqtt_key->data_rec.value, portMAX_DELAY))
        {
            mqtt_ble_data_parser_cb(device_info->mqtt_key->data_rec.value);
        }
    }
    vTaskDelete(NULL);
}

/* 任务名在 FreeRTOS 里只保留 15 个字符，查找时要用截断后的名字。 */
void ota_release_business_tasks(void)
{
    static const char *const names[] = {
        "report_sync",
        "ble_task",
        "MFP_DataReceive",
        "MFP_DataSend_ta",
        "mqtt_key_parser",
    };
    TaskHandle_t self = xTaskGetCurrentTaskHandle();
    TaskHandle_t task;
    TaskHandle_t report_up;
    TaskHandle_t realtime_up;

    su2_cli_hold();
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        task = xTaskGetHandle(names[i]);
        if (task != NULL && task != self) {
            vTaskDelete(task);
        }
    }
    report_up = s_report_up_task;
    realtime_up = s_realtime_up_task;
    s_report_up_task = NULL;
    s_realtime_up_task = NULL;
    if (report_up != NULL && report_up != self) {
        vTaskDelete(report_up);
    }
    if (realtime_up != NULL && realtime_up != self) {
        vTaskDelete(realtime_up);
    }
    su2_cli_release();
    /* 报告任务已删，标志不会再被清掉。传感器升级否则会空等到 sleep report busy。 */
    set_sleep_up_flag(0);
    vTaskDelay(pdMS_TO_TICKS(100));
}

void app_control_server(void)
{
    // 初始化MFP队列
    mfp_tx_queue_init();
    
    // 创建MFP解析缓冲区的互斥锁（线程安全保护）
    g_MFP_Parsed_Mutex = xSemaphoreCreateMutex();
    if (g_MFP_Parsed_Mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create MFP parsed mutex!");
    } else {
        ESP_LOGI(TAG, "MFP parsed mutex created successfully");
    }
    
    //ble 数据处理
    xTaskCreatePinnedToCore(ble_data_parser_task, "ble_task", 1024*6, NULL, 6, NULL, 1);   //1024*2//缩减1024*5
    //一键配网
    xTaskCreatePinnedToCore(one_key_config_wifi_task, "one_key_config_wifi_task", 1024*2, NULL, 6, NULL, 1);   //缩减1024*2
    
    //睡眠报告上报、实时数据上报：须在串口任务之前创建，串口解析后直接入队/通知
    s_report_up_queue = xQueueCreate(REPORT_UP_QUEUE_LEN, sizeof(report_up_job_t));
    xTaskCreatePinnedToCore(report_up_task, "report_up", 1024*6, NULL, 5, &s_report_up_task, 1);
    xTaskCreatePinnedToCore(realtime_up_task, "realtime_up", 1024*4, NULL, 4, &s_realtime_up_task, 1);
    //报告补传与云端 report N：栈上有 list 缓冲(1K)、报告名表(0.9K)
    xTaskCreatePinnedToCore(report_sync_task, "report_sync", 1024*8, NULL, 5, NULL, 1);

    su2_link_start(single_cmd_parse);
    //utc 获取
    xTaskCreatePinnedToCore(utc_get_task, "utc_get", 1024*6, NULL, 3, NULL, 1);      //缩减4096*2   ok
    
    //系统控制任务（LED + 打鼾检测）- 量产必须保留
    xTaskCreatePinnedToCore(system_control_task, "sys_ctrl", 1024*2, NULL, 2, NULL, 1);

    xTaskCreate(MFP_DataReceive_task, "MFP_DataReceive_task", ECHO_TASK_STACK_SIZE, NULL, 10, NULL);     // mfp口的接收任务 1024*4

    xTaskCreate(handle_snore_trigger_task, "MFP_DataSend_task ", ECHO_TASK_STACK_SIZE, NULL, 7, NULL); // 打鼾干预任务 1024*4

    xTaskCreatePinnedToCore(mqtt_key_parser_task, "mqtt_key_parser_task", 1024*4, NULL, 5, NULL, 1);

    /* 调试：数据打印 + 任务统计。栈 3KB，原先两个任务各 4KB */
#if ENABLE_DEBUG_MONITOR
    xTaskCreatePinnedToCore(debug_monitor_task, "dbg_mon", 1024 * 3, NULL, 2, NULL, 1);
#endif
}

void set_sleep_up_flag(uint8_t data)
{
    sleep_up_flag = data;
}
uint8_t get_sleep_up_flag(void)
{
    return sleep_up_flag;
}
void set_ota_now_flag(uint8_t data)
{
    ota_now_flag = data;
}
uint8_t get_ota_now_flag(void)
{
    return ota_now_flag;
}
//report_cli_data设置指令代码＋数据
void set_report_cli(uint8_t data1,uint8_t data2)
{
    report_cli_data[0] = data1;
    report_cli_data[1] = data2;
}
uint8_t get_devic_id_flag(void)
{
    return devic_id_flag;
}
void sensor_reboot_config(void)
{
    set_rtc_flag = 0;
    devic_id_flag = 0;
    su2_link_clear_device_id();
}

void set_mode_flag_config(uint8_t data)
{
    set_mode_flag = data;
}

uint8_t get_mode_flag_config(void)
{
    return set_mode_flag;
}