/*
 * @Author: zhong chenjian zhongcj@softide.cn
 * @Date: 2022-06-17 18:19:35
 * @LastEditors: zhong chenjian zhongcj@softide.cn
 * @LastEditTime: 2022-07-27 10:54:43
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
#include "use_wifi.h"
#include "esp_wifi.h"
#include "esp_gatts_api.h"
#include "esp_log.h"
#include "sntp.h"
#include <time.h>
#include "use_uart.h"
#include "driver/uart.h"
#include "pb_decode.h"
#include "keesoncloud.pb.h"
#include "qs_protobuf.h"
#include "mqtt_client.h"
#include "esp_task_wdt.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "use_mfp.h"
#include "use_ota.h"

// ==================== 调试配置开关 ====================
// 量产时将下面的宏改为 0，调试时改为 1
#define ENABLE_DEBUG_DISPLAY    0   // 1=启用调试显示任务  0=关闭（量产）
#define ENABLE_PERFORMANCE_MON  1   // 1=启用性能监控任务  0=关闭（量产）
#define ENABLE_MFP_DETAIL_LOG   0   // 1=启用MFP详细日志  0=仅错误日志（量产）
// ======================================================

#define UP_RATIO_60S    12   // 60s上报一次需改为12

static const char *TAG = "control";
extern device_info_t *device_info;
extern esp_mqtt_client_handle_t client;
extern char user_5s_data_publish_topic[64];
extern char user_60s_data_publish_topic[64];
extern char user_sa_data_publish_topic[64];
extern char user_sleep_data_publish_topic[64];
// extern char user_cli_data_subscribe_topic[64];
extern char mc_cli_data_publish_topic[64];

extern qs_pb_msg_sensor_1min_info *user_60s_sensor_info;
extern qs_pb_msg_sensor_5sec_info *user_5s_sensor_info;
extern qs_pb_msg_sleep_apnea_info *user_sa_sensor_info;
time_t now;
static uint16_t human_year;
static uint8_t human_mon;
struct tm ti;
bool get_5s_flag = false;
bool mqtt_send_mutex = true;

char json_report_name[32] = {0};

static char device_id[12] = {0},device_version[32] = {0},set_rtc_flag = 0,devic_id_flag = 0;   //bc重启后将两个标志位置零，重新设置addr与rtc 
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
#define ECHO_UART_BAUD_RATE     (38400)
#define ECHO_TASK_STACK_SIZE    (4096)

#define BUF_SIZE (512)

/* SU2(UART1)：0=关 1=每 chunk 打印 ring 前后长度 2=另打本 chunk 十六进制(最多 SU2_UART_HEX_DUMP_MAX) */
#define DEBUG_SU2_UART_RX_LOG   1
#define SU2_UART_HEX_DUMP_MAX   64
/* MFP(UART2) 事件接收：1=每次 UART_DATA 打印 read 长度（流量大，默认 0） */
#define DEBUG_MFP_UART_RX_LOG   0

static QueueHandle_t uart2_queue;

union SyncCommunicationData_t g_Sync_TX;
union SyncCommunicationData_t g_Sync_RX;
union keys_t   g_keys;
g_system_flag_t g_system_flag;

// MFP解析缓冲区 - 独立于接收缓冲区,避免数据被清零
static uint8_t g_MFP_Parsed_Frame[256];      // 存储最近一次完整解析的帧
static uint16_t g_MFP_Parsed_Len = 0;        // 已解析帧的长度
static SemaphoreHandle_t g_MFP_Parsed_Mutex = NULL;  // 线程安全保护

void set_cli_report_name(char* data,char len)
{
    memset(cli_report_name, 0, 32);
    memcpy(cli_report_name,data,len);
}
/*
    static void bochuang_test(uint8_t data1,uint8_t data2)
    {
        char return_value[1024] = {0};
        char get_report_cmd1[]="list";

        switch (data1)
        {
        case 1:
            printf("get_report_cmd1");
            set_bc(device_info->utc.time_stamp, get_report_cmd1, 1, 1, return_value, 50);  //获取list列表
            printf("ble_test list %s",return_value);
            data1 = 0;
            break;
        case 2:
            if(sleep_up_flag == 0)
            {
                sleep_up_flag = 1;
                report_cli_data[0]=data1;
                report_cli_data[1]=data2;
            }
            else
            {
                printf("sleep_uping now/n");
            }
            data1 = 0;
            break;
    
        default:
            break;
        }
    }
*/
//蓝牙数据解析
int ble_data_parser_cb(uint8_t *data)
{

#if BLE_TEST
if(data[0] == 0x11 && data[1]==0x22 && data[2]==0x33)
{
    //bochuang_test(data[3],data[4]);
}
else if (data[0] == 0x22 && data[1]==0x33 && data[2]==0x44)
{
    memset(device_info->wifi.one_key_config.ssid, 0, 32);
    memcpy(device_info->wifi.one_key_config.ssid, MY_WIFI_SSID, strlen(MY_WIFI_SSID));
    printf("ssid = %s \n",device_info->wifi.one_key_config.ssid);

    memset(device_info->wifi.one_key_config.passwd, 0, 64);
    memcpy(device_info->wifi.one_key_config.passwd, MY_WIFI_PASSWD, strlen(MY_WIFI_PASSWD));
    printf("passwd = %s \n",device_info->wifi.one_key_config.passwd);

    if(get_mqtt_status())
    {
        esp_mqtt_client_stop(client);
        set_mqtt_status(0);
    }
    if (get_wifi_status())
    {
        ESP_ERROR_CHECK(esp_wifi_disconnect());
    }
    set_wifi_status(WIFI_STATUS_WAITING );  // 等待wifi连接成功

    set_one_key_config_wifi_status(1);
    ESP_ERROR_CHECK(esp_wifi_stop());
    memset(wifi_config.sta.ssid, 0, 32);
    memset(wifi_config.sta.password, 0, 64);
    memcpy(wifi_config.sta.ssid, (uint8_t *)device_info->wifi.one_key_config.ssid, strlen(device_info->wifi.one_key_config.ssid));
    memcpy(wifi_config.sta.password, (uint8_t *)device_info->wifi.one_key_config.passwd, strlen(device_info->wifi.one_key_config.passwd));
    printf("ssid = %s \n",wifi_config.sta.ssid);
    printf("passwd = %s \n",wifi_config.sta.password);
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    s_retry_num = 0;
    ESP_ERROR_CHECK(esp_wifi_start());
}

#endif

    {
        cJSON *firstItem = NULL;
        cJSON *sencondItem = NULL;
        cJSON *thirdItem = NULL;
        firstItem = cJSON_Parse((char *)data);
    if (firstItem)
    {
        sencondItem = cJSON_GetObjectItem(firstItem, "id");
        if(!sencondItem) return 0;
        // printf("id = %s\n", sencondItem->valuestring);
        if(strcmp(sencondItem->valuestring, device_info->id) != 0) return 0;
        sencondItem = cJSON_GetObjectItem(firstItem, "type");
        if(!sencondItem) return 0;
        if(sencondItem->valueint == 3)  // 配网
        {
            sencondItem = cJSON_GetObjectItem(firstItem, "cmd");
            if(!sencondItem) return 0;

            thirdItem = cJSON_GetObjectItem(sencondItem, "ssid");
            if(!thirdItem) return 0;
            memset(device_info->wifi.one_key_config.ssid, 0, 32);
            memcpy(device_info->wifi.one_key_config.ssid, thirdItem->valuestring, strlen(thirdItem->valuestring));
            printf("ssid = %s \n",device_info->wifi.one_key_config.ssid);

            thirdItem = cJSON_GetObjectItem(sencondItem, "passwd");
            if(!thirdItem) return 0;
            memset(device_info->wifi.one_key_config.passwd, 0, 64);
            memcpy(device_info->wifi.one_key_config.passwd, thirdItem->valuestring, strlen(thirdItem->valuestring));
            printf("passwd = %s \n",device_info->wifi.one_key_config.passwd);
            if(get_mqtt_status())
            {
                esp_mqtt_client_stop(client);
                set_mqtt_status(0);
            }
            if (get_wifi_status())
            {
                ESP_ERROR_CHECK(esp_wifi_disconnect());
            }

            set_wifi_status(WIFI_STATUS_WAITING);
            memset(wifi_config.sta.ssid, 0, 32);
            memset(wifi_config.sta.password, 0, 64);
            strncpy((char *)wifi_config.sta.ssid, device_info->wifi.one_key_config.ssid, sizeof(wifi_config.sta.ssid) - 1);
            strncpy((char *)wifi_config.sta.password, device_info->wifi.one_key_config.passwd, sizeof(wifi_config.sta.password) - 1);
            printf("ble set ssid = %s \n",wifi_config.sta.ssid);
            printf("ble set passwd = %s \n",wifi_config.sta.password);
            ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

            set_one_key_config_wifi_status(1);          // 参数已设置完成后再标记改变
            ESP_ERROR_CHECK(esp_wifi_stop());           // 停 WiFi 前，确保 config 数据已更新

            s_retry_num = 0;
            ESP_ERROR_CHECK(esp_wifi_start());          // 重启wifi模块
        }
        else if(sencondItem->valueint == 4)
        {
            sencondItem = cJSON_GetObjectItem(firstItem, "cmd");
            if(!sencondItem) return 0;

            
            char temp[100] = {0}; 
            if(strcmp(sencondItem->valuestring, "sensorVersion") == 0) 
            {
                
                // if(strlen(device_version) < 2)
                // {
                //     sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"type\":4,\"version\":\"version not get yet,pleas wait\"}",
                //                                         device_info->id,
                //                                         device_info->utc.time_stamp);
                // }
                // else
                // {
                //     sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"type\":4,\"version\":\"%s\"}",
                //                                         device_info->id,
                //                                         device_info->utc.time_stamp,
                //                                         device_version);
                // }

                sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"type\":4,\"version\":\"%s\"}",
                                                        device_info->id,
                                                        device_info->utc.time_stamp,
                                                        device_version);
                
                printf("sensorVersion = %s \n",temp);
                esp_ble_gatts_send_indicate(device_info->ble->gatts_if,
                                            device_info->ble->conn_id,
                                            device_info->ble->handle,
                                            strlen((char *)temp), (uint8_t *)temp, false);
            }
        }
        else if(sencondItem->valueint == 18)  /* 查询板端 + SU2 固件版本 */
        {
            char temp[256] = {0};
            const char *esp_ver = device_info->ota.running_version;
            const char *su2_ver = get_sensor_version();

            if (esp_ver == NULL || esp_ver[0] == '\0') {
                esp_ver = INIT_VERSION;
            }
            if (su2_ver == NULL) {
                su2_ver = "";
            }
            snprintf(temp, sizeof(temp),
                     "{\"id\":\"%s\",\"ts\":%d,\"type\":18,\"esp\":\"%s\",\"su2\":\"%s\"}",
                     device_info->id,
                     device_info->utc.time_stamp,
                     esp_ver,
                     su2_ver);
            printf("fwVersion = %s \n", temp);
            esp_ble_gatts_send_indicate(device_info->ble->gatts_if,
                                        device_info->ble->conn_id,
                                        device_info->ble->handle,
                                        (uint16_t)strlen(temp), (uint8_t *)temp, false);
        }
        else if(sencondItem->valueint == 12)
        {
            uint8_t cmd_bin[64] = {0}; 
            // printf("BLE: 12\n");
            sencondItem = cJSON_GetObjectItem(firstItem, "cmd");
            if(!sencondItem) return 0;
            // printf("BLE: sencondItem->valuestring = %s\n",sencondItem->valuestring);

            const char *cmd_str = sencondItem->valuestring;  
            int cmd_len = 0;
            // 每2个字符转换为一个字节
            while (*cmd_str && *(cmd_str + 1) && (cmd_len < 64)) {
                char byte_str[3] = { cmd_str[0], cmd_str[1], '\0' };
                cmd_bin[cmd_len++] = (uint8_t)strtol(byte_str, NULL, 16);
                cmd_str += 2;
            }
            // 将转换后的数据通过队列发送出去
            if (cmd_len > 0 && cmd_bin[0] == 0xAA) 
            {
                // printf("\nble_Rev:"); for(int i=0;i<cmd_len;i++){printf("%02X ",cmd_bin[i]);}printf("\n");

                mqtt_ble_data_parser_cb(cmd_bin);
            }else{
                printf("head error\n");
            }
        }

        
    }
    cJSON_Delete(firstItem);
    }
    return 0;
}

void one_key_config_wifi_task(void *pv)
{
    uint8_t enevt_id;
    char temp[100] = {0};
    while (1)
    {
        if (xQueueReceive(device_info->wifi.one_key_config.xQueue, &enevt_id, portMAX_DELAY))
        {
            switch (enevt_id)
            {
            case wifi_ok:
                sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"type\":3,\"state\":\"wifiOk\"}",
                                                                                    device_info->id,
                                                                                    device_info->utc.time_stamp);
                break;
            case wifi_fail:
                sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"type\":3,\"state\":\"wifiFail\"}",
                                                                                    device_info->id,
                                                                                    device_info->utc.time_stamp);
                break;
            case mqtt_ok:
                sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"type\":3,\"state\":\"mqttOk\"}",
                                                                                    device_info->id,
                                                                                    device_info->utc.time_stamp);                                                               
                break;
            case mqtt_fail:
                sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"type\":3,\"state\":\"mqttFail\"}",
                                                                                    device_info->id,
                                                                                    device_info->utc.time_stamp);
                break;
            default:
                break;
            }

            printf("%s\n",temp);
            if(get_ble_status())
            {
                esp_ble_gatts_send_indicate(device_info->ble->gatts_if,
                                                device_info->ble->conn_id,
                                                device_info->ble->handle,
                                                strlen(temp), (uint8_t *)temp, false);
            }
        }
    }
    vTaskDelete(NULL);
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

/*
#define BLE_RECV_BUF_SIZE 512

void ble_data_parser_task(void *pv)
{
    static char ble_recv_buf[BLE_RECV_BUF_SIZE];
    static size_t ble_recv_len = 0;

    uint8_t temp_data[32]; // 临时存放20字节以内的分段
    int brace_count = 0;

    while (1)
    {
        if (xQueueReceive(device_info->ble->xQueue, temp_data, portMAX_DELAY))
        {
            size_t seg_len = strlen((char *)temp_data);

            // 防止溢出
            if (ble_recv_len + seg_len >= BLE_RECV_BUF_SIZE)
            {
                ble_recv_len = 0;
                brace_count = 0;
                memset(ble_recv_buf, 0, sizeof(ble_recv_buf));
                continue;
            }

            // 追加到缓存
            memcpy(ble_recv_buf + ble_recv_len, temp_data, seg_len);
            ble_recv_len += seg_len;
            ble_recv_buf[ble_recv_len] = '\0';

            // 统计大括号匹配数量
            for (size_t i = 0; i < seg_len; i++)
            {
                if (temp_data[i] == '{') brace_count++;
                else if (temp_data[i] == '}') brace_count--;
            }

            // 如果 brace_count == 0 并且最后一个是 '}'
            if (brace_count == 0 && ble_recv_len > 0 && ble_recv_buf[ble_recv_len - 1] == '}')
            {
                // 完整JSON
                ble_data_parser_cb((uint8_t *)ble_recv_buf);

                // 清空缓冲
                ble_recv_len = 0;
                memset(ble_recv_buf, 0, sizeof(ble_recv_buf));
            }
        }
    }
    vTaskDelete(NULL);
}
*/

/*
//mqtt配置解析
int user_mqtt_data_parser_cb(mmqtt_msg_t *msg)
{
    ESP_LOGI(TAG,"user get data success! from_topic=[%d][%s], msg=[%d][%s].", msg->topic_len, msg->topic, msg->data_len, msg->data);
    if(strstr(msg->topic, user_cli_data_subscribe_topic))
    {
        printf("1111111111111\n");
        cJSON *firstItem = cJSON_Parse((char *)msg->data);
        printf("%s\n",msg->data);
        if(firstItem)
        {
            printf("22222222222222\n");
            cJSON *secondItem = cJSON_GetObjectItem(firstItem, "id");
            if(strstr(secondItem->valuestring, device_info->id))
            {
                printf("33333333333333\n");
                secondItem = cJSON_GetObjectItem(firstItem, "cmd");
                if(strstr(secondItem->valuestring, "queryReport"))
                {
                    printf("444444444444\n");
                    // char get_report_cmd2[] = "report 0";
                    // set_bc(device_info->utc.time_stamp, get_report_cmd2, 0, NULL, NULL, NULL);
                }
            }
            cJSON_Delete(firstItem);
        }
    }
    return 0;
}

//mqtt接收topic
void mqtt_data_parser_task(void *pv)
{
    mmqtt_msg_t *recv_msg = (mmqtt_msg_t *)malloc(sizeof(mmqtt_msg_t));
        
    while (1)
    {   
        memset(recv_msg, 0, sizeof(mmqtt_msg_t));
        if (xQueueReceive(device_info->aliyun.xQueue, recv_msg, portMAX_DELAY))
        {
            // printf("device_info->aliyun.msg.data = %s\n",(char *)device_info->aliyun.msg.data);
            printf("topic len: %d  data len: %d\r\n", recv_msg->topic_len, recv_msg->data_len);
            user_mqtt_data_parser_cb(recv_msg);
        }
    }

    free(recv_msg);
    vTaskDelete(NULL);
}

*/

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

/* esp_mqtt_client_publish 内部有 API 锁，可多任务调用；不再看 mqtt_send_mutex，避免报告包被静默丢弃 */
static void sleep_report_publish(const char *json)
{
    if (get_mqtt_status()) {
        esp_mqtt_client_publish(client, user_sleep_data_publish_topic, json, strlen(json), 0, 0);
    }
}

void report_to_aliyun(uint8_t type, uint8_t *value, uint16_t len, const char *report_name)
{
    if (!value || len == 0) return;
    uint16_t one_packet_len = 200;   //256;  //128;    //64;   //修改
    uint16_t packet_num = len / one_packet_len;
    uint16_t i,j;
    cJSON *firstItem = NULL, *secondItem = NULL, *thirdItem = NULL;
    char *p_str = NULL;
    char *json_buff = malloc(1200);     //1024  //修改
    if((len % one_packet_len) != 0)
        packet_num ++;
    printf("%d packet to report_to_aliyun\n", packet_num);
    for(i = 0; i < packet_num; i++)
    {
        printf("i = %d\n",i);
        if((i == (packet_num - 1)) && ((len % one_packet_len) != 0))
        {
            printf("ii = %d\n",i);
            firstItem = cJSON_CreateObject();
            cJSON_AddItemToObject(firstItem,"id",cJSON_CreateString(device_info->id));
            cJSON_AddItemToObject(firstItem,"ts",cJSON_CreateNumber(device_info->utc.time_stamp));
            cJSON_AddItemToObject(firstItem,"type",cJSON_CreateNumber(type));
            cJSON_AddItemToObject(firstItem,"report",cJSON_CreateString(report_name));

            secondItem = cJSON_CreateObject();
            cJSON_AddItemToObject(secondItem,"len",cJSON_CreateNumber(len));
            cJSON_AddItemToObject(secondItem,"allPacket", cJSON_CreateNumber(packet_num));
            cJSON_AddItemToObject(secondItem,"packet", cJSON_CreateNumber(i));
            cJSON_AddItemToObject(secondItem,"packetLen",cJSON_CreateNumber(len % one_packet_len));
            
            thirdItem = cJSON_CreateArray();
            
            for(j = 0; j < len % one_packet_len; j ++)
            {
                cJSON_AddItemToArray(thirdItem, cJSON_CreateNumber(value[i*one_packet_len + j]));
            }
            cJSON_AddItemToObject(secondItem,"value",thirdItem);
            cJSON_AddItemToObject(firstItem,"data",secondItem);
            p_str = cJSON_Print(firstItem);
            if(p_str)
            {
                cJSON_Minify(p_str);
                /* 只打包序号和长度。整包 printf 会把 200 个采样值刷到串口，占住 CPU。 */
                // printf("report put type=%u packet=%u/%u bytes=%u\n",
                //        (unsigned)type, (unsigned)i, (unsigned)packet_num, (unsigned)strlen(p_str));
                sleep_report_publish(p_str);
                free(p_str);                      //一定要记得释放,不然会导致内存泄漏
                p_str = NULL;
            }
            else printf("p_str fail\n");
            cJSON_Delete(firstItem); 
            continue;
        }
        
        printf("i = %d\n",i);
        firstItem = cJSON_CreateObject();
        cJSON_AddItemToObject(firstItem,"id",cJSON_CreateString(device_info->id));
        cJSON_AddItemToObject(firstItem,"ts",cJSON_CreateNumber(device_info->utc.time_stamp));
        cJSON_AddItemToObject(firstItem,"type",cJSON_CreateNumber(type));
        cJSON_AddItemToObject(firstItem,"report",cJSON_CreateString(report_name));

        secondItem = cJSON_CreateObject();
        cJSON_AddItemToObject(secondItem,"len",cJSON_CreateNumber(len));
        cJSON_AddItemToObject(secondItem,"allPacket", cJSON_CreateNumber(packet_num));
        cJSON_AddItemToObject(secondItem,"packet", cJSON_CreateNumber(i));
        cJSON_AddItemToObject(secondItem,"packetLen",cJSON_CreateNumber(one_packet_len));
        
        thirdItem = cJSON_CreateArray();
        
        for(j = 0; j < one_packet_len; j ++)
        {
            cJSON_AddItemToArray(thirdItem, cJSON_CreateNumber(value[i*one_packet_len + j]));
        }

        cJSON_AddItemToObject(secondItem,"value",thirdItem);
        cJSON_AddItemToObject(firstItem,"data",secondItem);
        memset(json_buff, 0, 1200);     //1024
        cJSON_PrintPreallocated(firstItem, json_buff, 1200, 1);   //1024
        /* 只打包序号和长度。整包 printf 会把 200 个采样值刷到串口，占住 CPU。 */
        // printf("report put type=%u packet=%u/%u bytes=%u\n",
        //        (unsigned)type, (unsigned)i, (unsigned)packet_num, (unsigned)strlen(json_buff));
        sleep_report_publish(json_buff);
        
        cJSON_Delete(firstItem); 
    }
    free(json_buff);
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

static void report_up_enqueue(uint8_t type, const uint8_t *data, uint16_t len)
{
    report_up_job_t job = { .type = type, .len = len };

    if (s_report_up_queue == NULL || data == NULL || len == 0) {
        return;
    }
    job.data = malloc(len + 1);
    if (job.data == NULL) {
        printf("report_up: malloc fail type=%u len=%u\n", type, len);
        return;
    }
    memcpy(job.data, data, len);
    job.data[len] = '\0';
    strlcpy(job.report, json_report_name, sizeof(job.report));
    if (xQueueSend(s_report_up_queue, &job, 0) != pdTRUE) {
        printf("report_up: queue full, drop type=%u\n", type);
        free(job.data);
    }
}

#define REPORT_TYPE_LAST        0x0c    /* 完整报告的最后一段 */

static volatile bool s_report_up_busy = false;      /* report_up_task 正在处理一段 */
static volatile bool s_report_last_done = false;    /* 当前报告的最后一段已上报 */

static void report_up_task(void *pv)
{
    report_up_job_t job;

    while (1) {
        if (xQueueReceive(s_report_up_queue, &job, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        s_report_up_busy = true;
        if (job.type == REPORT_TYPE_SUMMARY) {
            sleep_report_publish((const char *)job.data);
        } else {
            report_to_aliyun(job.type, job.data, job.len, job.report);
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
void single_cmd_parse(uint8_t *value, uint16_t len, uint8_t type)
{
    qs_ret_code_t ret;
    qs_pb_msg_sensor_5sec_info *m_5s_pb_msg_de;//5s数据 d
    qs_pb_msg_sensor_1min_info *m_60s_pb_msg_de;//1min数据  e
    qs_pb_msg_cli_command *m_cli_command_de;//命令数据 4
    qs_pb_msg_sleep_cycle_repo *m_sleep_cycle_pb_msg_de;//综合数据 5
    qs_pb_msg_state_raw_data *m_state_pb_msg_de;//睡眠分期  6
    qs_pb_msg_heartbeat_raw_data *m_heartbeat_pb_msg_de;//心率  7
    qs_pb_msg_breathrate_raw_data *m_breathrate_pb_msg_de;//呼吸率  8
    qs_pb_msg_movement_raw_data *m_movement_pb_msg_de;//体动    9
    qs_pb_msg_snore_raw_data *m_snore_pb_msg_de;//打鼾  a
    qs_pb_msg_sbp_raw_data *m_sbp_pb_msg_de;//收缩压    b
    qs_pb_msg_dbp_raw_data *m_dbp_pb_msg_de;//舒张压    c
    qs_pb_msg_sleep_apnea_info *m_sa_pb_msg_de;//睡眠呼吸暂停 f
    

    char send_json_value[1024] = {0};
    printf("report %d\n",type);
    switch (type)
    {
    case 0x04:
    printf("report %d\n",type);
        m_cli_command_de = (qs_pb_msg_cli_command *)malloc(sizeof(qs_pb_msg_cli_command));
        memset(m_cli_command_de, 0, sizeof(qs_pb_msg_cli_command));
        ret = qs_pb_cli_command_decode((char *)value, len, m_cli_command_de);
        if(ret == QS_SUCCESS)
        {
            if(strstr(m_cli_command_de->command, "list updata") != NULL){
                printf("get list updata cil\n");
                //set_mode_flag_config(0);
                // set_bc(device_info->utc.time_stamp, m_cli_command_de->command, 1, 0, device_info->id, 200);
            }
           /*
                else if{strstr(m_cli_command_de->command, "hello") != NULL
                    set_bc(device_info->utc.time_stamp, "set addr 3", 1, 0, return_value, 200);
                    printf("get hello and set addr 3\n");
                }
            */
            printf("在再再在 cli_command_de cmd = %s\n",m_cli_command_de->command);
        }
        free(m_cli_command_de);
        break;
    case 0x05:
    printf("report %d\n",type);
        m_sleep_cycle_pb_msg_de = (qs_pb_msg_sleep_cycle_repo *)malloc(sizeof(qs_pb_msg_sleep_cycle_repo));
        memset(m_sleep_cycle_pb_msg_de, 0, sizeof(qs_pb_msg_sleep_cycle_repo));
        ret = qs_pb_sleep_cycle_repo_decode((char *)value, len, m_sleep_cycle_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            //printf("sleep_cycle_len = %d\n",m_sleep_cycle_pb_msg_de->cal_result);
        
            memset(send_json_value,0,1024);
            sprintf(send_json_value,"{\"id\":\"%s\",\"ts\":%d,\"type\":5,\"report\":\"%s\",\"data\":{\"calResult\":%d,\"startTime\":%d,\"totalSleepTime\":%d,\"sleepEfficiency\":%d,\"sleepQuality\":%d,\"turnoverTimes\":%d,\"sleepLatency\":%d,\"offBedTimes\":%d,\"cRSD\":%d,\"slop1\":%d,\"slop2\":%d,\"osaTimes\":%d,\"avgSA\":%d,\"maxSA\":%d}}",
                                                                                                        device_info->id,
                                                                                                        device_info->utc.time_stamp,
                                                                                                        json_report_name,
                                                                                                        m_sleep_cycle_pb_msg_de->cal_result,
                                                                                                        m_sleep_cycle_pb_msg_de->start_time,
                                                                                                        m_sleep_cycle_pb_msg_de->total_sleep_time,
                                                                                                        m_sleep_cycle_pb_msg_de->sleep_efficiency,
                                                                                                        m_sleep_cycle_pb_msg_de->sleep_quality,
                                                                                                        m_sleep_cycle_pb_msg_de->turnover_times,
                                                                                                        m_sleep_cycle_pb_msg_de->sleep_latency,
                                                                                                        m_sleep_cycle_pb_msg_de->off_bed_times,
                                                                                                        m_sleep_cycle_pb_msg_de->cRSD,
                                                                                                        m_sleep_cycle_pb_msg_de->slop1,
                                                                                                        m_sleep_cycle_pb_msg_de->slop2,
                                                                                                        m_sleep_cycle_pb_msg_de->oSA_times,
                                                                                                        m_sleep_cycle_pb_msg_de->Ave_SA_time,
                                                                                                        m_sleep_cycle_pb_msg_de->Longest_SA_time
                                                                                                        );
           //  printf("%s\n",send_json_value);
            report_up_enqueue(REPORT_TYPE_SUMMARY, (uint8_t *)send_json_value, strlen(send_json_value));
        }
        free(m_sleep_cycle_pb_msg_de);
        break;
    case 0x06:
    printf("report %d\n",type);
        m_state_pb_msg_de = (qs_pb_msg_state_raw_data *)malloc(sizeof(qs_pb_msg_state_raw_data));
        memset(m_state_pb_msg_de, 0, sizeof(qs_pb_msg_state_raw_data));
        ret = qs_pb_state_raw_data_decode((char *)value, len, m_state_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("state_len = %d\n",m_state_pb_msg_de->data_len);
            report_up_enqueue(type, m_state_pb_msg_de->data, m_state_pb_msg_de->data_len);
        }

        free(m_state_pb_msg_de);
        break;
    case 0x07:
    printf("report %d\n",type);
        m_heartbeat_pb_msg_de = (qs_pb_msg_heartbeat_raw_data *)malloc(sizeof(qs_pb_msg_heartbeat_raw_data));
        memset(m_heartbeat_pb_msg_de, 0, sizeof(qs_pb_msg_heartbeat_raw_data));
        ret = qs_pb_heartbeat_raw_data_decode((char *)value, len, m_heartbeat_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("heartbeat_len = %d\n",m_heartbeat_pb_msg_de->data_len);
            report_up_enqueue(type, m_heartbeat_pb_msg_de->data, m_heartbeat_pb_msg_de->data_len);
        }

        free(m_heartbeat_pb_msg_de);
        break;
    case 0x08:
    printf("report %d\n",type);
        m_breathrate_pb_msg_de = (qs_pb_msg_breathrate_raw_data *)malloc(sizeof(qs_pb_msg_breathrate_raw_data));
        memset(m_breathrate_pb_msg_de, 0, sizeof(qs_pb_msg_breathrate_raw_data));
        ret = qs_pb_breathrate_raw_data_decode((char *)value, len, m_breathrate_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("breathrate_len = %d\n",m_breathrate_pb_msg_de->data_len);
            report_up_enqueue(type, m_breathrate_pb_msg_de->data, m_breathrate_pb_msg_de->data_len);
        }

        free(m_breathrate_pb_msg_de);
        break;
    case 0x09:
    printf("report %d\n",type);
        m_movement_pb_msg_de = (qs_pb_msg_movement_raw_data *)malloc(sizeof(qs_pb_msg_movement_raw_data));
        memset(m_movement_pb_msg_de, 0, sizeof(qs_pb_msg_movement_raw_data));
        ret = qs_pb_movement_raw_data_decode((char *)value, len, m_movement_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("movemen_len = %d\n",m_movement_pb_msg_de->data_len);
            report_up_enqueue(type, m_movement_pb_msg_de->data, m_movement_pb_msg_de->data_len);
        }

        free(m_movement_pb_msg_de);
        break;
    case 0x0a:
    printf("report %d\n",type);
        m_snore_pb_msg_de = (qs_pb_msg_snore_raw_data *)malloc(sizeof(qs_pb_msg_snore_raw_data));
        memset(m_snore_pb_msg_de, 0, sizeof(qs_pb_msg_snore_raw_data));
        ret = qs_pb_snore_raw_data_decode((char *)value, len, m_snore_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("snore_len = %d\n",m_snore_pb_msg_de->data_len);
            report_up_enqueue(type, m_snore_pb_msg_de->data, m_snore_pb_msg_de->data_len);
        }
 
        free(m_snore_pb_msg_de);
        break;
    case 0x0b:
    printf("report %d\n",type);
        m_sbp_pb_msg_de = (qs_pb_msg_sbp_raw_data *)malloc(sizeof(qs_pb_msg_sbp_raw_data));
        memset(m_sbp_pb_msg_de, 0, sizeof(qs_pb_msg_sbp_raw_data));
        ret = qs_pb_sbp_raw_data_decode((char *)value, len, m_sbp_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("sbp_len = %d\n",m_sbp_pb_msg_de->data_len);
            report_up_enqueue(type, m_sbp_pb_msg_de->data, m_sbp_pb_msg_de->data_len);
        }

        free(m_sbp_pb_msg_de);
        break;
    case 0x0c:
    printf("report %d\n",type);
        m_dbp_pb_msg_de = (qs_pb_msg_dbp_raw_data *)malloc(sizeof(qs_pb_msg_dbp_raw_data));
        memset(m_dbp_pb_msg_de, 0, sizeof(qs_pb_msg_dbp_raw_data));
        ret = qs_pb_dbp_raw_data_decode((char *)value, len, m_dbp_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("dbp_len = %d\n",m_dbp_pb_msg_de->data_len);
            report_up_enqueue(type, m_dbp_pb_msg_de->data, m_dbp_pb_msg_de->data_len);
        }
  
        free(m_dbp_pb_msg_de);
        break;
    case 0x0d:
        m_5s_pb_msg_de = (qs_pb_msg_sensor_5sec_info *)malloc(sizeof(qs_pb_msg_sensor_5sec_info));
        memset(m_5s_pb_msg_de, 0, sizeof(qs_pb_msg_sensor_5sec_info));
        printf("5s: 单帧 \n");
        //  for (uint8_t i = 0; i < len; i++)
        //  {
        //      printf("%x ", value[i]);
        //  }
        ret = qs_pb_sensor_5sec_info_decode((char *)value, len, m_5s_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            /*
            for (uint8_t i = 0; i < 12; i++)
            {
                printf("%x ", m_5s_pb_msg_de->status[i]);
            }
            printf("\n\r");
            */
            if(get_5s_flag == false)
            {
                get_5s_flag = true;
            }
            memcpy(user_5s_sensor_info, m_5s_pb_msg_de, sizeof(qs_pb_msg_sensor_5sec_info));
            realtime_up_notify(REALTIME_EVT_5S);
        }
        free(m_5s_pb_msg_de);
        break;
    case 0x0e:
        m_60s_pb_msg_de = (qs_pb_msg_sensor_1min_info *)malloc(sizeof(qs_pb_msg_sensor_1min_info));
        memset(m_60s_pb_msg_de, 0, sizeof(qs_pb_msg_sensor_1min_info));
        printf("60s:单帧");
        // for (uint8_t i = 0; i < len; i++)
        // {
        //     printf("%x ", value[i]);
        // }
        printf("\n\r");
        ret = qs_pb_sensor_1min_info_decode((char *)value, len, m_60s_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            // printf("device_id = %s\n",m_60s_pb_msg_de->device_id);
            // printf("timestamp = %d\n",m_60s_pb_msg_de->timestamp);
            // printf("heartbeat = %d\n",m_60s_pb_msg_de->heartbeat);
            // printf("breath_rate = %d\n",m_60s_pb_msg_de->breath_rate);
            // printf("\n\r"); 
            memcpy(user_60s_sensor_info, m_60s_pb_msg_de, sizeof(qs_pb_msg_sensor_1min_info));
            realtime_up_notify(REALTIME_EVT_60S);
        }
        free(m_60s_pb_msg_de);
        break;
    case 0x0f:
        // printf("report %d\n",type);
        m_sa_pb_msg_de = (qs_pb_msg_sleep_apnea_info *)malloc(sizeof(qs_pb_msg_sleep_apnea_info));
        memset(m_sa_pb_msg_de, 0, sizeof(qs_pb_msg_sleep_apnea_info));
        printf("sleep_apnea:单帧 \n\r");
        ret = qs_pb_sleep_apnea_info_decode((char *)value, len, m_sa_pb_msg_de);
        if(ret == QS_SUCCESS)
        {
            printf("device_id = %s\n",m_sa_pb_msg_de->device_id);
            printf("timestamp = %d\n",m_sa_pb_msg_de->timestamp);
            printf("sequence =  %d\n",m_sa_pb_msg_de->sequence);
            printf("status_flag = %d\n",m_sa_pb_msg_de->status_flag);
            // memcpy(user_sa_sensor_info, m_sa_pb_msg_de, sizeof(qs_pb_msg_sleep_apnea_info));
            memset(send_json_value,0,1024);
            sprintf((char *)send_json_value,"{\"id\":\"%s\",\"ts\":%d,\"type\":15,\"data\":{\"status_flag\":%d}}",
                                                                                            device_info->id,
                                                                                            device_info->utc.time_stamp,
                                                                                            m_sa_pb_msg_de->status_flag);
            printf("%s\n",send_json_value);
            if(get_mqtt_status())
            {
                if(mqtt_send_mutex == true)
                {
                    mqtt_send_mutex = false;
                    printf("MQTT 发送呼吸暂停数据 \n\r");
                    esp_mqtt_client_publish(client, user_sa_data_publish_topic, (char *)send_json_value, strlen((char *)send_json_value), 0, 0);
                    mqtt_send_mutex = true;
                }
            }
            if(get_ble_status())
            {
                printf("ble 发送呼吸暂停数据 \n\r");
                esp_ble_gatts_send_indicate(device_info->ble->gatts_if,
                                            device_info->ble->conn_id,
                                            device_info->ble->handle,
                                            strlen(send_json_value), (uint8_t *)send_json_value, false);
            }
            printf("发生了呼吸暂停事件，并上报结束！\n\r");
        }
        free(m_sa_pb_msg_de);
        break;
    default:
        break;
    }
    
}

/* ---------- SU2 串口：拆帧、拼多帧、CLI 收发在 su2_link.c，这里只处理业务 ---------- */
static volatile bool s_sensor_id_learned = false;

/* 传感器上行帧 [9..18] 是设备号。接收任务里只记下来，set addr 3 / set mode 4 由 report_sync_task 发 */
static void su2_on_frame(const uint8_t *frame, uint16_t frame_len)
{
    if (devic_id_flag != 0 || s_sensor_id_learned || frame_len < 19) {
        return;
    }
    memcpy(device_id, &frame[9], 10);
    su2_link_set_device_id(device_id);
    printf("devic_id finish device_id = %s\n", device_id);
    s_sensor_id_learned = true;
}

/* 学到设备号后初始化传感器，完成后才置 devic_id_flag，utc_get_task 再接着发 set rtc / version */
static void sensor_link_init_poll(void)
{
    char rsp[64];

    if (!s_sensor_id_learned) {
        return;
    }
    s_sensor_id_learned = false;
    su2_cli_exec("set addr 3", rsp, sizeof(rsp), 300);
    printf("set addr 3 = %s\n", rsp);
    su2_cli_exec("set mode 4", rsp, sizeof(rsp), 300);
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
        // LED指示灯控制：WiFi连接时红灯亮，绿灯灭；未连接时相反
        gpio_set_level(LED_RED, (device_info->wifi.flag == 1) ? 1 : 0);
        gpio_set_level(LED_GREEN, (device_info->wifi.flag == 1) ? 0 : 1);

        // 打鼾检测逻辑
        snoring_detection_func();

        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
}

// 参数显示任务（仅用于调试，量产时可注释）
void data_display_task(void *pv)
{
    while(1)
    {
        ESP_LOGI(TAG, "/*======111=====================data display==========================*/");

        ESP_LOGI(TAG, "heap_size:%d,version:%s,id:%s,dataUpOn %d,sleepUping %d,sensorOta %d,current_report:%s",esp_get_free_heap_size(),device_info->ota.running_version,
                                                                                                device_info->id,device_info->data_up_switch,
                                                                                                sleep_up_flag,
                                                                                                sensor_upgrade_flag,
                                                                                                device_info->report);
        ESP_LOGI(TAG, "5s-->num:%d\tstatus:[%d][%d][%d][%d][%d]\theart:%d\tbreath:%d dev-time:%d id:%s",user_5s_sensor_info->sequence, user_5s_sensor_info->status[0],
                                                                                                user_5s_sensor_info->status[1],
                                                                                                user_5s_sensor_info->status[2],
                                                                                                user_5s_sensor_info->status[3],
                                                                                                user_5s_sensor_info->status[4],
                                                                                                user_5s_sensor_info->heartbeat,
                                                                                                user_5s_sensor_info->breathRate,user_5s_sensor_info->timestamp,user_5s_sensor_info->device_id); //test 
        ESP_LOGI(TAG, "60s-->num:%d\ton_off_bed:%d\theart:%d\tbreath:%d\tMmin:%d\tMmean:%d\tNSD:%d\tNpd:%d\tSBP:%d\tDBP:%d", 
                                                                                                user_60s_sensor_info->sequence, 
                                                                                                user_60s_sensor_info->on_off_bed,
                                                                                                user_60s_sensor_info->heartbeat,
                                                                                                user_60s_sensor_info->breath_rate,
                                                                                                user_60s_sensor_info->Mmin,
                                                                                                user_60s_sensor_info->Mmean,
                                                                                                user_60s_sensor_info->NSD,
                                                                                                user_60s_sensor_info->Npd,
                                                                                                user_60s_sensor_info->SBP,
                                                                                                user_60s_sensor_info->DBP);

        ESP_LOGI(TAG, "wifi:%d\tmqtt:%d\tble:%d\ttime:%d\tbc_device_id:%d",device_info->wifi.flag, device_info->aliyun.flag,device_info->ble->flag,device_info->utc.flag,devic_id_flag);
        if(device_info->utc.flag)
        {
            ESP_LOGI(TAG, "%d-%02d-%02d %02d:%02d:%02d  %02d %d", human_year ,human_mon, ti.tm_mday, ti.tm_hour, ti.tm_min, ti.tm_sec , ti.tm_wday, device_info->utc.time_stamp);
        }

        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
}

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

    /*
     * 不能 uart_read_bytes(..., RX_BUF_SIZE, 800ms)：IDF 会等到凑满 length 或超时。
     * ACK 只有约 20~30 字节，结果每包都空等满 timeout（1000 包 ≈ 13 分钟）。
     * SU3 用 RX 任务+信号量，ACK 一到就返回；这里按「有多少读多少」轮询。
     */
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

uint32_t find_report_time(char *report_name, uint8_t len)
{
    uint32_t report_tim;
    // printf("%s\n", report_name);
    struct tm stm;  
    int iY, iM, iD, iH, iMin, iS;  
    if (len < 23) {
        printf("Invalid report format: Length is too short.\n");
        return 0;           // 返回默认值，表示格式错误
    }
    memset(&stm, 0, sizeof(stm));  
    iY =    atoi(report_name + len - 23);
    // printf("iY = %d\n",iY);  
    iM =    atoi(report_name + len - 18); 
    // printf("iM = %d\n",iM);  
    iD =    atoi(report_name + len - 15);
    // printf("iD = %d\n",iD);   
    iH =    atoi(report_name + len - 12);
    // printf("iH = %d\n",iH);   
    iMin =  atoi(report_name + len - 9); 
    // printf("iMin = %d\n",iMin);  
    iS =    atoi(report_name + len - 6);  
    // printf("iS = %d\n",iS);  
        // 简单校验：确保日期和时间的字段有效
    if (iY < 1900 || iM < 1 || iM > 12 || iD < 1 || iD > 31 || 
        iH < 0 || iH > 23 || iMin < 0 || iMin > 59 || iS < 0 || iS > 59) {
        printf("Invalid time values in report: %d-%d-%d %d:%d:%d\n", iY, iM, iD, iH, iMin, iS);
        return 0; // 返回默认值，表示解析失败
    }
    memset(&stm, 0, sizeof(stm));
    stm.tm_year=iY-1900;  
    stm.tm_mon=iM-1;  
    stm.tm_mday=iD;  
    stm.tm_hour=iH;  
    stm.tm_min=iMin;  
    stm.tm_sec=iS;  

    /*printf("%d-%0d-%0d %0d:%0d:%0d\n", iY, iM, iD, iH, iMin, iS);*/   //标准时间格式例如：2016:08:02 12:12:30
    report_tim = (uint32_t)mktime(&stm);
    if (report_tim <= 1262304000UL || report_tim >= 2147483647UL){
        return 0; 
    }
    
    return report_tim;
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

static void report_save_cursor(const char *report_name)
{
    nvs_handle h;

    strlcpy(device_info->report, report_name, sizeof(device_info->report));
    if (nvs_open("config_cfg", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_str(h, "report", report_name);
    nvs_commit(h);
    nvs_close(h);
}

static void report_publish_header(const char *report_name)
{
    char json[160];

    snprintf(json, sizeof(json), "{\"id\":\"%s\",\"ts\":%d,\"type\":4,\"report\":\"%s\",\"data\":\"%s\"}",
             device_info->id, device_info->utc.time_stamp, report_name, report_name);
    sleep_report_publish(json);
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
    snprintf(cmd, sizeof(cmd), "report %d", report_index);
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

/* 发 list，比 NVS 记录新的报告逐份补传；NVS 为 NONE 时全部补传；报告名里解析不出时间的跳过 */
static void report_sync_new(void)
{
    char list[1024];
    char names[REPORT_LIST_MAX][REPORT_NAME_MAX];
    uint32_t last_ts = 0;
    int count;

    if (su2_cli_exec("list", list, sizeof(list), 1000) != ESP_OK) {
        printf("list no reply\n");
        return;
    }
    printf("report list:\n%s\n", list);
    if (strstr(list, "NONE")) {
        printf("no report\n");
        return;
    }
    count = report_parse_list(list, names, REPORT_LIST_MAX);
    if (strstr(device_info->report, "NONE") == NULL) {
        last_ts = find_report_time(device_info->report, strlen(device_info->report));
    }
    printf("report list=%d, last=%s\n", count, device_info->report);

    for (int i = 0; i < count; i++) {
        uint32_t ts = find_report_time(names[i], strlen(names[i]));

        if (ts == 0 || ts <= last_ts) {
            continue;
        }
        report_publish_header(names[i]);
        report_save_cursor(names[i]);
        report_fetch(names[i], atoi(names[i]));
        last_ts = ts;
        report_cli_up();    /* 两份之间穿插处理云端 report N，不必等整批补传完 */
    }
}

static bool report_sync_ready(void)
{
    return device_info->utc.flag && get_5s_flag && get_wifi_status() && get_mqtt_status()
           && device_info->data_up_switch && !ota_now_flag && !sensor_upgrade_flag;
}

/* 常驻任务：每秒检查一次传感器是否需要初始化、云端 report N；开机 35s 后、之后每 10 分钟或收到 set mode 0 时补传 */
static void report_sync_task(void *pv)
{
    TickType_t next_sync = xTaskGetTickCount() + pdMS_TO_TICKS(REPORT_FIRST_SYNC_MS);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        sensor_link_init_poll();
        report_cli_up();
        if (get_mode_flag_config() != 0 && (int32_t)(xTaskGetTickCount() - next_sync) < 0) {
            continue;
        }
        if (!report_sync_ready()) {
            next_sync = xTaskGetTickCount() + pdMS_TO_TICKS(REPORT_RETRY_MS);
            continue;
        }
        set_mode_flag_config(2);
        report_sync_new();
        next_sync = xTaskGetTickCount() + pdMS_TO_TICKS(REPORT_SYNC_PERIOD_MS);
    }
}

//utc 获取任务
void utc_get_task(void *pv)
{
    static uint8_t utc_first_flag = 1;
    static char time_stamp_to_string[20] = {0};
    static char set_rtc_cmd[100] = {0};
    static char return_value[100] = {0};  
    static char get_version_cmd[] = "version";  
    if(utc_first_flag)
    {
        utc_first_flag=0;

        /* SNTP/MQTT 已在 use_wifi GOT_IP → start_sntp_once → on_sntp_synced 中完成 */
        while (device_info->utc.flag == false) {
            vTaskDelay(200 / portTICK_PERIOD_MS);
        }
        if (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED) {
            printf("[UTC] SNTP 同步失败 or 未完成\n");
            vTaskDelay(5000 / portTICK_PERIOD_MS);
            esp_restart();
        } else {
            printf("[UTC] SNTP 同步成功\n");
        }

        /* 等待博创 device_id（串口通信正常） */
        while (devic_id_flag == 0) {
            vTaskDelay(200 / portTICK_PERIOD_MS);
        }
        printf("[UTC] devic_id_flag 同步成功\n");

        time(&now);
        localtime_r(&now, &ti);
        device_info->utc.time_stamp = (uint32_t)(mktime(&ti));
        printf("[UTC] device_info->utc.time_stamp = %d\n", device_info->utc.time_stamp);

        itoa(device_info->utc.time_stamp, time_stamp_to_string, 10);
        sprintf(set_rtc_cmd, "set rtc %s", time_stamp_to_string);
        printf("[UTC] set_rtc_cmd = %s\n", set_rtc_cmd);

        su2_cli_exec(set_rtc_cmd, return_value, sizeof(return_value), 300);
        set_rtc_flag = 1;
        vTaskDelay(1000 / portTICK_PERIOD_MS);
        su2_cli_exec(get_version_cmd, device_version, sizeof(device_version), 300);
        printf("[UTC]  get_version_cmd= %s\n",device_version);
        if (device_version[0] != '\0') {
            sensor_ota_report_version_on_mqtt();
        }
        airbag_report_versions();
    }
    while(1)
    {
/**
调用sntp_init()会立刻请求服务器同步一次时间。
因此，我们需要主动同步时：
先调用sntp_stop()、再调用sntp_init() 即可立刻同步一次时间。
*/
        
        time(&now);
		
		localtime_r(&now, &ti);
        device_info->utc.time_stamp = (uint32_t)(mktime(&ti));

        human_year = ti.tm_year + 1900;
        human_mon  = ti.tm_mon + 1;

		// ti.tm_year = ti.tm_year + 1900;
		// ti.tm_mon = ti.tm_mon + 1;
		device_info->utc.time[0] = human_year;			//年
		device_info->utc.time[1] = human_mon;			//月
		device_info->utc.time[2] = ti.tm_mday ;			//日
		device_info->utc.time[3] = ti.tm_hour ;			//时
		device_info->utc.time[4] = ti.tm_min;			//分
		device_info->utc.time[5] = ti.tm_sec ;			//秒
/*
        // 异常检查
        if (user_5s_sensor_info->timestamp <= 1262304000UL ||  user_5s_sensor_info->timestamp >= 2147483647UL){
            set_rtc_flag = 0;
            printf("[UTC]  重新校正 user_5s_sensor_info->timestamp = %d\n",user_5s_sensor_info->timestamp);
        }
*/
        if(set_rtc_flag == 0)
        {
            while(devic_id_flag == 0)      //等待device_id更新赋值
            {
                vTaskDelay(1000 / portTICK_PERIOD_MS);
            }

            time(&now);
            localtime_r(&now, &ti);
            device_info->utc.time_stamp = (uint32_t)(mktime(&ti));
            itoa(device_info->utc.time_stamp, time_stamp_to_string, 10);
            memset(set_rtc_cmd,0,100);
            sprintf(set_rtc_cmd, "set rtc %s", time_stamp_to_string);
            printf("set_rtc_cmd\n");
            su2_cli_exec(set_rtc_cmd, return_value, sizeof(return_value), 300);
            set_rtc_flag = 1;
            vTaskDelay(100 / portTICK_PERIOD_MS);

            memset(device_version,0,32);
            su2_cli_exec(get_version_cmd, device_version, sizeof(device_version), 300);
            vTaskDelay(100 / portTICK_PERIOD_MS);
            printf("bc version = %s\n",device_version);
            if (device_version[0] != '\0') {
                sensor_ota_report_version_on_mqtt();
            }
            airbag_report_versions();

        }

        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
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
        esp_mqtt_client_enqueue(client, topic, json, strlen(json), 0, 0, true);
    }
    if (get_ble_status()) {
        esp_ble_gatts_send_indicate(device_info->ble->gatts_if,
                                    device_info->ble->conn_id,
                                    device_info->ble->handle,
                                    strlen(json), (uint8_t *)json, false);
    }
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

void twd_task(void *arg)
{
    // 为TWDT添加任务，并检查dwt状态看是否添加
    // esp_task_wdt_add(NULL);
    // esp_task_wdt_status(NULL);
 
    while(1){
        // 每2秒重置一次看门狗
        //CHECK_ERROR_CODE(esp_task_wdt_reset(), ESP_OK);  // 喂狗。注释此行以测试触发TWDT超时
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL); 
}
extern char user_cli_data_publish_topic[100];
void test_task(void *pv)
{
    char device_data[100]={0};
    char temp[2048] = {1};
    while(0)
    {
        char return_value[1024] = {0};
        su2_cli_exec("report", return_value, sizeof(return_value), 1000);
        // printf("%s\n",return_value);
        sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"cmd\":\"%s\",\"back\":\"%s\"}", 
            device_info->id,
            device_info->utc.time_stamp,
            "list",
            return_value);
        printf("%s\n",temp);
        //esp_mqtt_client_publish(client, user_cli_data_publish_topic, (char *)temp, strlen((char *)temp), 0, 0);
        vTaskDelay(5000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
}

void test_task1(void)
{
    char device_data[100]={0};
    char temp[2048] = {0};
    //while(1)
    {
        char return_value[1024] = {0};
        su2_cli_exec("list", return_value, sizeof(return_value), 1000);
        // printf("%s\n",return_value);
        sprintf(temp,"{\"id\":\"%s\",\"ts\":%d,\"cmd\":\"%s\",\"back\":\"%s\"}", 
            device_info->id,
            device_info->utc.time_stamp,
            "list",
            return_value);
        printf("%s\n",temp);
        //esp_mqtt_client_publish(client, user_cli_data_publish_topic, (char *)temp, strlen((char *)temp), 0, 0);
    }
    //vTaskDelete(NULL);
}

TaskHandle_t utc_get_task_handle = NULL;

void M_Ctr(uint8_t data);
#include "driver/gpio.h"
void key_task(void)
{
    static uint8_t s_oldkey_data = 0xff;
    uint8_t key_data;
    while(1)
    {
        key_data = gpio_get_level(13);
        if(s_oldkey_data!=key_data)
        {
            if(key_data)
            {
                M_Ctr(0);
            }else
            {
                M_Ctr(50);
            }
        }
        vTaskDelay(1000 / portTICK_PERIOD_MS);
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
void handle_snore_trigger(bool is_demo)
{
    static uint8_t send_attempts = 0;
    snore_parameters_t *params;
    if (is_demo) {
        params = &snore_parameters_demo;  // 使用演示参数
    } else {
        params = &device_info->snore->snore_parameters;  // 使用正常参数
        if (device_info->snore->enable == 0) {
            device_info->snore->snore_state.triggered_flag = false;
            return;
        }
    }

    // 如果未在干预中，则立即发送缓启动抬升命令,并记录时间
    if (!device_info->snore->snore_state.is_intervening) {
        /* 闹钟指令后 120s 内不执行新打鼾干预 */
        if (snore_blocked_until_s != 0) {
            uint32_t now_s = (uint32_t)(xTaskGetTickCount() / pdMS_TO_TICKS(1000));
            if (now_s < snore_blocked_until_s) {
                if (is_demo) {
                    device_info->snore->snore_state.triggered_flag_demo = false;
                } else {
                    device_info->snore->snore_state.triggered_flag = false;
                }
                return;
            }
        }

        printf("触发打鼾干预%s: triggered = %d, 正在干预: in_progress = %d \r\n", 
               is_demo ? "(演示)" : "", 
               is_demo ? device_info->snore->snore_state.triggered_flag_demo : device_info->snore->snore_state.triggered_flag, 
               device_info->snore->snore_state.is_intervening);

        prepare_mfp_command(KEYS_TYPE_SOFT_START, KEY_MEMORY4, params->pwm, params->tmr);
        mfp_dateSend();
        send_attempts++;
        if (send_attempts >= 3) {
            send_attempts = 0;
            device_info->snore->snore_state.is_intervening = true;
            device_info->snore->snore_state.last_triggered_time_s = device_info->utc.time_stamp;


            // 打鼾干预触发时，上报 MQTT 数据
            char send_json_value[512];
            memset(send_json_value, 0, sizeof(send_json_value));
            
            // 构建 JSON 字符串
            sprintf(send_json_value, "{\"id\":\"%s\",\"ts\":%d,\"type\":16,\"report\":\"snore_param\",\"data\":{"
                                      "\"triggered_flag\":%d,"
                                      "\"triggered_flag_demo\":%d,"
                                      "\"upHoldTime\":%d,"
                                      "\"threshold\":%d,"
                                      "\"threshold5s\":%d,"
                                      "\"pwm\":%d,"
                                      "\"tmr\":%d,"
                                      "\"lastTriggeredTime\":%d,"
                                      "\"isIntervening\":%d}}",             
                                        device_info->id,
                                        device_info->utc.time_stamp,
                                        device_info->snore->snore_state.triggered_flag,                  
                                        device_info->snore->snore_state.triggered_flag_demo,
                                        params->up_hold_time_s,
                                        params->threshold,
                                        params->threshold_5s,
                                        params->pwm,
                                        params->tmr,
                                        device_info->snore->snore_state.last_triggered_time_s,
                                        device_info->snore->snore_state.is_intervening);
            
            printf("上报打鼾干预数据: %s\n", send_json_value);

            // MQTT 发送
            if (get_mqtt_status()) {
                if (mqtt_send_mutex == true) {
                    mqtt_send_mutex = false;
                    esp_mqtt_client_publish(client, mc_cli_data_publish_topic, (char *)send_json_value, strlen((char *)send_json_value), 0, 0);
                    mqtt_send_mutex = true;
                }
            }
        }
    } else {
        // 如果已经触发，则等到冷却时间后再发送缓启动降下命令
        uint32_t up_hold_time = is_demo ? snore_parameters_demo.up_hold_time_s : device_info->snore->snore_parameters.up_hold_time_s;

        if ((device_info->utc.time_stamp - device_info->snore->snore_state.last_triggered_time_s) >= up_hold_time) {
            printf("打鼾干预结束%s: triggered = %d, 正在干预: in_progress = %d \r\n", 
                is_demo ? "(演示)" : "", 
                is_demo ? device_info->snore->snore_state.triggered_flag_demo : device_info->snore->snore_state.triggered_flag, 
                device_info->snore->snore_state.is_intervening);

            prepare_mfp_command(KEYS_TYPE_SOFT_START, KEY_ALLFATE, params->pwm, params->tmr);
            mfp_dateSend();

            // 清除打鼾事件标志，结束本次打鼾干预
            send_attempts++;
            if (send_attempts >= 3) {
                device_info->snore->snore_state.is_intervening = false;
                if (is_demo) {
                    device_info->snore->snore_state.triggered_flag_demo = false;
                } else {
                    device_info->snore->snore_state.triggered_flag = false;
                }
                send_attempts = 0;

                // 打鼾干预触发时，上报 MQTT 数据
                char send_json_value[512];
                memset(send_json_value, 0, sizeof(send_json_value));
                
                // 构建 JSON 字符串
                sprintf(send_json_value, "{\"id\":\"%s\",\"ts\":%d,\"type\":16,\"report\":\"snore_param\",\"data\":{"
                                        "\"triggered_flag\":%d,"
                                        "\"triggered_flag_demo\":%d,"
                                        "\"upHoldTime\":%d,"
                                        "\"threshold\":%d,"
                                        "\"threshold5s\":%d,"
                                        "\"pwm\":%d,"
                                        "\"tmr\":%d,"
                                        "\"lastTriggeredTime\":%d,"
                                        "\"isIntervening\":%d}}",             
                                        device_info->id,
                                        device_info->utc.time_stamp,
                                        device_info->snore->snore_state.triggered_flag,                  
                                        device_info->snore->snore_state.triggered_flag_demo,
                                        params->up_hold_time_s,
                                        params->threshold,
                                        params->threshold_5s,
                                        params->pwm,
                                        params->tmr,
                                        device_info->snore->snore_state.last_triggered_time_s,
                                        device_info->snore->snore_state.is_intervening);
                
                printf("上报打鼾干预数据(结束): %s\n", send_json_value);

                // MQTT 发送
                if (get_mqtt_status()) {
                    if (mqtt_send_mutex == true) {
                        mqtt_send_mutex = false;
                        esp_mqtt_client_publish(client, mc_cli_data_publish_topic, (char *)send_json_value, strlen((char *)send_json_value), 0, 0);
                        mqtt_send_mutex = true;
                    }
                }

            }
        }
    }
}

void syncPacket_to_hex_str(const void* packet, size_t size, char* out_buf, size_t buf_size) {
    const uint8_t* data = (const uint8_t*)packet;
    char* p = out_buf;

    for (size_t i = 0; i < size && (p - out_buf) < buf_size - 4; i++) {
        p += snprintf(p, buf_size - (p - out_buf), "%02X ", data[i]);
    }
    *p = '\0';
/*
        const uint8_t* data = (const uint8_t*)packet;
    char* p = out_buf;

    for (size_t i = 0; i < size && (p - out_buf) < buf_size - 3; i++) {
        p += snprintf(p, buf_size - (p - out_buf), "%02X", data[i]);  // 去掉 "%02X " 中的空格
    }
    *p = '\0';
*/
}

/*
* <设备-APP> 主控盒数据上报函数（蓝牙）
*/
void ble_up_controlbox_data(uint8_t up_type) {
    static char json_buf[512];
    static char hex_str[256];
    uint16_t raw_len = 0;
    
    // 从独立的解析缓冲区读取数据（带线程安全保护）
    if (g_MFP_Parsed_Mutex != NULL && 
        xSemaphoreTake(g_MFP_Parsed_Mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        
        raw_len = g_MFP_Parsed_Len;
        
        if (raw_len > 0 && raw_len <= sizeof(g_MFP_Parsed_Frame)) {
            syncPacket_to_hex_str(g_MFP_Parsed_Frame, raw_len, hex_str, sizeof(hex_str));
        } else {
            ESP_LOGW(TAG, "Invalid parsed packet length: %d", raw_len);
            xSemaphoreGive(g_MFP_Parsed_Mutex);
            return;
        }
        
        xSemaphoreGive(g_MFP_Parsed_Mutex);
    } else {
        ESP_LOGW(TAG, "Failed to acquire mutex for reading parsed data");
        return;
    }

    int len = snprintf(json_buf, sizeof(json_buf),
        "{"
            "\"id\":\"%s\",\"ts\":%d,\"type\":12,"
            "\"data_hex\":\"%s\""
        "}",
        device_info->id, device_info->utc.time_stamp, hex_str);
    
    if (len < 0 || (size_t)len >= sizeof(json_buf)) {
        printf("JSON 构建失败或缓冲区不足\n");
        return;
    }

    // printf("床控上报 type=12 bytes=%u\n", (unsigned)raw_len);

    // BLE上报
    if(get_ble_status() && sensor_upgrade_flag == 0) {
        esp_ble_gatts_send_indicate(device_info->ble->gatts_if,
                                    device_info->ble->conn_id,
                                    device_info->ble->handle,
                                    strlen((char *)json_buf), (uint8_t *)json_buf, false);
    }

    // MQTT上报（只在查询的时候上报）
    if(up_type == 1 && get_mqtt_status()) {
        if(mqtt_send_mutex == true) {
            mqtt_send_mutex = false;
            esp_mqtt_client_publish(client, mc_cli_data_publish_topic, (char *)json_buf, strlen((char *)json_buf), 0, 0);
            mqtt_send_mutex = true;
        }
        // printf("mqtt put hex_str: %s\n", hex_str);
    }
}

/*
* <主控盒-设备> 主控盒数据解析函数 （区分不同主控盒、收到主控盒数据后解析）
*/
void MFP_Cmd(uint8_t cmd, uint8_t up_type)
{
    //static uint32_t last_time = 0;
    //static uint32_t now = 0;
    //now = xTaskGetTickCount();
    // for(int i = 0;i<g_Sync_RX.syncPacket.length +3;i++){printf("%x ",g_Sync_RX.rawData[i]);} printf("\r\n");
    // printf("帧头: %d ,长度: %d ,sizeof(g_Sync_RX.syncPacket): %d \r \n",cmd,g_Sync_RX.syncPacket.length,sizeof(g_Sync_RX.syncPacket));
   
    // if((cmd == 0x07) && ((now - last_time >= pdMS_TO_TICKS(2000))))   // 200ms返回一次主控盒数据                // && (g_Sync_RX.syncPacket.length ==	sizeof(g_Sync_TX.syncPacket) - 3) // 不清楚这里为什么 34 ！= 39-3？
	if(cmd == 0x07) // 收到一帧后直接发送
    {
		ble_up_controlbox_data(up_type);// 蓝牙上报函数
        //last_time = now;
	}else if(cmd == 0x02)                   //  蓝牙查询主控盒数据：0x02  立即响应
    {   
        ble_up_controlbox_data(up_type);  // 蓝牙/mqtt都上报
        //last_time = now;
    }
}

/*
*    <主控盒-设备> MFP接收数据解析函数：帧头、和校验正确则传入主控盒数据解析函数，并在接收到数据后通知发送线程


void mfp_datareceive_handler(uint8_t *p,uint16_t len)
{
    static uint32_t count = 0;
    uint8_t checkSum = 0,checkSum1 = 0;
    memcpy(g_Sync_RX.rawData+count,p,len);
	count += len;  
    //printf("count: %d len: %d g_Sync_RX.Syncdata.length =%x \r\n",count,len,g_Sync_RX.Syncdata.length);
    if(g_Sync_RX.Syncdata.length != 0x3C && g_Sync_RX.Syncdata.length != 0x2C && g_Sync_RX.Syncdata.length != 0x2E && g_Sync_RX.Syncdata.length != 0x36) // 3c 2c
    {           
        count = 0;
    }
    // for(int i = 0;i<count;i++){printf("count:%d: %x ",i,g_Sync_RX.rawData[i]);} printf("\r\n");
    // printf("checkSum: %x checkSum1: %x \r\n",rxCalcCheckSum(),g_Sync_RX.Syncdata.data[g_Sync_RX.Syncdata.length]);
    // printf("count: %d g_Sync_RX.Syncdata.length+3=%d\r\n",count,g_Sync_RX.Syncdata.length+3);
    if( (count != 0) && (count>=g_Sync_RX.Syncdata.length+3))
	{	
		checkSum = rxCalcCheckSum();
		checkSum1 = g_Sync_RX.Syncdata.data[g_Sync_RX.Syncdata.length];
        
		if(checkSum == checkSum1 && g_Sync_RX.rawData[0] != 0)
		{	
            printf("crc ok mfp_send-ready \r\n");
		    count = 0;	
            mfp_queue_pop_send();                     // 接收完成后 发送队列
                // MFP_Cmd(g_Sync_RX.syncPacket.type,0);     // 不主动发送
		}
		else
		{	
            // g_MFPData_t.sync_error.usartCheck_error++;
			count = 0;
		}
	}
}

*/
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

#define MFP_RX_BUF_SIZE 256

typedef struct {
    uint8_t buf[MFP_RX_BUF_SIZE];
    uint16_t count;
} mfp_rx_buffer_t;

static mfp_rx_buffer_t rx_buf = {0};

// 查找有效帧头
static int find_valid_header(const uint8_t *buf, uint16_t count, uint16_t *header_pos)
{
    for (uint16_t i = 0; i < count - 1; i++) {
        uint8_t length = buf[i];
        uint8_t type = buf[i + 1];
        
        // 检查是否为有效的帧头
        if (length >= 5 && length <= 100 && 
            (type == 0x01 || type == 0x02 || type == 0x07)) {
            *header_pos = i;
            return 1; // 找到有效帧头
        }
    }
    return 0; // 未找到有效帧头
}

static uint8_t calc_checksum(const uint8_t *data, uint16_t len)
{
    uint8_t sum = 0xFF;
    for (int i = 0; i < len; i++) sum -= data[i];
    return sum;
}

static void MFP_DataReceive_task(void *arg)
{
    /* Configure parameters of an UART driver,
     * communication pins and install the driver */
    uart_config_t uart_config={
        .baud_rate = 38400,                // 波特率38400
        .data_bits = UART_DATA_8_BITS,                  // 8位数据位
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,          // 无硬件流控制
        .parity = UART_PARITY_EVEN,                     // 偶校验
        .stop_bits = UART_STOP_BITS_1                   // 1位停止位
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
                mfp_datareceive_handler(dtmp,event.size);   // 一次性收完一帧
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
            /*
                uart_get_buffered_data_len(ECHO_UART_PORT_NUM, &buffered_size);
                int pos = uart_pattern_pop_pos(ECHO_UART_PORT_NUM);
                ESP_LOGI(TAG, "[UART PATTERN DETECTED] pos: %d, buffered size: %d", pos, buffered_size);
                if (pos == -1) {
                    // There used to be a UART_PATTERN_DET event, but the pattern position queue is full so that it can not
                    // record the position. We should set a larger queue size.
                    // As an example, we directly flush the rx buffer here.
                    uart_flush_input(ECHO_UART_PORT_NUM);
                } else {
                    uart_read_bytes(ECHO_UART_PORT_NUM, dtmp, pos, 100 / portTICK_PERIOD_MS);
                    uint8_t pat[ECHO_UART_PORT_NUM + 1];
                    memset(pat, 0, sizeof(pat));
                    uart_read_bytes(ECHO_UART_PORT_NUM, pat, ECHO_UART_PORT_NUM, 100 / portTICK_PERIOD_MS);
                    ESP_LOGI(TAG, "read data: %s", dtmp);
                    ESP_LOGI(TAG, "read pat : %s", pat);
                }
            */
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

/*
*  10ms 定时器 

void my_timer_callback(TimerHandle_t xTimer)
{
    if(g_MFPData_t.syncModeSendInterval > 0)
		g_MFPData_t.syncModeSendInterval--;
    
}

void start_10ms_timer()
{
    my_timer = xTimerCreate("myTimer", pdMS_TO_TICKS(TIMER_PERIOD_MS), pdTRUE, NULL, my_timer_callback);
    xTimerStart(my_timer, 0);
}
*/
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


/* 床控命令才打印。主控盒周期状态帧不走这里，避免刷屏。 */
static void bed_cmd_log(const char *tag, const uint8_t *payload, uint8_t len)
{
    uint8_t n = len;
    if (n > 32) {
        n = 32;
    }
    // printf("%s len=%u ", tag, (unsigned)len);
    // for (uint8_t i = 0; i < n; i++) {
    //     printf("%02X ", payload[i]);
    // }
    // printf("\n");
    (void)tag;
    (void)payload;
    (void)n;
}

/*
 *  解析MQTT/BLE 数据包
 *  data: AA010805010100000000f8XX
 */
int mqtt_ble_data_parser_cb(uint8_t *data)
{
    uint32_t key_value = 0;
    if (data[0] == 0xAA)    // 帧头判断
    {
        // 要加入和校验的（现在还没加）
        nvs_handle nvs_config_handler;
        char *send_json_value = NULL;
        // 解析
        switch (data[1])                            
        {
            case 0x00:
                if(data[4] == 0x01)     // 打鼾干预参数查询
                {
                    send_json_value = (char *)malloc(512);
                    if (send_json_value == NULL) {
                        printf("内存分配失败！\n");
                        return -1;
                    }
                    memset(send_json_value, 0, 512);
                    check_stack_space();
                    // 构建 JSON 字符串
                    sprintf(send_json_value, "{\"id\":\"%s\",\"ts\":%d,\"type\":16,\"report\":\"snore_param\",\"data\":{"
                                            "\"triggered_flag\":%d,"
                                            "\"triggered_flag_demo\":%d,"
                                            "\"upHoldTime\":%d,"
                                            "\"threshold\":%d,"
                                            "\"threshold5s\":%d,"
                                            "\"pwm\":%d,"
                                            "\"tmr\":%d,"
                                            "\"lastTriggeredTime\":%d,"
                                            "\"isIntervening\":%d,"
                                            "\"enable\":%d}}",             
                                            device_info->id,
                                            device_info->utc.time_stamp,
                                            device_info->snore->snore_state.triggered_flag,                  
                                            device_info->snore->snore_state.triggered_flag_demo,
                                            device_info->snore->snore_parameters.up_hold_time_s,
                                            device_info->snore->snore_parameters.threshold,
                                            device_info->snore->snore_parameters.threshold_5s,
                                            device_info->snore->snore_parameters.pwm,
                                            device_info->snore->snore_parameters.tmr,
                                            device_info->snore->snore_state.last_triggered_time_s,
                                            device_info->snore->snore_state.is_intervening,
                                            device_info->snore->enable);
                    
                    printf("mqtt put打鼾干预参数: %s\n", send_json_value);

                    // MQTT 发送
                    if (get_mqtt_status()) {
                        if (mqtt_send_mutex == true) {
                            mqtt_send_mutex = false;
                            esp_mqtt_client_publish(client, mc_cli_data_publish_topic, (char *)send_json_value, strlen((char *)send_json_value), 0, 0);
                            mqtt_send_mutex = true;
                        }
                    }
                    if (send_json_value != NULL) {
                        free(send_json_value);
                    }
                }else if(data[4] == 0x02) // 主控盒参数查询
                {
                    // printf("床控查询主控盒\n");
                    MFP_Cmd(data[4],1);
                }else if(data[4] == 0x04) // 闹钟指令控制
                {
                    printf("闹钟指令控制 \r\n");
                    /* APP 下发闹钟指令后，120s 内禁止新的打鼾干预触发（不打断当前干预） */
                    snore_blocked_until_s = (uint32_t)(xTaskGetTickCount() / pdMS_TO_TICKS(1000)) + 120;
                }
                break;

            case 0x01:
                // 提取键值（注意是低字节在前）
                key_value = (data[5] << 24) | (data[6] << 16) | (data[7] << 8) | data[8];
                // printf("床控按键 key=0x%08X\n", (unsigned)key_value);
                // 判断是否为指定键值
                if (key_value == 0x00000040 || key_value == 0x00000008)
                {
                    // 清除打鼾干预状态
                    device_info->snore->snore_state.triggered_flag = false;
                    device_info->snore->snore_state.triggered_flag_demo = false;
                    device_info->snore->snore_state.is_intervening = false;
                    device_info->snore->snore_state.last_triggered_time_s = 0;
                    // printf("床控按键清除打鼾干预\n");
                }
                bed_cmd_log("床控入队", &data[3], data[2]);
                if (!mfp_queue_push(&data[3], data[2], 2)) {
                    // printf("床控入队失败\n");
                }
                break;

            case 0x02:
                printf("演示流程 \r\n");
                snore_parameters_demo.up_hold_time_s = ((uint32_t)data[5] << 24) | ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 8)  | ((uint32_t)data[8]);
                snore_parameters_demo.threshold_5s = data[9];
                snore_parameters_demo.threshold_5s = data[10];
                snore_parameters_demo.pwm = data[11];
                snore_parameters_demo.tmr = data[12];
                
                device_info->snore->snore_state.triggered_flag_demo = true;  // 演示触发标志
                printf("snore_demo: up_hold_time_s = %d, threshold_5s = %d, threshold = %d, pwm = %d, tmr = %d\n",snore_parameters_demo.up_hold_time_s,
                                                                                                snore_parameters_demo.threshold_5s,
                                                                                                snore_parameters_demo.threshold,
                                                                                                snore_parameters_demo.pwm,
                                                                                                snore_parameters_demo.tmr);
                            
                // handle_snore_trigger(device_info->snore->snore_state.triggered_flag_demo);
                break;
                
            case 0x03:
                printf("参数设置 \r\n");
                device_info->snore->snore_parameters.up_hold_time_s = ((uint32_t)data[5] << 24) | ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 8) | ((uint32_t)data[8]);
                device_info->snore->snore_parameters.threshold_5s  = data[9];
                device_info->snore->snore_parameters.threshold     = data[10];       //打鼾包阈值
                device_info->snore->snore_parameters.pwm           = data[11];
                device_info->snore->snore_parameters.tmr           = data[12];
                /* 阈值为 0 视为关闭；下发非 0 阈值才打开干预 */
                device_info->snore->enable = (device_info->snore->snore_parameters.threshold == 0) ? 0 : 1;

                printf("snore: enable = %d, up_hold_time_s = %d, threshold_5s = %d, threshold = %d, pwm = %d, tmr = %d\n",
                                                                                                            device_info->snore->enable,
                                                                                                            device_info->snore->snore_parameters.up_hold_time_s,
                                                                                                            device_info->snore->snore_parameters.threshold_5s,
                                                                                                            device_info->snore->snore_parameters.threshold,
                                                                                                            device_info->snore->snore_parameters.pwm,
                                                                                                            device_info->snore->snore_parameters.tmr);
                                                                                                            
                ESP_ERROR_CHECK(nvs_open("config_cfg", NVS_READWRITE, &nvs_config_handler));                                                                         
                ESP_ERROR_CHECK(nvs_set_blob(nvs_config_handler, "snore_param",  &device_info->snore->snore_parameters, sizeof(snore_parameters_t)));
                ESP_ERROR_CHECK(nvs_set_u8(nvs_config_handler, "snore_en", device_info->snore->enable));
                ESP_ERROR_CHECK(nvs_commit(nvs_config_handler));
                nvs_close(nvs_config_handler);
                break;

            case 0x04:
                printf("床控停止\n");
                mfp_tx_queue_clear();                       // 为了避免溢出导致未收到停止，清空队列
                bed_cmd_log("床控入队", &data[3], data[2]);
                if (!mfp_queue_push(&data[3], data[2], 2)) {
                    // printf("床控入队失败\n");
                }
                break;
            case 0x05:
            printf("停止命令 \r\n");
                mfp_tx_queue_clear();                       // 为了避免溢出导致未收到停止，清空队列
                // mfp_queue_push(&data[3], data[2], 2);       // 将数据放入队列
                break;
            default:
                return -2;
        }
    }
    // check_stack_space();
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

void wifi_check_task(void *pvParameters)
{
     bool need_reconnect = false;

    while (1)
    {
        need_reconnect = false;

        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) != ESP_OK) {
            ESP_LOGW(TAG, "WiFi not connected.");
            need_reconnect = true;
        }

        tcpip_adapter_ip_info_t ip_info;
        tcpip_adapter_get_ip_info(TCPIP_ADAPTER_IF_STA, &ip_info);
        if (ip_info.ip.addr == 0) {
            ESP_LOGW(TAG, "No IP address.");
            need_reconnect = true;
        }

        if (need_reconnect) {
            esp_wifi_disconnect();
            vTaskDelay(pdMS_TO_TICKS(1000));  // 给点延时避免频繁重连
            esp_wifi_connect();
        }
        vTaskDelay(pdMS_TO_TICKS(30000)); // 每 30 秒检查一次
    }
    vTaskDelete(NULL);
}



void vlsit_task(void *pv){

    static char task_list_buf[1024];
    static char task_runtime_buf[1024];
    while(1)
    {

        vTaskList(task_list_buf);
        printf("Task Name\tStatus\tPrio\tStack\tTaskNum\n");
        printf("%s\n", task_list_buf);


        vTaskGetRunTimeStats(task_runtime_buf);
        printf("Task Name\tTime\t\tPercent\n");
        printf("%s\n", task_runtime_buf);
        vTaskDelay(30000 / portTICK_PERIOD_MS);
    }
    vTaskDelete(NULL);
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

    //博创传感器 UART1：su2_link 内建接收任务 su2_rx，解析出的数据交给 single_cmd_parse
    static const su2_link_handlers_t su2_handlers = {
        .on_frame = su2_on_frame,
        .on_packet = single_cmd_parse,
    };
    su2_link_start(&su2_handlers);
    //utc 获取
    xTaskCreatePinnedToCore(utc_get_task, "utc_get", 1024*6, NULL, 3, NULL, 1);      //缩减4096*2   ok
    
    //系统控制任务（LED + 打鼾检测）- 量产必须保留
    xTaskCreatePinnedToCore(system_control_task, "sys_ctrl", 1024*2, NULL, 2, NULL, 1);
    
    // xTaskCreatePinnedToCore(key_task, "key_task", 1024, NULL, 6, NULL, 1);//缩减2048*7

    xTaskCreate(MFP_DataReceive_task, "MFP_DataReceive_task", ECHO_TASK_STACK_SIZE, NULL, 10, NULL);     // mfp口的接收任务 1024*4

    xTaskCreate(handle_snore_trigger_task, "MFP_DataSend_task ", ECHO_TASK_STACK_SIZE, NULL, 7, NULL); // 打鼾干预任务 1024*4

    xTaskCreatePinnedToCore(mqtt_key_parser_task, "mqtt_key_parser_task", 1024*4, NULL, 5, NULL, 1);

    //调试显示任务 - 通过 ENABLE_DEBUG_DISPLAY 宏控制
#if ENABLE_DEBUG_DISPLAY
    xTaskCreatePinnedToCore(data_display_task, "data_display", 1024*4, NULL, 2, NULL, 1);
#endif
    // 性能监控任务 - 通过 ENABLE_PERFORMANCE_MON 宏控制
#if ENABLE_PERFORMANCE_MON
    xTaskCreatePinnedToCore(vlsit_task, "vlsit_task", 1024*4, NULL, 2, NULL, 1);  // 需要开启 FreeRTOS stats
#endif

    // xTaskCreatePinnedToCore(wifi_check_task, "wifi_check_task", 1024*4, NULL, 5, NULL, 1); 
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
}

void set_mode_flag_config(uint8_t data)
{
    set_mode_flag = data;
}

uint8_t get_mode_flag_config(void)
{
    return set_mode_flag;
}

void check_stack_space(void)
{
    TaskHandle_t xTaskHandle = xTaskGetCurrentTaskHandle();
    UBaseType_t remainingStack = uxTaskGetStackHighWaterMark(xTaskHandle);

    printf("Remaining stack space: %u bytes\n", remainingStack);
}