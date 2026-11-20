/*
 * SU2 传感器串口链路：拆帧、拼多帧、CLI 一问一答。帧格式见 su2_link.h。
 */
#include <string.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "app_control.h"
#include "use_uart.h"
#include "qs_protobuf.h"
#include "su2_link.h"

static const char *TAG = "su2_link";

#define SU2_UART                UART_NUM_1
#define SU2_RX_CHUNK            256
#define SU2_STREAM_BUF          1024                /* 未拆完的字节流，单帧最长 255 + 8 */
#define SU2_PACKET_MAX          2304                /* 多帧拼接上限：报告原始数据 2048 + protobuf 开销 */
#define SU2_CMD_MAX             200
#define SU2_CLI_IDLE_MS         100
#define SU2_CLI_MIN_TIMEOUT_MS  300
#define SU2_CLI_LOCK_WAIT_MS    5000
#define SU2_RX_TASK_STACK       (1024 * 10)         /* on_packet 里的 single_cmd_parse 栈上有 1KB JSON */

static su2_link_handlers_t s_handlers;
static SemaphoreHandle_t s_cli_mutex;      /* 一次只允许一条 CLI 在途 */
static SemaphoreHandle_t s_cli_lock;       /* 保护 s_cli，接收任务和发起方都会改 */
static SemaphoreHandle_t s_cli_done;
static volatile bool s_paused;
static char s_device_id[QS_PB_DEVICE_ID_SIZE];
static uint32_t s_crc_errors;

/* 以下只在接收任务里使用 */
static uint8_t *s_stream;
static size_t s_stream_len;
static uint8_t *s_packet;
static size_t s_packet_len;
static uint8_t s_packet_topic;
static bool s_packet_overflow;
static qs_pb_msg_state_raw_data *s_cli_msg;

static struct {
    bool active;
    bool multi;
    bool got_any;
    char *rsp;
    size_t cap;
    size_t len;
    TickType_t last_tick;
} s_cli;

/* ---------- CLI 应答 ---------- */

static void su2_cli_begin(char *rsp, size_t cap, bool multi)
{
    xSemaphoreTake(s_cli_lock, portMAX_DELAY);
    xSemaphoreTake(s_cli_done, 0);
    s_cli.active = true;
    s_cli.multi = multi;
    s_cli.got_any = false;
    s_cli.rsp = rsp;
    s_cli.cap = cap;
    s_cli.len = 0;
    xSemaphoreGive(s_cli_lock);
}

static void su2_cli_end(void)
{
    xSemaphoreTake(s_cli_lock, portMAX_DELAY);
    s_cli.active = false;
    s_cli.rsp = NULL;
    xSemaphoreGive(s_cli_lock);
}

/* 追加应答文本，超出缓冲区的部分截断 */
static void su2_cli_append(const char *text)
{
    size_t room = s_cli.cap - 1 - s_cli.len;
    size_t n = strnlen(text, room);

    memcpy(s_cli.rsp + s_cli.len, text, n);
    s_cli.len += n;
    s_cli.rsp[s_cli.len] = '\0';
}

/* list 应答：最后一帧后静默 SU2_CLI_IDLE_MS 即结束 */
static void su2_cli_check_idle(void)
{
    xSemaphoreTake(s_cli_lock, portMAX_DELAY);
    if (s_cli.active && s_cli.multi && s_cli.got_any
        && (xTaskGetTickCount() - s_cli.last_tick) >= pdMS_TO_TICKS(SU2_CLI_IDLE_MS)) {
        s_cli.active = false;
        xSemaphoreGive(s_cli_done);
    }
    xSemaphoreGive(s_cli_lock);
}

/* CLI topic 的数据先给在途命令；没有在途命令或是传感器主动推送的，返回 false 交给 on_packet */
static bool su2_cli_claim(const uint8_t *payload, uint16_t len)
{
    const char *text;
    bool claimed = false;

    memset(s_cli_msg, 0, sizeof(*s_cli_msg));
    if (qs_pb_state_raw_data_decode((char *)payload, len, s_cli_msg) != QS_SUCCESS) {
        return false;
    }
    s_cli_msg->data[sizeof(s_cli_msg->data) - 1] = 0;
    text = (const char *)s_cli_msg->data;
    if (strstr(text, "list updata") != NULL) {
        return false;
    }

    xSemaphoreTake(s_cli_lock, portMAX_DELAY);
    if (s_cli.active) {
        su2_cli_append(text);
        s_cli.got_any = true;
        s_cli.last_tick = xTaskGetTickCount();
        if (!s_cli.multi) {
            s_cli.active = false;
            xSemaphoreGive(s_cli_done);
        }
        claimed = true;
    }
    xSemaphoreGive(s_cli_lock);
    return claimed;
}

/* ---------- 拆帧 / 拼多帧 ---------- */

static void su2_deliver(uint8_t topic, uint8_t *payload, uint16_t len)
{
    if (topic == SU2_TOPIC_CLI && su2_cli_claim(payload, len)) {
        return;
    }
    if (s_handlers.on_packet != NULL) {
        s_handlers.on_packet(payload, len, topic);
    }
}

static void su2_packet_append(const uint8_t *data, size_t len)
{
    if (s_packet_len + len > SU2_PACKET_MAX) {
        s_packet_overflow = true;
        return;
    }
    memcpy(s_packet + s_packet_len, data, len);
    s_packet_len += len;
}

/* 单帧/首帧数据从 +7 起、长 len-1（[6] 是 topic）；中间帧/尾帧从 +6 起、长 len */
static void su2_reassemble(uint8_t *frame)
{
    uint8_t ctl = frame[2];
    uint8_t body = frame[3];

    if ((ctl & 0xF0) == 0) {
        if (body > 0) {
            su2_deliver(frame[6], frame + 7, body - 1);
        }
        return;
    }
    if (ctl == 0x11) {
        s_packet_topic = frame[6];
        s_packet_len = 0;
        s_packet_overflow = false;
        if (body > 0) {
            su2_packet_append(frame + 7, body - 1);
        }
        return;
    }
    su2_packet_append(frame + 6, body);
    if ((ctl & 0x10) != 0) {
        return;
    }
    if (s_packet_overflow) {
        ESP_LOGW(TAG, "multi-frame too long, drop topic=0x%02X", s_packet_topic);
    } else {
        su2_deliver(s_packet_topic, s_packet, (uint16_t)s_packet_len);
    }
    s_packet_len = 0;
    s_packet_overflow = false;
}

static void su2_handle_frame(uint8_t *frame, uint16_t total)
{
    uint16_t crc = crc16_compute(frame, total - 2);
    uint16_t got = (uint16_t)(frame[total - 2] | (frame[total - 1] << 8));

    if (crc != got) {
        s_crc_errors++;
        ESP_LOGW(TAG, "crc error #%u ctl=0x%02X topic=0x%02X len=%u", (unsigned)s_crc_errors,
                 frame[2], frame[6], (unsigned)total);
    }
    if (s_handlers.on_frame != NULL) {
        s_handlers.on_frame(frame, total);
    }
    su2_reassemble(frame);
}

/* 从流头部取一帧：返回消耗的字节数（帧头前的杂字节 + 完整帧）；0 表示需要更多数据 */
static size_t su2_take_frame(uint8_t *buf, size_t len)
{
    size_t i = 0;
    size_t total;

    while (i + 1 < len && !(buf[i] == 0xAA && buf[i + 1] == 0x55)) {
        i++;
    }
    if (i + 7 > len) {
        return i;
    }
    total = (size_t)buf[i + 3] + 8;
    if (i + total > len) {
        return i;
    }
    su2_handle_frame(buf + i, (uint16_t)total);
    return i + total;
}

static void su2_feed(const uint8_t *data, size_t len)
{
    size_t used;

    if (s_stream_len + len > SU2_STREAM_BUF) {
        ESP_LOGW(TAG, "rx stream overflow, drop %u bytes", (unsigned)s_stream_len);
        s_stream_len = 0;
    }
    memcpy(s_stream + s_stream_len, data, len);
    s_stream_len += len;

    while ((used = su2_take_frame(s_stream, s_stream_len)) > 0) {
        s_stream_len -= used;
        memmove(s_stream, s_stream + used, s_stream_len);
    }
}

static void su2_rx_task(void *pv)
{
    uint8_t chunk[SU2_RX_CHUNK];
    int n;

    while (1) {
        if (s_paused) {
            s_stream_len = 0;
            s_packet_len = 0;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        n = uart_read_bytes(SU2_UART, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        if (n > 0) {
            su2_feed(chunk, (size_t)n);
        }
        su2_cli_check_idle();
    }
}

/* ---------- 发送 ---------- */

/* 传感器只认这种格式：data = [len,0,0,0] + 命令文本，按 state_raw_data 编码后只取前 pb_len-2 字节 */
static size_t su2_build_cli_frame(const char *cmd, uint8_t *out, size_t out_size)
{
    qs_pb_msg_state_raw_data *msg;
    char pb[240];
    size_t pb_len = sizeof(pb);
    size_t n = strlen(cmd);
    qs_ret_code_t ret;
    uint16_t crc;

    if (n == 0 || n > SU2_CMD_MAX) {
        return 0;
    }
    msg = heap_caps_calloc(1, sizeof(*msg), MALLOC_CAP_SPIRAM);
    if (msg == NULL) {
        return 0;
    }
    strlcpy(msg->device_id, s_device_id, sizeof(msg->device_id));
    msg->timestamp = (int32_t)time(NULL);
    msg->data_len = (int32_t)n;
    msg->data[0] = (uint8_t)n;
    memcpy(msg->data + 4, cmd, n);
    ret = qs_pb_state_raw_data_encode(msg, pb, &pb_len);
    free(msg);
    if (ret != QS_SUCCESS || pb_len < 2 || pb_len + 7 > out_size) {
        return 0;
    }

    out[0] = 0xAA;
    out[1] = 0x55;
    out[2] = 0x01;
    out[3] = (uint8_t)(pb_len - 1);
    out[4] = 0x34;
    out[5] = 0x33;
    out[6] = SU2_TOPIC_CLI;
    memcpy(out + 7, pb, pb_len - 2);
    crc = crc16_compute(out, pb_len + 5);
    out[pb_len + 5] = (uint8_t)(crc & 0xFF);
    out[pb_len + 6] = (uint8_t)(crc >> 8);
    return pb_len + 7;
}

static esp_err_t su2_send_cli(const char *cmd)
{
    uint8_t frame[256];
    size_t len = su2_build_cli_frame(cmd, frame, sizeof(frame));

    if (len == 0) {
        ESP_LOGE(TAG, "build cli frame fail: %s", cmd);
        return ESP_FAIL;
    }
    return uart_write_bytes(SU2_UART, (const char *)frame, len) == (int)len ? ESP_OK : ESP_FAIL;
}

static esp_err_t su2_cli_wait(uint32_t timeout_ms)
{
    TickType_t start = xTaskGetTickCount();

    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        if (xSemaphoreTake(s_cli_done, pdMS_TO_TICKS(20)) == pdTRUE) {
            return ESP_OK;
        }
        su2_cli_check_idle();
    }
    return s_cli.got_any ? ESP_OK : ESP_ERR_TIMEOUT;
}

/* ---------- 对外接口 ---------- */

esp_err_t su2_cli_exec(const char *cmd, char *rsp, size_t rsp_len, uint32_t timeout_ms)
{
    esp_err_t err;

    if (cmd == NULL || rsp == NULL || rsp_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    rsp[0] = '\0';
    if (s_paused) {
        ESP_LOGW(TAG, "sensor ota now, reject: %s", cmd);
        return ESP_ERR_INVALID_STATE;
    }
    if (timeout_ms < SU2_CLI_MIN_TIMEOUT_MS) {
        timeout_ms = SU2_CLI_MIN_TIMEOUT_MS;
    }
    if (xSemaphoreTake(s_cli_mutex, pdMS_TO_TICKS(SU2_CLI_LOCK_WAIT_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "cli busy, reject: %s", cmd);
        return ESP_ERR_TIMEOUT;
    }
    su2_cli_begin(rsp, rsp_len, strstr(cmd, "list") != NULL);
    err = su2_send_cli(cmd);
    if (err == ESP_OK) {
        err = su2_cli_wait(timeout_ms);
    }
    su2_cli_end();
    xSemaphoreGive(s_cli_mutex);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "cli \"%s\" no reply (%s)", cmd, esp_err_to_name(err));
    }
    return err;
}

esp_err_t su2_cli_fire(const char *cmd)
{
    esp_err_t err;

    if (cmd == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_paused) {
        ESP_LOGW(TAG, "sensor ota now, reject: %s", cmd);
        return ESP_ERR_INVALID_STATE;
    }
    /* 等在途命令结束，避免它把本命令的应答当成自己的 */
    if (xSemaphoreTake(s_cli_mutex, pdMS_TO_TICKS(SU2_CLI_LOCK_WAIT_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    err = su2_send_cli(cmd);
    xSemaphoreGive(s_cli_mutex);
    return err;
}

void su2_link_set_device_id(const char *device_id)
{
    strlcpy(s_device_id, device_id, sizeof(s_device_id));
}

void su2_link_pause(bool pause)
{
    s_paused = pause;
}

uint32_t su2_link_crc_errors(void)
{
    return s_crc_errors;
}

void su2_link_start(const su2_link_handlers_t *handlers)
{
    s_handlers = *handlers;
    s_cli_mutex = xSemaphoreCreateMutex();
    s_cli_lock = xSemaphoreCreateMutex();
    s_cli_done = xSemaphoreCreateBinary();
    s_stream = heap_caps_malloc(SU2_STREAM_BUF, MALLOC_CAP_SPIRAM);
    s_packet = heap_caps_malloc(SU2_PACKET_MAX, MALLOC_CAP_SPIRAM);
    s_cli_msg = heap_caps_malloc(sizeof(*s_cli_msg), MALLOC_CAP_SPIRAM);
    if (s_cli_mutex == NULL || s_cli_lock == NULL || s_cli_done == NULL
        || s_stream == NULL || s_packet == NULL || s_cli_msg == NULL) {
        ESP_LOGE(TAG, "start fail: no memory");
        return;
    }
    uart1_config(UART1_TXD, UART1_RXD);
    xTaskCreatePinnedToCore(su2_rx_task, "su2_rx", SU2_RX_TASK_STACK, NULL, 5, NULL, 1);
}
