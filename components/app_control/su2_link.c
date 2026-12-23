/*
 * SU2 传感器串口：拆帧、拼多帧、CLI 一问一答。帧格式见 su2_link.h。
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

#define SU2_UART           UART_NUM_1
#define SU2_RX_CHUNK       256
#define SU2_STREAM_MAX     1024
#define SU2_PACKET_MAX     2304
#define SU2_CMD_MAX        200
#define SU2_CLI_IDLE_MS    100
#define SU2_CLI_MIN_MS     300
#define SU2_CLI_LOCK_MS    5000
#define SU2_RX_STACK       (1024 * 10)

static su2_packet_cb_t s_on_packet;
static SemaphoreHandle_t s_cli_mtx;
static SemaphoreHandle_t s_cli_done;
static portMUX_TYPE s_cli_spin = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_paused;
static char s_device_id[QS_PB_DEVICE_ID_SIZE];
static uint32_t s_crc_err;

static uint8_t *s_stream;
static size_t s_stream_len;
static uint8_t *s_packet;
static size_t s_packet_len;
static uint8_t s_packet_topic;
static bool s_packet_overflow;
static qs_pb_msg_state_raw_data *s_rx_msg;  /* 仅接收任务 */
static qs_pb_msg_state_raw_data *s_tx_msg;  /* 仅持有 s_cli_mtx 时使用 */

static struct {
    bool active;
    bool multi;
    bool got;
    char *rsp;
    size_t cap;
    size_t len;
    TickType_t last;
} s_cli;

/* ---------- CLI ---------- */

static void cli_append(const char *text)
{
    size_t n = strnlen(text, s_cli.cap - 1 - s_cli.len);

    memcpy(s_cli.rsp + s_cli.len, text, n);
    s_cli.len += n;
    s_cli.rsp[s_cli.len] = '\0';
}

static bool cli_is_push(const char *text)
{
    return strstr(text, "list updata") != NULL || strstr(text, "hello") != NULL;
}

static bool cli_claim(const uint8_t *payload, uint16_t len)
{
    bool claimed = false;
    bool done = false;

    memset(s_rx_msg, 0, sizeof(*s_rx_msg));
    if (qs_pb_state_raw_data_decode((char *)payload, len, s_rx_msg) != QS_SUCCESS) {
        return false;
    }
    s_rx_msg->data[sizeof(s_rx_msg->data) - 1] = 0;
    if (cli_is_push((const char *)s_rx_msg->data)) {
        return false;
    }

    /* CLI 应答文本很短，临界区内拷贝可接受；避免 rsp 被发起方清掉后仍写入 */
    portENTER_CRITICAL(&s_cli_spin);
    if (s_cli.active && s_cli.rsp != NULL) {
        cli_append((const char *)s_rx_msg->data);
        s_cli.got = true;
        s_cli.last = xTaskGetTickCount();
        if (!s_cli.multi) {
            s_cli.active = false;
            done = true;
        }
        claimed = true;
    }
    portEXIT_CRITICAL(&s_cli_spin);
    if (done) {
        xSemaphoreGive(s_cli_done);
    }
    return claimed;
}

static void cli_check_idle(void)
{
    bool done = false;

    portENTER_CRITICAL(&s_cli_spin);
    if (s_cli.active && s_cli.multi && s_cli.got
        && (xTaskGetTickCount() - s_cli.last) >= pdMS_TO_TICKS(SU2_CLI_IDLE_MS)) {
        s_cli.active = false;
        done = true;
    }
    portEXIT_CRITICAL(&s_cli_spin);
    if (done) {
        xSemaphoreGive(s_cli_done);
    }
}

/* ---------- 拆帧 ---------- */

static void deliver(uint8_t topic, uint8_t *payload, uint16_t len)
{
    if (topic == SU2_TOPIC_CLI && cli_claim(payload, len)) {
        return;
    }
    if (s_on_packet) {
        s_on_packet(payload, len, topic);
    }
}

static bool s_packet_open;

/* 丢掉正在拼的多帧。校验失败或被单帧打断后，后面的续帧不能再接到半包上 */
static void packet_reset(void)
{
    s_packet_len = 0;
    s_packet_overflow = false;
    s_packet_open = false;
}

static void packet_add(const uint8_t *data, size_t len)
{
    if (s_packet_len + len > SU2_PACKET_MAX) {
        s_packet_overflow = true;
        return;
    }
    memcpy(s_packet + s_packet_len, data, len);
    s_packet_len += len;
}

static void reassemble(uint8_t *f)
{
    uint8_t ctl = f[2];
    uint8_t body = f[3];

    if ((ctl & 0xF0) == 0) {
        packet_reset();
        if (body > 0) {
            deliver(f[6], f + 7, body - 1);
        }
        return;
    }
    if (ctl == 0x11) {
        s_packet_topic = f[6];
        s_packet_len = 0;
        s_packet_overflow = false;
        s_packet_open = true;
        if (body > 0) {
            packet_add(f + 7, body - 1);
        }
        return;
    }
    /* 没收到首帧就来的续帧直接丢，避免接到上一次没拼完的数据上 */
    if (!s_packet_open) {
        return;
    }
    packet_add(f + 6, body);
    if ((ctl & 0x10) != 0) {
        return;
    }
    if (s_packet_overflow) {
        ESP_LOGW(TAG, "multi-frame drop topic=0x%02X", s_packet_topic);
    } else {
        deliver(s_packet_topic, s_packet, (uint16_t)s_packet_len);
    }
    packet_reset();
}

/* 校验失败返回 false。调用方只往后挪 1 字节重新找帧头，不用这帧里的字节 */
static bool handle_frame(uint8_t *f, uint16_t total)
{
    uint16_t crc = crc16_compute(f, total - 2);
    uint16_t got = (uint16_t)(f[total - 2] | (f[total - 1] << 8));

    if (crc != got) {
        s_crc_err++;
        ESP_LOGW(TAG, "crc error #%u ctl=0x%02X topic=0x%02X, drop",
                 (unsigned)s_crc_err, f[2], f[6]);
        packet_reset();
        return false;
    }
    if (s_device_id[0] == '\0' && total >= 19) {
        memcpy(s_device_id, &f[9], 10);
        s_device_id[10] = '\0';
        ESP_LOGI(TAG, "device_id=%s", s_device_id);
    }
    reassemble(f);
    return true;
}

static size_t take_frame(uint8_t *buf, size_t len)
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
    if (!handle_frame(buf + i, (uint16_t)total)) {
        return i + 1;
    }
    return i + total;
}

static void feed(const uint8_t *data, size_t len)
{
    size_t used;

    if (s_stream_len + len > SU2_STREAM_MAX) {
        ESP_LOGW(TAG, "stream overflow, drop %u", (unsigned)s_stream_len);
        s_stream_len = 0;
        packet_reset();
    }
    memcpy(s_stream + s_stream_len, data, len);
    s_stream_len += len;
    while ((used = take_frame(s_stream, s_stream_len)) > 0) {
        s_stream_len -= used;
        memmove(s_stream, s_stream + used, s_stream_len);
    }
}

static void rx_task(void *pv)
{
    uint8_t chunk[SU2_RX_CHUNK];
    int n;

    while (1) {
        if (s_paused) {
            s_stream_len = 0;
            packet_reset();
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        n = uart_read_bytes(SU2_UART, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        if (n > 0) {
            feed(chunk, (size_t)n);
        }
        cli_check_idle();
    }
}

/* ---------- 发送 ---------- */

static size_t build_cli(const char *cmd, uint8_t *out, size_t out_size)
{
    char pb[240];
    size_t pb_len = sizeof(pb);
    size_t n = strlen(cmd);
    uint16_t crc;

    if (n == 0 || n > SU2_CMD_MAX) {
        return 0;
    }
    memset(s_tx_msg, 0, sizeof(*s_tx_msg));
    strlcpy(s_tx_msg->device_id, s_device_id, sizeof(s_tx_msg->device_id));
    s_tx_msg->timestamp = (int32_t)time(NULL);
    s_tx_msg->data_len = (int32_t)n;
    s_tx_msg->data[0] = (uint8_t)n;
    memcpy(s_tx_msg->data + 4, cmd, n);
    if (qs_pb_state_raw_data_encode(s_tx_msg, pb, &pb_len) != QS_SUCCESS
        || pb_len < 2 || pb_len + 7 > out_size) {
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

static esp_err_t send_cli(const char *cmd)
{
    uint8_t frame[256];
    size_t len = build_cli(cmd, frame, sizeof(frame));

    if (len == 0) {
        ESP_LOGE(TAG, "build fail: %s", cmd);
        return ESP_FAIL;
    }
    return uart_write_bytes(SU2_UART, (const char *)frame, len) == (int)len ? ESP_OK : ESP_FAIL;
}

/* ---------- API ---------- */

esp_err_t su2_cli_exec(const char *cmd, char *rsp, size_t rsp_len, uint32_t timeout_ms)
{
    esp_err_t err;
    bool got;

    if (cmd == NULL || rsp == NULL || rsp_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    rsp[0] = '\0';
    if (s_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    if (timeout_ms < SU2_CLI_MIN_MS) {
        timeout_ms = SU2_CLI_MIN_MS;
    }
    if (xSemaphoreTake(s_cli_mtx, pdMS_TO_TICKS(SU2_CLI_LOCK_MS)) != pdTRUE) {
        ESP_LOGW(TAG, "cli busy: %s", cmd);
        return ESP_ERR_TIMEOUT;
    }

    /* list 前丢掉串口里还没拆完的字节。少收一次实时数据，避免半帧和 hello 夹进报告名 */
    if (strcmp(cmd, "list") == 0) {
        s_paused = true;
        vTaskDelay(pdMS_TO_TICKS(60));
        uart_flush_input(SU2_UART);
        s_stream_len = 0;
        packet_reset();
        s_paused = false;
    }

    xSemaphoreTake(s_cli_done, 0);
    portENTER_CRITICAL(&s_cli_spin);
    s_cli.active = true;
    s_cli.multi = strstr(cmd, "list") != NULL;
    s_cli.got = false;
    s_cli.rsp = rsp;
    s_cli.cap = rsp_len;
    s_cli.len = 0;
    portEXIT_CRITICAL(&s_cli_spin);

    err = send_cli(cmd);
    if (err == ESP_OK) {
        if (xSemaphoreTake(s_cli_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            portENTER_CRITICAL(&s_cli_spin);
            got = s_cli.got;
            portEXIT_CRITICAL(&s_cli_spin);
            if (!got) {
                err = ESP_ERR_TIMEOUT;
            }
        }
    }

    portENTER_CRITICAL(&s_cli_spin);
    s_cli.active = false;
    s_cli.rsp = NULL;
    portEXIT_CRITICAL(&s_cli_spin);
    xSemaphoreGive(s_cli_mtx);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "cli \"%s\" %s", cmd, esp_err_to_name(err));
    }
    return err;
}

static bool s_cli_held;

/* 等当前 CLI 结束再占锁，避免 report_sync 正拿着锁时被删，之后传感器命令永远拿不到锁。 */
void su2_cli_hold(void)
{
    s_cli_held = false;
    if (s_cli_mtx == NULL) {
        return;
    }
    if (xSemaphoreTake(s_cli_mtx, pdMS_TO_TICKS(6000)) != pdTRUE) {
        ESP_LOGW(TAG, "cli hold timeout");
        return;
    }
    s_cli_held = true;
    portENTER_CRITICAL(&s_cli_spin);
    s_cli.active = false;
    s_cli.rsp = NULL;
    portEXIT_CRITICAL(&s_cli_spin);
}

void su2_cli_release(void)
{
    if (!s_cli_held || s_cli_mtx == NULL) {
        return;
    }
    s_cli_held = false;
    xSemaphoreGive(s_cli_mtx);
}

esp_err_t su2_cli_fire(const char *cmd)
{
    esp_err_t err;

    if (cmd == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_paused) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_cli_mtx, pdMS_TO_TICKS(SU2_CLI_LOCK_MS)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    err = send_cli(cmd);
    xSemaphoreGive(s_cli_mtx);
    return err;
}

const char *su2_link_device_id(void)
{
    return s_device_id;
}

void su2_link_clear_device_id(void)
{
    s_device_id[0] = '\0';
}

void su2_link_pause(bool pause)
{
    s_paused = pause;
}

uint32_t su2_link_crc_errors(void)
{
    return s_crc_err;
}

void su2_link_start(su2_packet_cb_t on_packet)
{
    s_on_packet = on_packet;
    s_cli_mtx = xSemaphoreCreateMutex();
    s_cli_done = xSemaphoreCreateBinary();
    s_stream = heap_caps_malloc(SU2_STREAM_MAX, MALLOC_CAP_SPIRAM);
    s_packet = heap_caps_malloc(SU2_PACKET_MAX, MALLOC_CAP_SPIRAM);
    s_rx_msg = heap_caps_malloc(sizeof(*s_rx_msg), MALLOC_CAP_SPIRAM);
    s_tx_msg = heap_caps_malloc(sizeof(*s_tx_msg), MALLOC_CAP_SPIRAM);
    if (!s_cli_mtx || !s_cli_done || !s_stream || !s_packet || !s_rx_msg || !s_tx_msg) {
        ESP_LOGE(TAG, "start fail");
        return;
    }
    uart1_config(UART1_TXD, UART1_RXD);
    xTaskCreatePinnedToCore(rx_task, "su2_rx", SU2_RX_STACK, NULL, 5, NULL, 1);
}
