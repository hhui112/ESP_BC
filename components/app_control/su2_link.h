/*
 * SU2 传感器串口链路（UART1，115200）
 *
 * 帧格式：AA 55 | ctl | len | src | dst | topic | payload | CRC16(LE)
 *   总长 = len + 8，CRC 覆盖 CRC 之前的全部字节
 *   ctl 高 4 位为 0 表示单帧；0x11 多帧首帧；bit4=1 中间帧；bit4=0 尾帧
 *
 * 只有接收任务 su2_rx 读 UART1（传感器 OTA 暂停期间除外）：
 *   按字节流拆帧、拼多帧；
 *   CLI 命令由 su2_cli_exec 串行执行，应答由接收任务交回。
 */
#ifndef SU2_LINK_H
#define SU2_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define SU2_TOPIC_CLI   0x04

typedef struct {
    /* 每个完整帧（拼多帧之前）回调一次，用于学习设备号等帧头信息 */
    void (*on_frame)(const uint8_t *frame, uint16_t frame_len);
    /* 单帧或拼好的多帧数据；被 su2_cli_exec 认领的 CLI 应答不会再回调 */
    void (*on_packet)(uint8_t *payload, uint16_t len, uint8_t topic);
} su2_link_handlers_t;

/* 配置 UART1 并创建接收任务 */
void su2_link_start(const su2_link_handlers_t *handlers);

/* 发命令时填进 protobuf 的设备号（从传感器上行帧学到） */
void su2_link_set_device_id(const char *device_id);

/* 暂停后接收任务不读串口、CLI 发送被拒绝，供传感器 OTA 独占 UART1 */
void su2_link_pause(bool pause);

/*
 * 发一条 CLI 命令并等待应答文本。
 * list 的应答是多帧 CLI，按到达顺序拼接，最后一帧后 100ms 无新帧即结束；其余命令收到第一帧 CLI 即返回。
 * timeout_ms 小于 300 按 300 处理。
 */
esp_err_t su2_cli_exec(const char *cmd, char *rsp, size_t rsp_len, uint32_t timeout_ms);

/* 只发不等应答（如 report N，数据走报告 topic） */
esp_err_t su2_cli_fire(const char *cmd);

/* 累计 CRC 错误帧数（目前只记录不丢弃） */
uint32_t su2_link_crc_errors(void);

#endif
