/*
 * SU2 传感器串口链路（UART1，115200）
 *
 * 帧：AA 55 | ctl | len | src | dst | topic | payload | CRC16(LE)
 *   总长 = len + 8；ctl 高 4 位为 0 单帧，0x11 多帧首帧，bit4=1 中间帧，bit4=0 尾帧
 *
 * 只有 su2_rx 读 UART1（传感器 OTA 暂停除外）。CLI 由 su2_cli_exec 串行，应答由接收任务交回。
 */
#ifndef SU2_LINK_H
#define SU2_LINK_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define SU2_TOPIC_CLI  0x04

typedef void (*su2_packet_cb_t)(uint8_t *payload, uint16_t len, uint8_t topic);

void su2_link_start(su2_packet_cb_t on_packet);

/* 从上行帧学到的设备号；未学到时首字节为 0。传感器 reboot 后需 clear */
const char *su2_link_device_id(void);
void su2_link_clear_device_id(void);

void su2_link_pause(bool pause);

/*
 * 发 CLI 并等应答文本。list 多帧拼接，最后一帧后 100ms 无新帧即结束；
 * 其余命令收到第一帧即返回。timeout_ms 小于 300 按 300。
 */
esp_err_t su2_cli_exec(const char *cmd, char *rsp, size_t rsp_len, uint32_t timeout_ms);

/* 只发不等应答（report N） */
esp_err_t su2_cli_fire(const char *cmd);

/* 占住 CLI 锁并清掉进行中的应答。OTA 删 report_sync 前调用，删完必须 su2_cli_release。 */
void su2_cli_hold(void);
void su2_cli_release(void);

uint32_t su2_link_crc_errors(void);

#endif
