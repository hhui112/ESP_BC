/*
 * 圆形屏（UART2，38400 8N1）。
 * 屏心跳 5A 00 00 01 00 + CRC 后，回复 CMD 0x03 的 9 字节状态。
 * 配网字节：1=已连接，2=配网异常。屏只有收到 2 才显示「配网异常」。
 */
#ifndef LCD_PANEL_H
#define LCD_PANEL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

void lcd_panel_set_sleep_score(uint8_t score);

/* 识别并回复屏心跳。返回 true 表示这包已由屏幕协议处理，不要再交给 MFP。 */
bool lcd_panel_on_rx(const uint8_t *data, size_t len);

#endif
