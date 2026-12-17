/*
 * 从 ESP_BC_lcd_dispaly 迁入的圆形屏协议。
 * 目的：在 BC_ESP_2026_2_4_4 上保留屏的心跳应答，配网失败显示「配网异常」。
 */
#include "lcd_panel.h"
#include "common.h"
#include "qs_protobuf.h"
#include "driver/uart.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "lcd";

extern device_info_t *device_info;
extern qs_pb_msg_sensor_5sec_info *user_5s_sensor_info;
extern qs_pb_msg_sensor_1min_info *user_60s_sensor_info;

#define LCD_UART_NUM       UART_NUM_2
#define LCD_FRAME_HEAD     0x5A
#define LCD_CMD_STATUS     0x03
#define LCD_DATA_LEN       9
#define LCD_FRAME_TOTAL    (5 + LCD_DATA_LEN)

static const uint16_t lcd_modbus_crc16_table[] = {
	0X0000, 0XC0C1, 0XC181, 0X0140, 0XC301, 0X03C0, 0X0280, 0XC241,
	0XC601, 0X06C0, 0X0780, 0XC741, 0X0500, 0XC5C1, 0XC481, 0X0440,
	0XCC01, 0X0CC0, 0X0D80, 0XCD41, 0X0F00, 0XCFC1, 0XCE81, 0X0E40,
	0X0A00, 0XCAC1, 0XCB81, 0X0B40, 0XC901, 0X09C0, 0X0880, 0XC841,
	0XD801, 0X18C0, 0X1980, 0XD941, 0X1B00, 0XDBC1, 0XDA81, 0X1A40,
	0X1E00, 0XDEC1, 0XDF81, 0X1F40, 0XDD01, 0X1DC0, 0X1C80, 0XDC41,
	0X1400, 0XD4C1, 0XD581, 0X1540, 0XD701, 0X17C0, 0X1680, 0XD641,
	0XD201, 0X12C0, 0X1380, 0XD341, 0X1100, 0XD1C1, 0XD081, 0X1040,
	0XF001, 0X30C0, 0X3180, 0XF141, 0X3300, 0XF3C1, 0XF281, 0X3240,
	0X3600, 0XF6C1, 0XF781, 0X3740, 0XF501, 0X35C0, 0X3480, 0XF441,
	0X3C00, 0XFCC1, 0XFD81, 0X3D40, 0XFF01, 0X3FC0, 0X3E80, 0XFE41,
	0XFA01, 0X3AC0, 0X3B80, 0XFB41, 0X3900, 0XF9C1, 0XF881, 0X3840,
	0X2800, 0XE8C1, 0XE981, 0X2940, 0XEB01, 0X2BC0, 0X2A80, 0XEA41,
	0XEE01, 0X2EC0, 0X2F80, 0XEF41, 0X2D00, 0XEDC1, 0XEC81, 0X2C40,
	0XE401, 0X24C0, 0X2580, 0XE541, 0X2700, 0XE7C1, 0XE681, 0X2640,
	0X2200, 0XE2C1, 0XE381, 0X2340, 0XE101, 0X21C0, 0X2080, 0XE041,
	0XA001, 0X60C0, 0X6180, 0XA141, 0X6300, 0XA3C1, 0XA281, 0X6240,
	0X6600, 0XA6C1, 0XA781, 0X6740, 0XA501, 0X65C0, 0X6480, 0XA441,
	0X6C00, 0XACC1, 0XAD81, 0X6D40, 0XAF01, 0X6FC0, 0X6E80, 0XAE41,
	0XAA01, 0X6AC0, 0X6B80, 0XAB41, 0X6900, 0XA9C1, 0XA881, 0X6840,
	0X7800, 0XB8C1, 0XB981, 0X7940, 0XBB01, 0X7BC0, 0X7A80, 0XBA41,
	0XBE01, 0X7EC0, 0X7F80, 0XBF41, 0X7D00, 0XBDC1, 0XBC81, 0X7C40,
	0XB401, 0X74C0, 0X7580, 0XB541, 0X7700, 0XB7C1, 0XB681, 0X7640,
	0X7200, 0XB2C1, 0XB381, 0X7340, 0XB101, 0X71C0, 0X7080, 0XB041,
	0X5000, 0X90C1, 0X9181, 0X5140, 0X9301, 0X53C0, 0X5280, 0X9241,
	0X9601, 0X56C0, 0X5780, 0X9741, 0X5500, 0X95C1, 0X9481, 0X5440,
	0X9C01, 0X5CC0, 0X5D80, 0X9D41, 0X5F00, 0X9FC1, 0X9E81, 0X5E40,
	0X5A00, 0X9AC1, 0X9B81, 0X5B40, 0X9901, 0X59C0, 0X5880, 0X9841,
	0X8801, 0X48C0, 0X4980, 0X8941, 0X4B00, 0X8BC1, 0X8A81, 0X4A40,
	0X4E00, 0X8EC1, 0X8F81, 0X4F40, 0X8D01, 0X4DC0, 0X4C80, 0X8C41,
	0X4400, 0X84C1, 0X8581, 0X4540, 0X8701, 0X47C0, 0X4680, 0X8641,
	0X8201, 0X42C0, 0X4380, 0X8341, 0X4100, 0X81C1, 0X8081, 0X4040
};

static uint8_t s_sleep_score;

static uint16_t lcd_modbus_crc16(const uint8_t *buf, uint16_t len)
{
	uint16_t crc = 0xFFFF;

	for (uint16_t i = 0; i < len; i++) {
		uint8_t idx = (uint8_t)(crc ^ buf[i]);
		crc = (crc >> 8) ^ lcd_modbus_crc16_table[idx];
	}
	return crc;
}

void lcd_panel_set_sleep_score(uint8_t score)
{
	s_sleep_score = (score > 100) ? 100 : score;
}

static void lcd_send_status(void)
{
	uint8_t data[LCD_DATA_LEN];
	uint8_t frame[LCD_FRAME_TOTAL];
	uint16_t crc;

	data[0] = 1;
	data[1] = 1;
	/* 未拿到 IP（等待、重连、失败）都报 2，屏才离开「正常运行」 */
	data[2] = (device_info != NULL && device_info->wifi.flag == WIFI_STATUS_CONNECTED) ? 1 : 2;
	data[3] = (user_5s_sensor_info != NULL) ? (uint8_t)(user_5s_sensor_info->heartbeat & 0xFF) : 0;
	data[4] = (user_5s_sensor_info != NULL) ? (uint8_t)(user_5s_sensor_info->breathRate & 0xFF) : 0;
	data[5] = (user_60s_sensor_info != NULL) ? (uint8_t)(user_60s_sensor_info->DBP & 0xFF) : 0;
	data[6] = (user_60s_sensor_info != NULL) ? (uint8_t)(user_60s_sensor_info->SBP & 0xFF) : 0;
	data[7] = s_sleep_score;
	data[8] = (user_60s_sensor_info != NULL) ? (uint8_t)(user_60s_sensor_info->on_off_bed & 0xFF) : 0;

	frame[0] = LCD_FRAME_HEAD;
	frame[1] = LCD_CMD_STATUS;
	frame[2] = LCD_DATA_LEN;
	memcpy(&frame[3], data, LCD_DATA_LEN);
	crc = lcd_modbus_crc16(frame, 3 + LCD_DATA_LEN);
	frame[3 + LCD_DATA_LEN] = (uint8_t)(crc & 0xFF);
	frame[3 + LCD_DATA_LEN + 1] = (uint8_t)(crc >> 8);

	uart_write_bytes(LCD_UART_NUM, frame, LCD_FRAME_TOTAL);
	ESP_LOGI(TAG, "status hr=%u br=%u wifi=%u", data[3], data[4], data[2]);
}

bool lcd_panel_on_rx(const uint8_t *data, size_t len)
{
	uint16_t crc_calc;
	uint16_t crc_rx;

	if (data == NULL || len < 7) {
		return false;
	}
	if (data[0] != LCD_FRAME_HEAD || data[1] != 0x00 || data[2] != 0x00
	    || data[3] != 0x01 || data[4] != 0x00) {
		return false;
	}
	crc_calc = lcd_modbus_crc16(data, 5);
	crc_rx = (uint16_t)data[5] | ((uint16_t)data[6] << 8);
	if (crc_calc != crc_rx) {
		ESP_LOGW(TAG, "heartbeat crc mismatch");
		return true;
	}
	lcd_send_status();
	return true;
}
