#ifndef __SHT31_H__
#define __SHT31_H__

#include <stdio.h>

uint8_t sht31_crc8(const uint8_t *data, int len);
esp_err_t sht31_write_cmd(uint16_t cmd);
esp_err_t sht31_read_raw(uint16_t *raw_t,uint16_t *raw_h);
void sht31_init();
esp_err_t sht31_single_shot(float *temp, float *humi);
#endif