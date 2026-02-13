#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "sht31.h"

#define Tag            "SHT31"
//----------------------I2C config--------------------
#define Pin_I2C_SCL         22
#define Pin_I2C_SDA         21
#define I2C_NUM         I2C_NUM_0
#define I2C_FREEQ_HZ        400000
#define sht31_add           0x44 
//----------------------SHT31 COMMAND--------------------
#define CMD_SOFT_RESET          0x30A2  
#define CMD_CLEAR_STATUS        0x3041
// Mode single shot (Clock stretching disable)
#define CMD_SINGLE_HIGH         0x2400
#define CMD_SINGLE_MEDIUM       0x240B
#define CMD_SINGLE_LOW          0x2416
//----------------------CHECK CRC---------------------------
uint8_t sht31_crc8(const uint8_t *data, int len){
    uint8_t crc=0xFF; 
    for(int i=0;i<len;i++){
        crc^=data[i];
        for(int j=0; j<8; j++){
            crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
        }
    }
    return crc; 
}
esp_err_t sht31_write_cmd(uint16_t cmd){
    uint8_t buff[2]; 
    buff[0]=(uint8_t)(cmd>>8);
    buff[1]=(uint8_t)(cmd & 0xFF);
    return i2c_master_write_to_device(I2C_NUM,sht31_add,buff,2,pdMS_TO_TICKS(100));
}
esp_err_t sht31_read_raw(uint16_t *raw_t,uint16_t *raw_h){
    uint8_t buff[6];
    esp_err_t ret=i2c_master_read_from_device(I2C_NUM,sht31_add,buff,6,pdMS_TO_TICKS(100));
    if(ret != ESP_OK) return ret; 
    if (sht31_crc8(buff, 2) != buff[2] || sht31_crc8(&buff[3], 2) != buff[5]) return ESP_FAIL; 
    *raw_t = (buff[0] << 8) | buff[1];
    *raw_h = (buff[3] << 8) | buff[4];
    return ESP_OK;
}
void sht31_init(){
    i2c_config_t i2c_cfg={
        .mode=I2C_MODE_MASTER,
        .sda_io_num=Pin_I2C_SDA,
        .scl_io_num=Pin_I2C_SCL,
        .sda_pullup_en=GPIO_PULLUP_ENABLE,
        .scl_pullup_en=GPIO_PULLUP_ENABLE,
        .master.clk_speed=I2C_FREEQ_HZ
    };
    i2c_param_config(I2C_NUM,&i2c_cfg);
    i2c_driver_install(I2C_NUM, i2c_cfg.mode, 0, 0, 0);
    sht31_write_cmd(CMD_SOFT_RESET);
    vTaskDelay(10);
}
esp_err_t sht31_single_shot(float *temp, float *humi){
    uint16_t rt,rh; 
    sht31_write_cmd(CMD_SINGLE_HIGH);
    vTaskDelay(pdMS_TO_TICKS(20));
    esp_err_t ret=sht31_read_raw(&rt,&rh);
    if(ret != ESP_OK){
        ESP_LOGI(Tag,"Read raw fail");
        return ret; 
    }
    *temp= -45.0f+(175.0f)*rt/65535.0f;
    *humi= 100.0f * rh / 65535.0f; 
    return ESP_OK; 
}