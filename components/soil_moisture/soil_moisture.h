#ifndef SOIL_MOISTURE_H
#define SOIL_MOISTURE_H

// VN: Include API mới cho ADC (không dùng driver/adc.h cũ)
#include "esp_adc/adc_oneshot.h"   // VN: API ADC oneshot (lấy 1 mẫu)
#include "esp_adc/adc_cali.h"      // VN: API ADC calibration (hiệu chỉnh)
#include "esp_adc/adc_cali_scheme.h" // VN: Các scheme calibration
#include <stdint.h>
// VN: Kiểu dữ liệu số nguyên
#include <stdbool.h>
// VN: Kiểu boolean

#ifdef __cplusplus
extern "C" {
#endif

// VN: Cấu trúc lưu thông tin cảm biến độ ẩm đất
typedef struct {
    adc_oneshot_unit_handle_t adc_handle;   // VN: Handle của ADC unit
    adc_channel_t             adc_channel;  // VN: Kênh ADC
    adc_cali_handle_t         cali_handle;  // VN: Handle của calibration
    bool                      do_calibration; // VN: Cờ cho biết có calibration hay không

    uint32_t air_value;      // VN: Giá trị ADC khi đất khô (thường ~3800-4095)
    uint32_t water_value;    // VN: Giá trị ADC khi đất ướt (thường ~1300-1900)
    int      raw_value;      // VN: Giá trị thô từ ADC
    float    percentage;     // VN: Độ ẩm tính bằng phần trăm (%)
} soil_moisture_t;

/**
 * VN: Khởi tạo cảm biến độ ẩm đất (dùng API ESP-IDF v5.x)
 * @param sensor       Con trỏ tới cấu trúc soil_moisture_t
 * @param adc_unit     Unit ADC (ADC_UNIT_1 hoặc ADC_UNIT_2, thường dùng ADC_UNIT_1)
 * @param channel      Kênh ADC (ví dụ: ADC_CHANNEL_6 = GPIO34 trên ESP32)
 * @param air_value    Giá trị ADC khi đất hoàn toàn khô (mặc định 3900)
 * @param water_value  Giá trị ADC khi đất ngập nước (mặc định 1600)
 */
esp_err_t soil_moisture_init(soil_moisture_t *sensor,
                             adc_unit_t adc_unit,
                             adc_channel_t channel,
                             uint32_t air_value,
                             uint32_t water_value);

/**
 * VN: Đọc độ ẩm từ cảm biến
 * @param sensor  Con trỏ tới cấu trúc soil_moisture_t
 * @return Trạng thái: ESP_OK nếu thành công
 */
esp_err_t soil_moisture_read(soil_moisture_t *sensor);

#ifdef __cplusplus
}
#endif

#endif