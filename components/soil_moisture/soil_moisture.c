#include "soil_moisture.h"
// VN: Header định nghĩa cấu trúc soil_moisture_t
#include "esp_log.h"
// VN: Thư viện logging
#include "freertos/FreeRTOS.h"
// VN: Thư viện FreeRTOS
#include "freertos/task.h"
// VN: API task delay

static const char *TAG = "soil_moisture"; // VN: Tag logging

#define DEFAULT_AIR_VALUE   3900  // VN: Giá trị ADC khi đất khô
#define DEFAULT_WATER_VALUE 1600  // VN: Giá trị ADC khi đất ướt
#define SAMPLES             10    // VN: Số mẫu lấy trung bình

esp_err_t soil_moisture_init(soil_moisture_t *sensor,
                             adc_unit_t adc_unit,
                             adc_channel_t channel,
                             uint32_t air_value,
                             uint32_t water_value)
{
    if (!sensor) return ESP_ERR_INVALID_ARG; // VN: Kiểm tra con trỏ sensor

    if (air_value == 0)   air_value   = DEFAULT_AIR_VALUE;   // VN: Giá trị mặc định khô
    if (water_value == 0) water_value = DEFAULT_WATER_VALUE; // VN: Giá trị mặc định ướt

    sensor->air_value   = air_value;   // VN: Lưu giá trị khô
    sensor->water_value = water_value; // VN: Lưu giá trị ướt
    sensor->adc_channel = channel;     // VN: Lưu channel ADC

    // VN: Cấu hình oneshot ADC (chế độ lấy mẫu 1 lần)
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = adc_unit,              // VN: Unit ADC (0 hoặc 1)
        .ulp_mode = ADC_ULP_MODE_DISABLE, // VN: Vô hiệu hóa ULP mode
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_cfg, &sensor->adc_handle)); // VN: Tạo ADC handle

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,    // VN: Độ suy giảm (full range 0-3.3V)
        .bitwidth = ADC_BITWIDTH_12, // VN: Độ phân giải 12-bit
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(sensor->adc_handle, channel, &chan_cfg)); // VN: Cấu hình channel

    // VN: Cấu hình calibration (nếu có scheme khả dụng)
    adc_cali_scheme_ver_t scheme;
    sensor->do_calibration = adc_cali_check_scheme(&scheme); // VN: Kiểm tra scheme calibration
    
    if (sensor->do_calibration) {
        // VN: Dùng line fitting scheme (scheme phổ biến nhất)
        adc_cali_line_fitting_config_t cali_cfg = {
            .unit_id  = adc_unit,              // VN: Unit ADC
            .atten    = ADC_ATTEN_DB_12,       // VN: Cùng attenuation với channel config
            .bitwidth = ADC_BITWIDTH_12,       // VN: Cùng bitwidth với channel config
        };
        ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cali_cfg, &sensor->cali_handle)); // VN: Tạo calibration handle
        ESP_LOGI(TAG, "ADC calibration enabled (Line Fitting)"); // VN: Log calibration bật
    } else {
        ESP_LOGW(TAG, "No calibration scheme available"); // VN: Log cảnh báo không có scheme
    }

    ESP_LOGI(TAG, "Soil moisture sensor initialized on ADC%d_CH%d", adc_unit + 1, channel); // VN: Log khởi tạo thành công
    return ESP_OK;
}

esp_err_t soil_moisture_read(soil_moisture_t *sensor)
{
    if (!sensor || !sensor->adc_handle) return ESP_ERR_INVALID_STATE; // VN: Kiểm tra sensor và handle

    int sum = 0; // VN: Biến tích lũy mẫu
    for (int i = 0; i < SAMPLES; i++) { // VN: Lấy SAMPLES mẫu
        int raw; // VN: Giá trị raw từ ADC
        ESP_ERROR_CHECK(adc_oneshot_read(sensor->adc_handle, sensor->adc_channel, &raw)); // VN: Đọc ADC
        sum += raw; // VN: Cộng vào tổng
        vTaskDelay(pdMS_TO_TICKS(5)); // VN: Chờ 5ms giữa các mẫu
    }
    int raw = sum / SAMPLES; // VN: Tính trung bình

    // VN: Nếu có calibration → chuyển sang mV để hiệu chỉnh
    if (sensor->do_calibration) {
        int voltage_mv; // VN: Giá trị điện áp (millivolt)
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(sensor->cali_handle, raw, &voltage_mv)); // VN: Hiệu chỉnh raw thành mV
        // VN: Scale lại từ 0-3300mV thành 0-4095 (12-bit range)
        raw = (int)((float)voltage_mv / 3300.0f * 4095.0f);
    }

    sensor->raw_value = raw; // VN: Lưu raw value

    // VN: Tính phần trăm độ ẩm (ngược: khô = cao, ướt = thấp)
    if (raw <= sensor->water_value) {
        sensor->percentage = 100.0f; // VN: Nếu ≤ giá trị nước → 100%
    } else if (raw >= sensor->air_value) {
        sensor->percentage = 0.0f; // VN: Nếu ≥ giá trị khô → 0%
    } else {
        // VN: Nếu giữa 2 giá trị → tính tuyến tính
        sensor->percentage = 100.0f * (float)(sensor->air_value - raw) /
                             (float)(sensor->air_value - sensor->water_value);
    }

    if (sensor->percentage > 100.0f) sensor->percentage = 100.0f; // VN: Clamping max 100%
    if (sensor->percentage < 0.0f)   sensor->percentage = 0.0f;   // VN: Clamping min 0%

    ESP_LOGD(TAG, "Soil Raw: %d -> %.1f%%", raw, sensor->percentage); // VN: Log debug
    return ESP_OK;
}
