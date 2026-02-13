// Code cho Router WSN 20251: TREE TOPOLOGY
// Slot1: Fig cứng thời gian là 400ms cho mỗi Node
// Slot2: Fig cứng thời gian Router gửi về Gateway 500ms
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "driver/spi_common.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sx1278.h"
#include "sht31.h"                   /* Thư viện SHT3x */
#include "soil_moisture.h"           /* Cảm biến độ ẩm đất (ADC) */
#include "lora_protocol.h"
#include "soc/rtc.h"     
#include "driver/i2c.h"
#include "driver/uart.h"
#define TAG         "Router_App"
#define ROUTER_ID           0        // ID Của Router này
#define MAX_NODES_PER_GW    4           // Số node con quản lý
#define TOTAL_ROUTERS       20          // Tổng số Router trong mạng
#define WATCHDOG_TIMEOUT    60          // Timeout Watchdog (giây)

// --- Quản lý tần số (FREQUENCY REUSE) ---
#define FREQ_GLOBAL         433000000   // Tần số giao tiếp Gateway
const long FREQ_LIST[4] = {433200000, 433400000, 433600000, 433800000};  // Tần số cho các Node tương ứng với Gateway

// --- Cấu hình thơi gian (TDMA TIMING - Microseconds) ---
#define US_PER_MS            1000   
#define TIMEOUT_GW_BEACON   (30 * 1000000)       // 30s chờ beacon từ Gateway
#define TIME_SLOT_NODE      (250 * US_PER_MS)   // 400ms cho mỗi Node gửi về Router (Theo sơ đồ)
#define TIME_SLOT_ROUTER    (350 * US_PER_MS)    // 500ms cho Router gửi về Gateway
#define UPLINK_START_OFFSET (2 * 1000000)   // 2s sau beacon Gateway bắt đầu uplink = T0 + 2s    

// Biến lưu trong RTC (Không mất khi Deep Sleep/Light Sleep)
RTC_DATA_ATTR config_profile_t saved_config;    // Cấu hình ngưỡng (lưu NVS/RTC)
RTC_DATA_ATTR config_profile_t child_node_configs[MAX_NODES_PER_GW]; // Lưu cấu hình riêng cho từng Node con
RTC_DATA_ATTR uint32_t boot_count = 0;          // Đếm số lần khởi động
RTC_DATA_ATTR data_router_gateway_t uplink_packet; // Buffer dữ liệu để gửi về Gateway (Lưu RTC để không mất khi Light Sleep)
RTC_DATA_ATTR beacon_gateway_router_t bea_gr;          // Buffer nhận beacon Gateway
RTC_DATA_ATTR data_node_router_t data_nr;              // Buffer nhận dữ liệu từ Node
RTC_DATA_ATTR config_gateway_router_t cfg_gr;    // Buffer nhận cấu hình từ Gateway
// Biến cho cơ chế Flywheel (Xử lý khi mất beacon)

RTC_DATA_ATTR int64_t last_valid_t0 = 0;        // Thời điểm T0 chuẩn gần nhất
RTC_DATA_ATTR uint8_t missed_beacon_count = 0;  // Đếm số lần mất liên tiếp
RTC_DATA_ATTR uint32_t current_period_sec = 30; // Chu kỳ hiện tại (giây) 
RTC_DATA_ATTR int64_t t0_sync = 0;              // Thời điểm đồng bộ T0 hiện tại

// Cấu hình I2C cho cảm biến SHT31
#define I2C_SDA_PIN GPIO_NUM_21   // SDA
#define I2C_SCL_PIN GPIO_NUM_22   // SCL
#define I2C_PORT    I2C_NUM_0     // Port I2C 0

// Cấu hình SPI cho LORA
#define PIN_MOSI                23             
#define PIN_MISO                19
#define PIN_SCK                 18
#define PIN_CS                  5 
#define PIN_RST                 14 
#define PIN_DIO0                26

// Led Alarm
#define PIN_LED_Temp            2
#define PIN_LED_Hum             12
#define PIN_LED_SM              13

// Cấu hình ADC cho cảm biến độ ẩm đất
#define ADC_UNIT                ADC_UNIT_1
#define ADC_CHANNEL             ADC_CHANNEL_6  // GPIO34 on ESP32
#define ADC_AIR_VALUE           3900           // Giá trị ADC khi đất khô
#define ADC_WATER_VALUE         1600           // Giá trị ADC khi đất ướt

// Các biến cảm biến
soil_moisture_t soil_sensor;  // Cảm biến độ ẩm đất
static bool is_lora_initialized = false;  // Flag để track xem LoRa đã init chưa

void setup_lora_phy(long freq) {
    if (!is_lora_initialized) {
        if (Lora_init() == 1) {
            is_lora_initialized = true;
            ESP_LOGI(TAG, "LoRa Hardware Initialized");
        } else {
            ESP_LOGE(TAG, "LoRa Init Failed!");
            // Nếu init thất bại, không nên while(1) treo cứng mà nên return để watchdog reset
            return; 
        }
    }
    Lora_set_frequency(freq);
    Lora_set_spreading_factor(7); // SF7
    Lora_set_bandwidth(125);        // 125kHz
    Lora_set_coding_rate(1);      // 4/5
    Lora_set_TX_power(17);        
    Lora_set_sync_word(0x12);     
    Lora_enable_CRC();
    Lora_sleep_mode();
    vTaskDelay(pdMS_TO_TICKS(10)); // Delay để PLL khóa tần số ổn định
}

void read_router_sensors(data_profile_t *data) {
    float temp = 0.0f, humi = 0.0f;
    esp_err_t ret = sht31_single_shot(&temp, &humi);
    if (ret == ESP_OK) {
        data->temp_air = float_to_lora(temp);
        data->humi_air = float_to_lora(humi);
        ESP_LOGI(TAG, "SHT31: Temp=%.1f°C, Humi=%.1f%%", temp, humi);
    } else {
        ESP_LOGW(TAG, "SHT31 read failed: %s", esp_err_to_name(ret));
        data->temp_air = float_to_lora(0.0);
        data->humi_air = float_to_lora(0.0);
    }
    
    // Đọc độ ẩm đất từ ADC
    ret = soil_moisture_read(&soil_sensor);
    if (ret == ESP_OK) {
        data->soil_moist = float_to_lora(soil_sensor.percentage);
        ESP_LOGI(TAG, "Soil: %d%% (RAW=%d)", (int)soil_sensor.percentage, soil_sensor.raw_value);
    } else {
        ESP_LOGW(TAG, "Soil moisture read failed: %s", esp_err_to_name(ret));
        data->soil_moist = float_to_lora(0.0);
    }
}

// Hàm ngủ thông minh (Light Sleep nếu đủ thời gian, ngược lại delay)
void smart_light_sleep(int64_t duration_us) {
    if (duration_us > 1000) { // Chỉ ngủ nếu > 1ms
        // Trừ đi 500us thời gian overhead khởi động lại
        esp_sleep_enable_timer_wakeup(duration_us - 500);
        esp_light_sleep_start();
    } else {
        esp_rom_delay_us(duration_us);
    }
}

void save_config_nvs() { // Lưu cấu hình vào NVS
    nvs_handle_t my_handle;
    if (nvs_open("storage", NVS_READWRITE, &my_handle) == ESP_OK) {
        nvs_set_blob(my_handle, "cfg", &saved_config, sizeof(saved_config)); // Lưu config Router
        nvs_set_blob(my_handle, "nodes_cfg", &child_node_configs, sizeof(child_node_configs));  // Lưu config Nodes
        nvs_commit(my_handle);
        nvs_close(my_handle); 
    }
}

void load_config_nvs() { // Tải cấu hình từ NVS
    nvs_handle_t my_handle;  
    if (nvs_open("storage", NVS_READONLY, &my_handle) == ESP_OK) {  // Đã có NVS
        size_t size_router = sizeof(saved_config);
        size_t size_nodes = sizeof(child_node_configs);
        nvs_get_blob(my_handle, "cfg", &saved_config, &size_router); // Tải cấu hình Router
        nvs_get_blob(my_handle, "nodes_cfg", &child_node_configs, &size_nodes); // Tải config Nodes
        
        nvs_close(my_handle);
    } else {
        // Default Config Router
        saved_config.temp_air_threshold = float_to_lora(35.0);
        saved_config.humi_air_threshold = float_to_lora(80.0);
        saved_config.soil_moist_threshold = float_to_lora(70.0);
        
        // Default Config Nodes
        for(int i=0; i<MAX_NODES_PER_GW; i++) {
            child_node_configs[i].temp_air_threshold = float_to_lora(40.0);
            child_node_configs[i].humi_air_threshold = float_to_lora(85.0);
            child_node_configs[i].soil_moist_threshold = float_to_lora(60.0);
        }
    }
}


void send_config_to_node(uint8_t node_id) {  // Gửi config xuống cho Node con
    config_router_node_t cfg_pkt;
    cfg_pkt.type = TYPE_CONFIG_ROUTER_NODE;
    cfg_pkt.id_router = ROUTER_ID;
    cfg_pkt.id_node = node_id;
    cfg_pkt.node_config = child_node_configs[node_id]; // Lấy config từ RTC
    Lora_transmit_packet((uint8_t*)&cfg_pkt, sizeof(cfg_pkt));
    ESP_LOGI(TAG, "Sent Config to Node %d", node_id);
    ESP_LOGI(TAG, "Node %d: %d, %d, %d",node_id,child_node_configs[node_id].temp_air_threshold,child_node_configs[node_id].humi_air_threshold,child_node_configs[node_id].soil_moist_threshold);
}

void sys_init(void) {
    // Kích hoạt Watchdog (60s Timeout) - chỉ khởi tạo nếu chưa init
    // esp_task_wdt_config_t wdt_config = { .timeout_ms = WATCHDOG_TIMEOUT * 1000 };
    // esp_task_wdt_init(&wdt_config);
    // esp_task_wdt_add(NULL);
    // Khởi tạo NVS
    esp_task_wdt_deinit();
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = 100000, // 60 giây (lớn hơn thời gian chờ 30s của bạn)
        .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
        .trigger_panic = true
    };
    esp_task_wdt_init(&wdt_config);
    esp_task_wdt_add(NULL);
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) { // NVS cần xóa
        ESP_ERROR_CHECK(nvs_flash_erase());  // Xóa NVS
        ret = nvs_flash_init(); // Khởi tạo lại NVS
    }
    ESP_ERROR_CHECK(ret);
    
    // Khởi tạo I2C cho SHT31
    sht31_init();
    ESP_LOGI(TAG, "SHT31 initialized");
    
    // Khởi tạo ADC cho cảm biến độ ẩm đất
    ret = soil_moisture_init(&soil_sensor, ADC_UNIT, ADC_CHANNEL, ADC_AIR_VALUE, ADC_WATER_VALUE);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Soil moisture sensor initialized");
    } else {
        ESP_LOGW(TAG, "Soil moisture init failed: %s", esp_err_to_name(ret));
    }

    // Xử lý Boot
    if (esp_reset_reason() != ESP_RST_DEEPSLEEP) { // Cold Boot
        ESP_LOGI(TAG, "COLD BOOT: Reset Variables");
        boot_count = 0; 
        missed_beacon_count = 0;  // Reset đếm mất beacon
        current_period_sec = 30; // Mặc định chu kỳ 60s
        load_config_nvs();
        last_valid_t0 = esp_timer_get_time(); // Giả định mốc ban đầu
    } else {
        boot_count++;
        ESP_LOGI(TAG, "WAKE UP: Cycle #%lu", boot_count);
    }
}

void receive_data_from_router(int target_router_id, TickType_t timeout_ms) {
    data_router_gateway_t rx_buffer;
    Lora_receive_continuous();
}

void task_sync_gateway_1(void) {
    ESP_LOGI(TAG, ">>> STEP 1: Sync Gateway (433MHz)");
    setup_lora_phy(FREQ_GLOBAL);  
    vTaskDelay(pdMS_TO_TICKS(10));  
    Lora_receive_continuous(); 
    bool beacon_received = false;
    
    TimeOut_t xTimeOut;
    TickType_t xTicksToWait = pdMS_TO_TICKS(TIMEOUT_GW_BEACON / 1000); 
    vTaskSetTimeOutState(&xTimeOut); // Bắt đầu tính giờ từ thời điểm này
    
    int64_t last_wdt_reset = esp_timer_get_time();
    ESP_LOGI(TAG, "Start receiving Gateway Beacon...");

    while (!xTaskCheckForTimeOut(&xTimeOut, &xTicksToWait)) { // Tự động trừ dần xTicksToWait
        
        int len = Lora_receive_packet((uint8_t *)&bea_gr, sizeof(bea_gr));
        if (len > 0 && bea_gr.type == TYPE_BEACON_GATEWAY_ROUTER) {  
            t0_sync = esp_timer_get_time(); 
            current_period_sec = bea_gr.period; 
            beacon_received = true;
            missed_beacon_count = 0; 
            last_valid_t0 = t0_sync; 
            ESP_LOGI(TAG, "SYNC OK! Period: %d", bea_gr.period);
            Lora_sleep_mode();
            break;
        }
        if (esp_timer_get_time() - last_wdt_reset > 1000000) {
             esp_task_wdt_reset();
             last_wdt_reset = esp_timer_get_time();
        }
        vTaskDelay(pdMS_TO_TICKS(10)); 
    }
    if (!beacon_received) {
        missed_beacon_count++;
        ESP_LOGW(TAG, "Timeout! Lost GW Beacon (%d)", missed_beacon_count);
    
        t0_sync = last_valid_t0 + (int64_t)current_period_sec * 1000000;
        last_valid_t0 = t0_sync;

        if (missed_beacon_count > 10) { 
            esp_sleep_enable_timer_wakeup((uint64_t)current_period_sec * 1000000);
            esp_deep_sleep_start();
        }
    }
    esp_task_wdt_reset();
}
// void task_sync_gateway(void) {
//     // --- Bước 1: Đồng bộ Gateway ---
//     ESP_LOGI(TAG, ">>> STEP 1: Sync Gateway (433MHz)");
//     setup_lora_phy(FREQ_GLOBAL);  // Thiết lập tần số chung Gateway
//     vTaskDelay(pdMS_TO_TICKS(10));  //
//     Lora_receive_continuous(); 
//     int64_t start_wait = esp_timer_get_time();  // Thời điểm bắt đầu chờ
//     bool beacon_received = false;
//     // Chờ Beacon
//     int64_t last_wdt_reset = esp_timer_get_time();
//     ESP_LOGI(TAG, "Start receiving Gateway Beacon...");
//     while(esp_timer_get_time() - start_wait < TIMEOUT_GW_BEACON){
//             int len = Lora_receive_packet((uint8_t *)&bea_gr, sizeof(bea_gr)); // Nhận gói tin
//             if (len > 0 && bea_gr.type == TYPE_BEACON_GATEWAY_ROUTER) {  
//                 t0_sync = esp_timer_get_time(); 
//                 current_period_sec = bea_gr.period; // Cập nhật chu kỳ từ Gateway
//                 beacon_received = true;
//                 missed_beacon_count = 0; // Reset lỗi
//                 last_valid_t0 = t0_sync; // Lưu mốc chuẩn
//                 ESP_LOGI(TAG, "SYNC OK! Period: %d", bea_gr.period);  // ms
//                 Lora_sleep_mode();
//                 break;
//             }
//         vTaskDelay(pdMS_TO_TICKS(1));
//         // Reset watchdog mỗi 1 giây để tránh timeout
//         if (esp_timer_get_time() - last_wdt_reset > 1000000) {
//              esp_task_wdt_reset();
//              last_wdt_reset = esp_timer_get_time();
//          }
//     }

//     // Logic Flywheel (Nếu mất Beacon Gateway)
//     if(!beacon_received){
//         missed_beacon_count++;
//         ESP_LOGW(TAG, "Lost GW Beacon! (%d)", missed_beacon_count);
//         // Giả định T0 mới = T0 cũ + Period
//         t0_sync = last_valid_t0 + (int64_t)current_period_sec * 1000000;
//         last_valid_t0 = t0_sync;
//         if (missed_beacon_count > 10) { // Mất quá lâu -> Ngủ dài
//             esp_sleep_enable_timer_wakeup((uint64_t)current_period_sec * 1000000);  // Ngủ đến chu kỳ tiếp theo
//             esp_deep_sleep_start(); // Ngủ sâu
//         };
//     }
//     // esp_task_wdt_reset();  // Reset Watchdog
// }

void task_collect_nodes(void) {
    int64_t cycle_start = esp_timer_get_time();
    // --- Bước 2: Thu thập Node (Frequency Reuse) ---
    long my_freq = FREQ_LIST[ROUTER_ID % 4]; // Chọn tần số theo ID
    ESP_LOGI(TAG, ">>> STEP 2: Switch Freq to %ld Hz", my_freq); // Chuyển tần số
    setup_lora_phy(my_freq);

    // Phát Beacon đánh thức Node 
    beacon_router_node_t my_beacon;
    my_beacon.type = TYPE_BEACON_ROUTER_NODE;
    my_beacon.id_router = ROUTER_ID;
    my_beacon.period = current_period_sec; 
    ESP_LOGI(TAG, "Sending Beacon to Nodes...");
    Lora_transmit_packet((uint8_t*)&my_beacon, sizeof(my_beacon)); 
    ESP_LOGI(TAG, "Beacon Sent!");
    vTaskDelay(pdMS_TO_TICKS(20));
    // Reset Uplink Packet
    uplink_packet.type = TYPE_DATA_ROUTER_GATEWAY;
    uplink_packet.id_router = ROUTER_ID;
    uplink_packet.bitmask = 0; // Reset bitmask
    int64_t collection_start_time = esp_timer_get_time();       // Mốc thời gian bắt đầu thu thập
    // Vòng lặp thu thập dữ liệu 4 Node (Slot 400ms)
    
    //
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xSlotTicks = pdMS_TO_TICKS(TIME_SLOT_NODE / 1000);


    for(int i = 0; i < MAX_NODES_PER_GW; i++){

        int64_t slot_start_expected = collection_start_time + ((int64_t)i * TIME_SLOT_NODE); // Tính toán thời gian bắt đầu Slot của Node i
        while(esp_timer_get_time() < slot_start_expected) {
            esp_rom_delay_us(100);
        }
        ESP_LOGI(TAG, ">>> Slot Node %d Start", i);
        Lora_sleep_mode(); // Xóa sạch buffer và cờ ngắt cũ
        Lora_receive_continuous(); // Bắt đầu lắng nghe
        bool node_ok = false;
        memset(&data_nr, 0xFF, sizeof(data_nr));  // Clear buffer nhận dữ liệu
        // Chờ Node phản hồi (Trừ hao thời gian để gửi Config)
        int64_t rx_timeout = slot_start_expected + TIME_SLOT_NODE - 100000;; // Trừ 100ms để gửi Config
        while (esp_timer_get_time() < rx_timeout) { // Trừ 60ms để gửi Config.
            int len = Lora_receive_packet((uint8_t*)&data_nr, sizeof(data_nr));
            if (len >0 && data_nr.type == TYPE_DATA_NODE_ROUTER && data_nr.id_node == i){
                uplink_packet.node_data[i] = data_nr.node_data;
                uplink_packet.bitmask |= (1 << i);
                node_ok = true;
                ESP_LOGI(TAG, "Received from Node %d: Temp=%0.1f°C, Humi=%0.1f%%, Soil=%0.1f%%", 
                    i, 
                    lora_to_float(data_nr.node_data.temp_air), 
                    lora_to_float(data_nr.node_data.humi_air), 
                    lora_to_float(data_nr.node_data.soil_moist)
                );
                int rssi = lora_packet_rssi(); 
                float snr = lora_packet_snr();
                printf("TEST_RF_NR,%d,%d,%d,%f,1,%lld\n", ROUTER_ID, i, rssi, snr, esp_timer_get_time()/1000);
                // Lora_sleep_mode(); // Không sleep ngay, để gửi config
                break; 
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            // Reset watchdog mỗi 100ms để tránh timeout
            // if (esp_timer_get_time() - last_wdt_reset_node > 100000) { 
            //     esp_task_wdt_reset();
            //     last_wdt_reset_node = esp_timer_get_time();
            // }
        }
        if (node_ok) {
            //Gửi Config cho Node ngay sau khi nhận được dữ liệu (trong cùng Slot)
            // if(lora_initialized) {  
            //     ESP_LOGI(TAG, "Sending Config to Node %d", i);
            //     send_config_to_node(i);
            // }
            vTaskDelay(pdMS_TO_TICKS(50)); // delay nhỏ trước khi gửi
            ESP_LOGI(TAG, "Sending Config to Node %d", i);
            send_config_to_node(i);
        } else {
            ESP_LOGW(TAG, "Node %d miss", i);
            printf("TEST_RF_NR,%d,%d,0,0,0,%lld\n", ROUTER_ID, i, esp_timer_get_time()/1000);
        }

        // Delay Padding bằng Light Sleep
        int64_t elapsed = esp_timer_get_time() - slot_start_expected;
        int64_t remaining = TIME_SLOT_NODE - elapsed;
        ESP_LOGW(TAG, "Slot %d elapsed: %lld us, remaining: %lld us", i, elapsed, remaining);
        if (remaining > 1000) {
            smart_light_sleep(remaining);
        }
        // esp_task_wdt_reset();

        vTaskDelayUntil(&xLastWakeTime, xSlotTicks);
    }
    int64_t cycle_end = esp_timer_get_time();
    printf("TEST_ROUTER_CYCLE,Router_%d,Duration_%lld_ms\n", ROUTER_ID, (cycle_end - cycle_start)/1000);
}

void task_wait_uplink(void) {
     // --- Bước 3: Light Sleep lần lượt gửi Gateway ---
    ESP_LOGI(TAG, "Wait Uplink");
    int64_t now = esp_timer_get_time();
    // Thời điểm bắt đầu gửi = T0 + 2s (Part1) + (ID * 0.5s)
    int64_t my_uplink_time = t0_sync + UPLINK_START_OFFSET + (ROUTER_ID * TIME_SLOT_ROUTER);

    if (now > my_uplink_time) {
        ESP_LOGW(TAG, "Missed Uplink Slot! Delayed: %lld ms", (now - my_uplink_time)/1000);
        return; 
    }
//     int64_t sleep_us = my_uplink_time - now - 50000; // Trừ 50ms wakeup
//     ESP_LOGW(TAG,"Sleep_Time = %lld",sleep_us);
//     if (sleep_us > 0) {
//         Lora_sleep_mode(); // Tắt hẳn LoRa
//         smart_light_sleep(sleep_us);
//     }
// }

    int64_t wait_us = my_uplink_time - now;
    if(wait_us>5000){
        ESP_LOGI(TAG, "Entering Light Sleep for %lld ms...", wait_us / 1000);
        uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
        // Tắt LoRa để tiết kiệm pin chút ít
        //Lora_sleep_mode(); 
        
        //Dùng vTaskDelay (Chia 1000 để ra ms, chia tiếp portTICK để ra Tick)
        //vTaskDelay(pdMS_TO_TICKS(wait_us / 1000));
        //2. Tắt bớt LED để tiết kiệm (Nếu đang bật)
        gpio_set_level(PIN_LED_Temp, 0);
        gpio_set_level(PIN_LED_Hum, 0);
        gpio_set_level(PIN_LED_SM, 0);
        //i2c_driver_delete(I2C_PORT);  // Hàm này giải phóng chân GPIO và reset khối I2C
        // 3. Cấu hình Light Sleep
        // Trừ đi 1000us (1ms) để ESP32 kịp tỉnh dậy và ổn định thạch anh
        esp_sleep_enable_timer_wakeup(wait_us - 1000); 
        
        // 4. Bắt đầu ngủ (CPU dừng, RAM giữ nguyên)
        esp_light_sleep_start();
        
        ESP_LOGI(TAG, "Woke up! Preparing to Tx...");
        //sht31_init(); 
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    else{
        while (esp_timer_get_time() < my_uplink_time) {
            // Busy wait
        }
    }
    //vTaskDelay(pdMS_TO_TICKS(100));
}

void task_uplink_gateway(void) {
    // --- Bước 4:  Gửi Gateway và nhận config ---
    ESP_LOGI(TAG, "Uplink GW");
    read_router_sensors(&uplink_packet.router_data);
    setup_lora_phy(FREQ_GLOBAL); // Về 433MHz

    // Gửi dữ liệu
    Lora_transmit_packet((uint8_t*)&uplink_packet, sizeof(uplink_packet));
    ESP_LOGI(TAG, "Sent! Mask: 0x%02X", uplink_packet.bitmask);

    // Nghe Config trong 200ms
    Lora_receive_continuous();
    int64_t cfg_wait = esp_timer_get_time();

    while (esp_timer_get_time() - cfg_wait < 500000){
        int len = Lora_receive_packet((uint8_t*)&cfg_gr, sizeof(cfg_gr));
        if (len >= sizeof(config_gateway_router_t) && cfg_gr.type == TYPE_CONFIG_GATEWAY_ROUTER && cfg_gr.id_router == ROUTER_ID) {
            saved_config = cfg_gr.router_config; // Cập nhật cấu hình Router
            ESP_LOGI(TAG, "Config Updated (Router)");
            ESP_LOGI(TAG, "Router %d: (%d, %d, %d)",ROUTER_ID,saved_config.temp_air_threshold,saved_config.humi_air_threshold,saved_config.soil_moist_threshold);        


            for(int k=0; k<MAX_NODES_PER_GW; k++) {
                child_node_configs[k].temp_air_threshold = cfg_gr.node_config[k].temp_air_threshold;
                child_node_configs[k].humi_air_threshold = cfg_gr.node_config[k].humi_air_threshold;
                child_node_configs[k].soil_moist_threshold = cfg_gr.node_config[k].soil_moist_threshold;
                ESP_LOGI(TAG, "Node %d: (%d, %d, %d)",k, child_node_configs[k].temp_air_threshold,child_node_configs[k].humi_air_threshold,child_node_configs[k].soil_moist_threshold);
            }
            save_config_nvs();
            ESP_LOGI(TAG, "Config Updated (Router + Nodes)");

            break;  
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
void go_to_deep_sleep(void) {
    // --- Bước 5: Deep Sleep ---
    int64_t next_beacon = t0_sync + (int64_t)current_period_sec * 1000000;  // Thời điểm beacon tiếp theo
    int64_t now = esp_timer_get_time();
    int64_t deep_sleep_us = next_beacon - now - 500000; // Trừ 200ms dự phòng
    if (deep_sleep_us < 1000) deep_sleep_us = 1000000; // ngủ tối thiểu 1s  
    ESP_LOGI(TAG, "CYCLE END. Deep Sleep %lld us", deep_sleep_us);
    Lora_sleep_mode();
    esp_sleep_enable_timer_wakeup(deep_sleep_us);
    esp_deep_sleep_start();
}

void app_main(void){ 
    sys_init();
    task_sync_gateway_1(); // Đồng bộ Gateway
    task_collect_nodes();
    task_wait_uplink();  
    task_uplink_gateway();
    go_to_deep_sleep();
}