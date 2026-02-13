    #include <stdio.h>
    #include <string.h>
    #include <stdlib.h>
    #include <inttypes.h>
    #include "freertos/FreeRTOS.h"
    #include "freertos/task.h"
    #include "driver/spi_master.h"
    #include "driver/spi_common.h"
    #include "driver/gpio.h"
    #include "esp_log.h"
    #include "esp_sleep.h"
    #include "esp_timer.h"
    #include "esp_system.h"
    #include "nvs_flash.h"
    #include "sx1278.h"
    #include "sht31.h"
    #include "soil_moisture.h"
    #include "lora_protocol.h"
    #define TIME_SLOT_MS    250
    #define GUARD_TIME_MS   30

    #define TAG         "Node_000"
    // Cấu hình I2C cho cảm biến SHT3x
    #define I2C_SDA_PIN GPIO_NUM_21   // SDA
    #define I2C_SCL_PIN GPIO_NUM_22   // SCL
    #define I2C_PORT    I2C_NUM_0     // Port I2C 0
    // SPI LORA
    #define PIN_MOSI                23             
    #define PIN_MISO                19
    #define PIN_SCK                 18
    #define PIN_CS                  5 
    #define PIN_RST                 14 
    #define PIN_DIO0                26
    // I2C SHT31 

    //Led alarm 
    #define PIN_LED_Temp            2
    #define PIN_LED_Hum             12
    #define PIN_LED_SM              13

    // time 
    #define Time_out_beacon         60000   // ms 
    #define Time_out_config         500   // ms
    // Node_ID, Router_ID
    #define Router_ID               0 
    #define Node_ID                 0
    // Node state 
    typedef enum{
        Node_Boot, 
        Node_Rx_Beacon, 
        Node_Measure, 
        Node_Tx,
        Node_Rx_Config, 
        Node_Sleep
    } Node_state_t;
    
    int64_t get_beacon_time;
    // Global Variables 
    static Node_state_t state=Node_Boot;        // Initial state 
    static soil_moisture_t soil;                // Soil Moisture Sensor 

    data_node_router_t Node_data; 
    RTC_DATA_ATTR beacon_router_node_t Node_beacon; 
    RTC_DATA_ATTR config_router_node_t Node_config; 

    /* 
    void save_config(config_router_node_t *cfg)
    {
        nvs_handle_t h;
        nvs_open("cfg", NVS_READWRITE, &h);
        nvs_set_u16(h, "t", cfg->node_config.temp_air_threshold);
        nvs_set_u16(h, "h", cfg->node_config.humi_air_threshold);
        nvs_set_u16(h,"sm",cfg->node_config.soil_moist_threshold);
        nvs_commit(h);
        nvs_close(h);
    }
    void load_config()
    {
        nvs_handle_t h;
        nvs_open("cfg", NVS_READONLY, &h);
        nvs_get_u16(h, "t", &Node_config.node_config.temp_air_threshold);
        nvs_get_u16(h, "h", &Node_config.node_config.humi_air_threshold);
        nvs_get_u16(h, "sm", &Node_config.node_config.soil_moist_threshold);
        nvs_close(h);
    }
    */
    void set_up (){
        // set gpio 
        esp_err_t err; 
        gpio_config_t io_config={
            .mode=GPIO_MODE_OUTPUT, 
            .intr_type=GPIO_INTR_DISABLE, 
            .pin_bit_mask= (1ULL<<PIN_LED_Hum)|(1ULL << PIN_LED_Temp)|(1ULL << PIN_LED_SM), 
            .pull_down_en=GPIO_PULLDOWN_ENABLE, 
            .pull_up_en=GPIO_PULLUP_DISABLE
        };
        gpio_config(&io_config);

        // initialize nvs
        nvs_flash_init();
    // load_config(); 

        // init lora 
        ESP_LOGI(TAG,"Init Lora");
        int state = Lora_init();
        vTaskDelay(10); 
        if(state==0){
            while(1){
                ESP_LOGI(TAG, "Lora init failed");
                vTaskDelay(20);
            }
        }
        // Config Lora (carrier frequency= 433.2MHz, cr=4/5, bandwidth=125KHz, spreading factor=7 )
        Lora_set_frequency(433.2e6);
        Lora_set_coding_rate(1);
        Lora_set_bandwidth(125);
        Lora_set_spreading_factor(7);
        Lora_set_TX_power(5); 
        Lora_enable_CRC(); 
        // init Sensor 
            ESP_LOGI(TAG, "Initializing sensors...");
        // init sht31
        sht31_init();
        // Khởi tạo cảm biến độ ẩm đất (ADC1_CH6 = GPIO34)
        err = soil_moisture_init(&soil, ADC_UNIT_1, ADC_CHANNEL_3, 3850, 1550);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Soil moisture init failed: %s (continuing with SHT3x only)", esp_err_to_name(err));
        } else {
            ESP_LOGI(TAG, "Soil moisture sensor initialized");
        }
        if(esp_reset_reason()!=ESP_RST_DEEPSLEEP){
            Node_beacon.period=5; // default periodic: 10s
            Node_config.node_config.temp_air_threshold=400; // 40*C
            Node_config.node_config.humi_air_threshold=850; //85% 
            Node_config.node_config.soil_moist_threshold=700; // 70%
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    // Task Receive Beacon
    void Task_Rx_Beacon(){
        int32_t remaining_time=Time_out_beacon; 
        int64_t start_time=esp_timer_get_time();
        ESP_LOGI(TAG,"Receive beacon");

        Lora_receive_continuous();
        while(remaining_time>0){
            uint8_t size=Lora_receive_packet((uint8_t *)&Node_beacon,sizeof(Node_beacon)); // Time out if not receive beacon 
            if(size>0){  
            ESP_LOGI(TAG,"%d",size);
            ESP_LOGI(TAG,"Received. Check beacon");
            ESP_LOGW(TAG,"Data: %d %d %d",Node_beacon.type,Node_beacon.id_router,Node_beacon.period);
                if((Node_beacon.type==TYPE_BEACON_ROUTER_NODE)&&(Node_beacon.id_router==Router_ID)){
                    ESP_LOGI(TAG,"Beacon: %d %d %d \n",Node_beacon.type,Node_beacon.id_router,Node_beacon.period); 
                    ESP_LOGI(TAG,"Is beacon"); 

                    get_beacon_time = esp_timer_get_time();
                    state=Node_Measure;
                    Lora_sleep_mode();
                    return; 
                } 
                else{
                    // Receive an incorrect packet, recalculate the remaining_time
                    ESP_LOGI(TAG,"Is not beacon");
                    int64_t passed_time=(esp_timer_get_time()-start_time)/1000;
                    remaining_time=Time_out_beacon-(int32_t)passed_time;
                }
            }
            else{
                // Time out 
                break; 
            }
        }
        Lora_sleep_mode(); 
        ESP_LOGI(TAG,"Miss Beacon");
        get_beacon_time = esp_timer_get_time();
        state=Node_Sleep; 
    }
    // Task Measure 
    void Task_Measure(){
        int64_t start_measure = esp_timer_get_time(); // Bắt đầu bấm giờ
        ESP_LOGI(TAG,"Measure");
        float temperature=0.0f ; 
        float humidity=0.0f; 
        // measure sht31
        if(sht31_single_shot(&temperature,&humidity) != ESP_OK){
            ESP_LOGI(TAG,"Read sht31 failed");
            Node_data.node_data.temp_air=9999; // This temp value is used to inform the server that it is an error value
            Node_data.node_data.humi_air=9999; // This hum value is used to inform the server that it is an error value 
        }
        else{
            ESP_LOGI(TAG,"Read Temp: %f, Hum: %f ",temperature,humidity);
            Node_data.node_data.temp_air=(uint16_t)(temperature*10); 
            Node_data.node_data.humi_air=(uint16_t)(humidity*10); 
        }
        // measure soil moisture
        if (soil_moisture_read(&soil) != ESP_OK)
        {
            ESP_LOGI(TAG,"Read Sm failed");
            Node_data.node_data.soil_moist=9999;// This SM value is used to inform the server that it is an error value 
        }
        else{
            ESP_LOGI(TAG,"Read SM: %f\n",soil.percentage);
            Node_data.node_data.soil_moist=(uint16_t)(soil.percentage*10); 
        }
        int64_t end_measure = esp_timer_get_time(); // Kết thúc bấm giờ
        // [LOG 1] Thời gian đo mẫu (Unit: ms) -> Điền vào cột "Thời gian đo một mẫu"
        printf("TEST_TIME_MEASURE,Node_%d,%lld\n", Node_ID, (end_measure - start_measure)/1000);
        // [LOG 2] Giá trị đo (như cũ) -> Điền vào Form 1 [cite: 34]
        printf("TEST_VAL,Node_%d,Temp_%.2f,Hum_%.2f,Soil_%.2f\n",Node_ID, temperature, humidity, soil.percentage);
        state=Node_Tx;
    }
    // Task Transmit Data 
    void Task_Tx(){
        // Alarm Led 
        if(Node_data.node_data.temp_air >Node_config.node_config.temp_air_threshold) gpio_set_level(PIN_LED_Temp,1);
        if(Node_data.node_data.humi_air>Node_config.node_config.humi_air_threshold) gpio_set_level(PIN_LED_Hum,1);
        if(Node_data.node_data.soil_moist>Node_config.node_config.soil_moist_threshold) gpio_set_level(PIN_LED_SM,1);
        // [LOG 3] Trạng thái Alarm -> Điền vào Mốc 4 (LED cảnh báo) 
         // 1 = Bật, 0 = Tắt
        int alarm_t = (Node_data.node_data.temp_air > Node_config.node_config.temp_air_threshold) ? 1 : 0;
        int alarm_h = (Node_data.node_data.humi_air > Node_config.node_config.humi_air_threshold) ? 1 : 0;
        int alarm_s = (Node_data.node_data.soil_moist > Node_config.node_config.soil_moist_threshold) ? 1 : 0;
        printf("TEST_ALARM,Node_%d,LED_Temp_%d,LED_Hum_%d,LED_Soil_%d\n",Node_ID, alarm_t, alarm_h, alarm_s);
        uint32_t delay_tdma = GUARD_TIME_MS + (Node_ID * TIME_SLOT_MS); // Guard Time + (Thứ tự Node * Thời gian mỗi Slot)
        ESP_LOGI(TAG,"TDMA Delay: %lu ms",delay_tdma);
        vTaskDelay(pdMS_TO_TICKS(delay_tdma));
        // Send Data 
        ESP_LOGI(TAG,"Transmit data");
        Node_data.type=TYPE_DATA_NODE_ROUTER; 
        Node_data.id_router=Router_ID; 
        Node_data.id_node=Node_ID;
        printf("TEST_TX_START,%d,%lld\n", Node_ID, esp_timer_get_time()/1000);
        Lora_transmit_packet((uint8_t *)&Node_data,sizeof(Node_data));
        state=Node_Rx_Config;
    }
    // Task Receive Config 
    void Task_Rx_Config(){
        ESP_LOGI(TAG, "Listening for Config...");
        int32_t remaining_time=Time_out_config; 
        int64_t start_time=esp_timer_get_time();
        bool config_received = false;
        ESP_LOGI(TAG,"Receive config");
        Lora_receive_continuous();
        while (remaining_time>0)
        {
            uint8_t size=Lora_receive_packet((uint8_t *)&Node_config,sizeof(Node_config));
            if(size>0){
                ESP_LOGI(TAG, "Packet RX, Size: %d, Type: %d", size, Node_config.type); 
                if((Node_config.type==TYPE_CONFIG_ROUTER_NODE)&&(Node_config.id_node==Node_ID)){ // Check type frame config and id node
                    ESP_LOGI(TAG,"%d %d %d",Node_config.node_config.temp_air_threshold,Node_config.node_config.humi_air_threshold,Node_config.node_config.soil_moist_threshold); 
                    ESP_LOGI(TAG,"Is config");  
                    // save_config(&Node_config);
                    config_received = true;
                    Lora_sleep_mode();         
                    break; 
                }
                else{
                    ESP_LOGW(TAG, "Wrong Packet (Type %d)", Node_config.type);
                    int64_t passed_time=(esp_timer_get_time()-start_time)/1000;
                    remaining_time=Time_out_config-(int32_t)passed_time; 
                }
            }
            else{
                break; 
            }
        }
        Lora_sleep_mode(); 
    if (config_received) {
        // Xử lý khi thành công (Lưu NVS hoặc chỉ update biến)
        ESP_LOGI(TAG, ">> CONFIG APPLIED <<");
    } else {
        // Chỉ in lỗi khi THỰC SỰ không nhận được gì
        ESP_LOGW(TAG, "Config Timeout / Not Received!");
    }
        state=Node_Sleep;
    }

    void app_main(void)
    {
        // Boot 
        // init GPIO, SPI, NVS, LoRa , SHT31, Soil moisture
        set_up();
        while(1){
            switch(state){
                case Node_Boot:
                    ESP_LOGI(TAG,"Boot");              
                    state=Node_Rx_Beacon; 
                    break; 
                case Node_Rx_Beacon: 
                    Task_Rx_Beacon(); 
                    break; 
                case Node_Measure: 
                    Task_Measure();               
                    break;
                case Node_Tx: 
                    Task_Tx(); 
                    break; 
                case Node_Rx_Config: 
                    Task_Rx_Config();
                    break; 
                case Node_Sleep:
                    uint64_t end_time = esp_timer_get_time();
                    uint64_t sleep_time;;
                    if ((end_time - get_beacon_time) > 100){
                        sleep_time = ((uint64_t)Node_beacon.period)* 1000000ULL - (end_time - get_beacon_time) - 1000000;
                        esp_sleep_enable_timer_wakeup(sleep_time);                   
                        ESP_LOGI(TAG,"Sleep:%lld ",sleep_time);
                        
                        esp_deep_sleep_start();
                        break; 
                    }else{
                        state=Node_Rx_Beacon;
                        break;
                    }
            }
        }

    }