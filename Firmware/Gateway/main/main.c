#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#include "esp_wifi.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_tls.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <sys/param.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"

#include "lwip/sockets.h"
#include "lwip/dns.h"
#include "lwip/netdb.h"
#include "lwip/err.h"
#include "lwip/sys.h"

#include "mqtt_client.h"
#include "cJSON.h"
#include "sx1278.h"
#include "lora_protocol.h"




//_________________________________________________Wifi__________________________________________________

#define EXAMPLE_ESP_WIFI_SSID      "401"
#define EXAMPLE_ESP_WIFI_PASS      "29012002"
#define EXAMPLE_ESP_MAXIMUM_RETRY  5


static EventGroupHandle_t s_wifi_event_group;


#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static const char *WIFI_TAG = "wifi station";
static int s_retry_num = 0;


static void event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data)// Xử lý event
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < EXAMPLE_ESP_MAXIMUM_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(WIFI_TAG, "retry to connect to the AP");
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
        ESP_LOGI(WIFI_TAG,"connect to the AP fail");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(WIFI_TAG, "got ip:" IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();

    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_STA_GOT_IP,
                                                        &event_handler,
                                                        NULL,
                                                        &instance_got_ip));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = EXAMPLE_ESP_WIFI_SSID,
            .password = EXAMPLE_ESP_WIFI_PASS,

        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA) );
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config) );
    ESP_ERROR_CHECK(esp_wifi_start() );

    ESP_LOGI(WIFI_TAG, "wifi_init_sta finished.");

}

//___________________________________________________________________________________________________________________

//___________________________________________________________________________________________________________________

#define TB_HOST           "mqtt://192.168.23.104:1883"   
#define TB_TOKEN          "yxy2b7vbxctp730t99dc" 
#define GATEWAY_TOPIC     "v1/gateway/telemetry"
#define GATEWAY_ATTRIBUTE "v1/gateway/attribute"
#define ROUTER_COUNT      20
#define PERIOD_DEFAULT    30
    typedef struct {
        float temp_air;
        float humi_air;
        float soil_moist;
    } node_value_t;

    typedef struct {
        float temp_air_threshold;
        float humi_air_threshold;
        float soil_moist_threshold;             
    } server_value_t;

    typedef struct{  
        node_value_t data;
        server_value_t config;
        bool is_online;
    } node_profile_t;

    typedef struct{
        node_profile_t router;
        node_profile_t child_node[4];
    }router_group_t;

router_group_t g_router[ROUTER_COUNT];

uint16_t g_period = PERIOD_DEFAULT; // Second

SemaphoreHandle_t xConfigMutex = NULL;



//___________________________________________________________________________________________________________________
//                                             MQTT Task
//___________________________________________________________________________________________________________________
static const char *TAG_MQTT = "MQTT";
static esp_mqtt_client_handle_t mqtt_client = NULL; 

static void log_error_if_nonzero(const char *message, int error_code)
{
    if (error_code != 0) {
        ESP_LOGE(TAG_MQTT, "Last error %s: 0x%x", message, error_code);
    }
}

void handle_gateway_attributes(const char *data);

int DownloadSetupFirstTime = 0;

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
{
    ESP_LOGD(TAG_MQTT, "Event dispatched from event loop base=%s, event_id=%" PRIi32 "", base, event_id);
    esp_mqtt_event_handle_t event = event_data;
    esp_mqtt_client_handle_t client = event->client;

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_CONNECTED");
        // 1. Subscribe topic dành cho Node con (Gateway API)
        esp_mqtt_client_subscribe(client, "v1/gateway/attributes", 0);
        
        // 2. Subscribe topic dành cho chính Gateway (Shared Attributes)
        esp_mqtt_client_subscribe(client, "v1/devices/me/attributes", 0);
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_DISCONNECTED");
        DownloadSetupFirstTime = 0;
        break;

    case MQTT_EVENT_SUBSCRIBED:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_SUBSCRIBED, msg_id=%d", event->msg_id);
        break;

    case MQTT_EVENT_UNSUBSCRIBED:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_UNSUBSCRIBED, msg_id=%d", event->msg_id);
        break;
    case MQTT_EVENT_PUBLISHED:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_PUBLISHED, msg_id=%d", event->msg_id);
        break;
    case MQTT_EVENT_DATA:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_DATA");
        printf("TOPIC=%.*s\r\n", event->topic_len, event->topic);
        printf("DATA=%.*s\r\n", event->data_len, event->data);


        if (strstr(event->topic, "v1/gateway/attributes") || strstr(event->topic, "v1/devices/me/attributes")) {
            handle_gateway_attributes(event->data);
            ESP_LOGW(TAG_MQTT, "Processed gateway attributes............................................................");
        }
        break;

    case MQTT_EVENT_ERROR:
        ESP_LOGI(TAG_MQTT, "MQTT_EVENT_ERROR");
        if (event->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
            log_error_if_nonzero("reported from esp-tls", event->error_handle->esp_tls_last_esp_err);
            log_error_if_nonzero("reported from tls stack", event->error_handle->esp_tls_stack_err);
            log_error_if_nonzero("captured as transport's socket errno",  event->error_handle->esp_transport_sock_errno);
            ESP_LOGI(TAG_MQTT, "Last errno string (%s)", strerror(event->error_handle->esp_transport_sock_errno));

        }
        break;
    default:
        ESP_LOGI(TAG_MQTT, "Other event id:%d", event->event_id);
        break;
    }
}

static void mqtt_app_start(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = TB_HOST,
        .credentials.username = TB_TOKEN,
    };
    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);

    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);
}


void update_thresholds_from_json(cJSON *attributes, server_value_t *config, const char *name) {
    // Temp Air
    cJSON *l_temp = cJSON_GetObjectItemCaseSensitive(attributes, "temp_air_threshold");
    if (cJSON_IsNumber(l_temp)) {
            config->temp_air_threshold = (float)l_temp->valuedouble;
            ESP_LOGI("JSON", "[%s] New temp_air_threshold: %.2f", name, config->temp_air_threshold);
    }
    // Humi Air
    cJSON *l_humi = cJSON_GetObjectItemCaseSensitive(attributes, "humi_air_threshold");
    if (cJSON_IsNumber(l_humi)) {
            config->humi_air_threshold = (float)l_humi->valuedouble;
            ESP_LOGI("JSON", "[%s] New humi_air_threshold: %.2f", name, config->humi_air_threshold);
    }
    // Soil Moist
    cJSON *l_soil = cJSON_GetObjectItemCaseSensitive(attributes, "soil_moist_threshold");
    if (cJSON_IsNumber(l_soil)) {
            config->soil_moist_threshold = (float)l_soil->valuedouble;
            ESP_LOGI("JSON", "[%s] New soil_moist_threshold: %.2f", name, config->soil_moist_threshold);
    }
}

//Hàm sử lý json
void handle_gateway_attributes(const char *data) {
    // [LOG 5] Thời điểm nhận lệnh từ Server
    int64_t cmd_rx_time = esp_timer_get_time();
    printf("TEST_CMD_RX,Gw_Start,%lld\n", cmd_rx_time/1000);

    cJSON *root = cJSON_Parse(data);
    if (root == NULL) {
        ESP_LOGE("JSON", "Parse Failed");
        return;
    }

    // --- 1. ƯU TIÊN XỬ LÝ SHARED ATTRIBUTES (ROOT LEVEL) ---
    // Khi chỉnh Shared Attribute trên TB, nó gửi về: {"period": 60}
    cJSON *l_period_root = cJSON_GetObjectItemCaseSensitive(root, "period");
    if (cJSON_IsNumber(l_period_root)) {
        if (xSemaphoreTake(xConfigMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_period = l_period_root->valueint;
            xSemaphoreGive(xConfigMutex);
            ESP_LOGW("JSON", "Updated Global Period (Root): %d", g_period);
        }
    }

    // --- 2. XỬ LÝ GATEWAY API (NESTED DATA) ---
    // Khi dùng Gateway API: {"device": "...", "data": {"period": ...}}
    cJSON *attributes = cJSON_GetObjectItemCaseSensitive(root, "data");
    
    // Nếu có object "data", ta mới xử lý tiếp logic cũ
    if (cJSON_IsObject(attributes)) {
        // Check Period trong data (nếu có)
        cJSON *l_period_data = cJSON_GetObjectItemCaseSensitive(attributes, "period");
        if (cJSON_IsNumber(l_period_data)) {
            if (xSemaphoreTake(xConfigMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_period = l_period_data->valueint;
                xSemaphoreGive(xConfigMutex);
                ESP_LOGW("JSON", "Updated Global Period (Data): %d", g_period);
            }
        }

        // XỬ LÝ THEO TỪNG THIẾT BỊ (Logic cũ của bạn)
        cJSON *device_node = cJSON_GetObjectItemCaseSensitive(root, "device");
        if (cJSON_IsString(device_node)) {
            const char *node_name = device_node->valuestring;
            
            // ... (Giữ nguyên logic tách chuỗi Router/Child của bạn ở đây) ...
            int router_idx = -1;
            int child_idx = -1;
            char *dot_ptr = strchr(node_name, '.');

            if (dot_ptr == NULL) {
                router_idx = atoi(node_name);
            } else {
                char temp_name[10];
                strncpy(temp_name, node_name, dot_ptr - node_name);
                temp_name[dot_ptr - node_name] = '\0';
                router_idx = atoi(temp_name);
                ESP_LOGW("JSON", "router_idx = %d",router_idx);
                child_idx = atoi(dot_ptr+1);
                ESP_LOGW("JSON", "child_idx = %d",child_idx);
            }

            if (router_idx >= 0 && router_idx < ROUTER_COUNT) {
                if (xSemaphoreTake(xConfigMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                    server_value_t *target_config = NULL; // Initialize to NULL safety
                    
                    if (child_idx == -1) {
                         target_config = &g_router[router_idx].router.config;
                    } else if (child_idx >= 0 && child_idx < 4) {
                         target_config = &g_router[router_idx].child_node[child_idx].config;
                    }

                    if (target_config != NULL) {
                        update_thresholds_from_json(attributes, target_config, node_name);
                    }
                    xSemaphoreGive(xConfigMutex);
                }
            }
        }
    }

    cJSON_Delete(root);
}



static void send_data_to_server(esp_mqtt_client_handle_t client, int target_router_id) {
    if (client == NULL || !g_router[target_router_id].router.is_online) {
        ESP_LOGW("MQTT_GW", "Router %d Offline or Client Null", target_router_id);
        return;
    }

    cJSON *root = cJSON_CreateObject();
    if (root == NULL) return;

    char device_name[16]; 

    // --- Xử lý Router ---
    cJSON *router_data = cJSON_CreateArray();
    cJSON *r_val = cJSON_CreateObject();
    cJSON_AddNumberToObject(r_val, "temp", g_router[target_router_id].router.data.temp_air);
    cJSON_AddNumberToObject(r_val, "humi", g_router[target_router_id].router.data.humi_air);
    cJSON_AddNumberToObject(r_val, "soil_moist", g_router[target_router_id].router.data.soil_moist);
    cJSON_AddItemToArray(router_data, r_val);
    
    snprintf(device_name, sizeof(device_name), "%d", target_router_id);
    cJSON_AddItemToObject(root, device_name, router_data);

    // --- Xử lý Node ---
    for (int i = 0; i < 4; i++) {
        if (g_router[target_router_id].child_node[i].is_online) {
            cJSON *node_data = cJSON_CreateArray();
            cJSON *n_val = cJSON_CreateObject();
            cJSON_AddNumberToObject(n_val, "temp", g_router[target_router_id].child_node[i].data.temp_air);
            cJSON_AddNumberToObject(n_val, "humi", g_router[target_router_id].child_node[i].data.humi_air);
            cJSON_AddNumberToObject(n_val, "soil_moist", g_router[target_router_id].child_node[i].data.soil_moist);
            cJSON_AddItemToArray(node_data, n_val);

            snprintf(device_name, sizeof(device_name), "%d.%d", target_router_id, i);
            cJSON_AddItemToObject(root, device_name, node_data);
        }
    }

    char *payload = cJSON_PrintUnformatted(root);
    if (payload != NULL) {
        int msg_id = esp_mqtt_client_publish(client, "v1/gateway/telemetry", payload, 0, 0, 0);
        if (msg_id < 0) {
            ESP_LOGE("MQTT_GW", "Publish failed!");
        } else {
            ESP_LOGI("MQTT_GW", "Sent: %s", payload);

            g_router[target_router_id].router.is_online = false;
            for(int i=0; i<4; i++) g_router[target_router_id].child_node[i].is_online = false;
        }
        free(payload);
    }

    cJSON_Delete(root);
}

//_______________________________________________________________________________________________
//                                                   Timer
//_______________________________________________________________________________________________

esp_timer_handle_t beacon_timer; // Timer cho chu kỳ lớn
esp_timer_handle_t slot_timer;   // Timer cho từng Slot của Router
esp_timer_handle_t t_part1_timer;// Timer cho khoảng thời gian Router - Node
TaskHandle_t lora_task_handle;   // Để đánh thức Task LoRa

// 1. Callback cho Beacon (Chu kỳ lớn)
void IRAM_ATTR beacon_timer_callback(void* arg) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(lora_task_handle, (1 << 30), eSetBits, &xHigherPriorityTaskWoken);
    
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

// 2. Callback cho t_part1 (Giai đoạn chuẩn bị)
void IRAM_ATTR t_part1_timer_callback(void* arg) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(lora_task_handle, (1 << 29), eSetBits, &xHigherPriorityTaskWoken);
    
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

// 3. Callback cho Slot (Chu kỳ 500ms luân phiên)
void IRAM_ATTR slot_timer_callback(void* arg) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xTaskNotifyFromISR(lora_task_handle, (1 << 31), eSetBits, &xHigherPriorityTaskWoken);
    
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

//______________________________________________________________________________________________________________
//                                                   Task gửi tuần tự dữ liệu
//______________________________________________________________________________________________________________

static router_group_t l_router_snapshot[ROUTER_COUNT];
static bool changed[ROUTER_COUNT];
static config_gateway_router_t config_frame[ROUTER_COUNT];
// [THÊM MỚI] Biến đếm số lần cần gửi lại config cho Router (để đảm bảo Router nhận được)
static uint8_t pending_config_count[ROUTER_COUNT] = {0};
void send_beacon_to_routers(uint16_t period_input){
    beacon_gateway_router_t beacon_send = {
        .type = TYPE_BEACON_GATEWAY_ROUTER,
        .period = period_input,
    };
    Lora_transmit_packet((uint8_t *)&beacon_send, sizeof(beacon_gateway_router_t));
}

void send_config_to_router(int target_router_id){
    Lora_transmit_packet((uint8_t *)&config_frame[target_router_id], sizeof(config_gateway_router_t));
    // [LOG 6] Thời điểm lệnh rời khỏi Gateway xuống Router (End Latency tại Gateway)
    // Dùng để tính "Set cấu hình ngưỡng" 
    ESP_LOGI("SEND CONFIG", "Router %d: %d, %d, R:(%d, %d, %d), 0:(%d, %d, %d), 1:(%d, %d, %d), 2:(%d, %d, %d), 3:(%d, %d, %d)"
        ,target_router_id
        ,config_frame[target_router_id].type
        ,config_frame[target_router_id].id_router
        ,config_frame[target_router_id].router_config.temp_air_threshold
        ,config_frame[target_router_id].router_config.humi_air_threshold
        ,config_frame[target_router_id].router_config.soil_moist_threshold
        ,config_frame[target_router_id].node_config[0].temp_air_threshold
        ,config_frame[target_router_id].node_config[0].humi_air_threshold
        ,config_frame[target_router_id].node_config[0].soil_moist_threshold
        ,config_frame[target_router_id].node_config[1].temp_air_threshold
        ,config_frame[target_router_id].node_config[1].humi_air_threshold
        ,config_frame[target_router_id].node_config[1].soil_moist_threshold
        ,config_frame[target_router_id].node_config[2].temp_air_threshold
        ,config_frame[target_router_id].node_config[2].humi_air_threshold
        ,config_frame[target_router_id].node_config[2].soil_moist_threshold
        ,config_frame[target_router_id].node_config[3].temp_air_threshold
        ,config_frame[target_router_id].node_config[3].humi_air_threshold
        ,config_frame[target_router_id].node_config[3].soil_moist_threshold);

        
    printf("TEST_CMD_SENT,Gw_Sent_Router_%d,%lld\n",target_router_id, esp_timer_get_time()/1000);
}

void receive_data_from_router(int target_router_id, TickType_t timeout_ms) {
    data_router_gateway_t rx_buffer;
    Lora_receive_continuous();

    // 2. Sử dụng TimeOut của FreeRTOS để quản lý tổng thời gian chờ
    TimeOut_t xTimeOut;
    TickType_t xTicksToWait = pdMS_TO_TICKS(timeout_ms);
    vTaskSetTimeOutState(&xTimeOut);
    ESP_LOGW("LORA", "Slot %d, receiving...",target_router_id);
    while (true) {
        // 3. Kiểm tra gói tin (Polling cực nhanh)
        int size = Lora_receive_packet((uint8_t*)&rx_buffer, sizeof(rx_buffer));

        if (size > 0) {
            // Kiểm tra đúng định dạng và đúng Router ID
            if (rx_buffer.type == TYPE_DATA_ROUTER_GATEWAY && rx_buffer.id_router == target_router_id) {
                ESP_LOGI("LORA", "Success: Received from Router %d", target_router_id);

                g_router[target_router_id].router.data.temp_air   = lora_to_float(rx_buffer.router_data.temp_air);
                g_router[target_router_id].router.data.humi_air   = lora_to_float(rx_buffer.router_data.humi_air);
                g_router[target_router_id].router.data.soil_moist = lora_to_float(rx_buffer.router_data.soil_moist);
                g_router[target_router_id].router.is_online = true;

                ESP_LOGI("LORA", "%d, %d, %d",rx_buffer.router_data.temp_air, rx_buffer.router_data.humi_air, rx_buffer.router_data.soil_moist);



                for(int j = 0;j < 4; j++){
                    bool is_node_active = (rx_buffer.bitmask & (1 << j));
                    g_router[target_router_id].child_node[j].is_online = is_node_active;
                    
                    if (is_node_active) {
                        g_router[target_router_id].child_node[j].data.temp_air   = lora_to_float(rx_buffer.node_data[j].temp_air);
                        g_router[target_router_id].child_node[j].data.humi_air   = lora_to_float(rx_buffer.node_data[j].humi_air);
                        g_router[target_router_id].child_node[j].data.soil_moist = lora_to_float(rx_buffer.node_data[j].soil_moist);
                        ESP_LOGI("LORA", "Updated Node %d.%d data: %d, %d, %d", target_router_id, j, rx_buffer.node_data[j].temp_air, rx_buffer.node_data[j].humi_air, rx_buffer.node_data[j].soil_moist);
                    }
                }
                int rssi = lora_packet_rssi(); 
                float snr = lora_packet_snr(); 
                printf("TEST_RF_RG,GW,%d,%d,%f,Mask_0x%02X,%lld\n", target_router_id, rssi, snr, rx_buffer.bitmask, esp_timer_get_time()/1000);
                Lora_standby_mode();
                return; 
            } else {
                ESP_LOGW("LORA", "Wrong ID: Got %d, want %d", rx_buffer.id_router, target_router_id);
                // Không thoát, tiếp tục vòng lặp để đợi gói tiếp theo cho đến khi timeout
            }
        } else if (size < 0) {
            ESP_LOGE("LORA", "CRC Error!");
        }

        // 4. Kiểm tra xem đã hết thời gian chưa
        if (xTaskCheckForTimeOut(&xTimeOut, &xTicksToWait)) {
            ESP_LOGE("LORA", "Timeout: Router %d non-responsive", target_router_id);
            break;
        }
        vTaskDelay(1); 
    }
    printf("TEST_RF_RG,GW,%d,0,0,ERROR,%lld\n",target_router_id, esp_timer_get_time()/1000);
    Lora_standby_mode();
    return;
}

// void lora_gateway_task(void *pvParameters) {
//     uint32_t notify_val;
//     int current_router_idx = 0;
//     uint16_t current_period_sec = PERIOD_DEFAULT; // Giá trị mặc định
//     uint32_t t_part1_ms = 2; //

//     // Khởi tạo các Timer (nhưng chưa chạy)
//     const esp_timer_create_args_t b_args = {.callback = &beacon_timer_callback, .name = "beacon"};
//     const esp_timer_create_args_t s_args = {.callback = &slot_timer_callback, .name = "slot"};
//     const esp_timer_create_args_t p1_args = {.callback = &t_part1_timer_callback, .name = "part1_timer"};

//     esp_timer_create(&b_args, &beacon_timer);
//     esp_timer_create(&s_args, &slot_timer);
//     esp_timer_create(&p1_args, &t_part1_timer);


//     // Kích hoạt chu kỳ ĐẦU TIÊN ngay lập tức
//     xTaskNotify(xTaskGetCurrentTaskHandle(), (1 << 30), eSetBits); //Ghi sẵn bit 30 vào 32bit

//     while (1) {
//         // --- BƯỚC 1: Đợi ngắt Timer của Beacon ---
//         ESP_LOGI("LORAGW", "Waiting for Beacon trigger...");
//         xTaskNotifyWait(0, 0xFFFFFFFF, &notify_val, portMAX_DELAY); // treo cho đến khi có notify_val

//         if (notify_val & (1 << 30)) {


//             // --- BƯỚC 2: Cập nhật chu kỳ mới từ biến toàn cục (MQTT Task đã ghi vào) ---
//             if (xSemaphoreTake(xConfigMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
//                 current_period_sec = g_period; // 'period' là biến toàn cục bạn đã cập nhật
//                 xSemaphoreGive(xConfigMutex);
//             }

//             // --- BƯỚC 3: Hẹn giờ cho chu kỳ TIẾP THEO ---
//             esp_timer_start_once(beacon_timer, (uint64_t)current_period_sec * 1000000);
//             ESP_LOGI("TIMER", "Setup timer period %d", current_period_sec);


//             // --- BƯỚC 4: Thực hiện các tác vụ của chu kỳ HIỆN TẠI ---

//             send_beacon_to_routers(current_period_sec);
//             ESP_LOGI("LORAGW", "Send beacon successfully");

//             //Chờ Router - Node hoạt động xong
//             esp_timer_start_once(t_part1_timer, (uint64_t)t_part1_ms * 1000000);
//             ESP_LOGI("LORAGW", "Waiting for Working Router-Node...");


//             //Lưu biến g_router vào 1 biến cục bộ
//             if (xSemaphoreTake(xConfigMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                
//                 for (int i = 0; i < ROUTER_COUNT; i++) {
                
//                     if (memcmp(&g_router[i].router.config, &l_router_snapshot[i].router.config, sizeof(server_value_t)) != 0) {
//                         l_router_snapshot[i].router.config = g_router[i].router.config;
//                         changed[i] = true;
                        
//                     }
                    
//                     // So sánh 4 Node con
//                     for (int j = 0; j < 4; j++) {
//                         if (memcmp(&g_router[i].child_node[j].config, &l_router_snapshot[i].child_node[j].config, sizeof(server_value_t)) != 0) {
//                             l_router_snapshot[i].child_node[j].config = g_router[i].child_node[j].config;
//                             changed[i] = true;
//                         }
//                     }

//                     if (changed[i]){
//                         config_frame[i] = (config_gateway_router_t) {
//                             .type = TYPE_CONFIG_GATEWAY_ROUTER,
//                             .id_router = i,
//                             .router_config = {
//                                 .temp_air_threshold = float_to_lora(l_router_snapshot[i].router.config.temp_air_threshold),
//                                 .humi_air_threshold = float_to_lora(l_router_snapshot[i].router.config.humi_air_threshold),
//                                 .soil_moist_threshold = float_to_lora(l_router_snapshot[i].router.config.soil_moist_threshold),
//                             },
//                             .node_config = {
//                                 [0] = { 
//                                     .temp_air_threshold = float_to_lora(l_router_snapshot[i].child_node[0].config.temp_air_threshold),
//                                     .humi_air_threshold = float_to_lora(l_router_snapshot[i].child_node[0].config.humi_air_threshold),
//                                     .soil_moist_threshold = float_to_lora(l_router_snapshot[i].child_node[0].config.soil_moist_threshold)
//                                 },
//                                 [1] = { 
//                                     .temp_air_threshold = float_to_lora(l_router_snapshot[i].child_node[1].config.temp_air_threshold),
//                                     .humi_air_threshold = float_to_lora(l_router_snapshot[i].child_node[1].config.humi_air_threshold),
//                                     .soil_moist_threshold = float_to_lora(l_router_snapshot[i].child_node[1].config.soil_moist_threshold)
//                                 },
//                                 [2] = { 
//                                     .temp_air_threshold = float_to_lora(l_router_snapshot[i].child_node[2].config.temp_air_threshold),
//                                     .humi_air_threshold = float_to_lora(l_router_snapshot[i].child_node[2].config.humi_air_threshold),
//                                     .soil_moist_threshold = float_to_lora(l_router_snapshot[i].child_node[2].config.soil_moist_threshold)
//                                 },
//                                 [3] = { 
//                                     .temp_air_threshold = float_to_lora(l_router_snapshot[i].child_node[3].config.temp_air_threshold),
//                                     .humi_air_threshold = float_to_lora(l_router_snapshot[i].child_node[3].config.humi_air_threshold),
//                                     .soil_moist_threshold = float_to_lora(l_router_snapshot[i].child_node[3].config.soil_moist_threshold)
//                                 }
//                             }
//                         };   
//                     }    
//                 }
//                 xSemaphoreGive(xConfigMutex);
//             }

//             ESP_LOGI("LORAGW", "Done Config frame");
//             xTaskNotifyWait(0, (1 << 29), &notify_val, portMAX_DELAY);
//             if (notify_val & (1 << 29)){
//                 ESP_LOGI("LORAGW", "Staring Router");
//                 // --- BƯỚC 6: Bắt đầu gửi luân phiên (TDMA) ---
//                 current_router_idx = 0;
//                 esp_timer_start_periodic(slot_timer, 350000); // Ngắt mỗi 0.5s
//                 xTaskNotify(xTaskGetCurrentTaskHandle(), (1 << 31), eSetBits);
//                 while (current_router_idx < ROUTER_COUNT) {
//                     // Đợi cờ báo "Hết 1 Slot"
//                     xTaskNotifyWait(0, (1 << 31), &notify_val, portMAX_DELAY);
//                     if (notify_val & (1 << 31)) {
//                         // Chốt dữ liệu của Router vừa xong và gửi MQTT

//                         receive_data_from_router(current_router_idx, 200); //Đợi lâu nhất chay dc la 300ms
//                         ESP_LOGI("LORAGW", "receive_data_from_router done on Router %d", current_router_idx);


//                         if (changed[current_router_idx]) {
//                             ESP_LOGI("LORAGW", "Having config in Router %d", current_router_idx);

//                             send_config_to_router(current_router_idx);
//                             changed[current_router_idx] = false;

//                             ESP_LOGI("LORAGW", "Sent config of Router %d", current_router_idx);

//                         }else{
//                             ESP_LOGI("LORAGW", "Have no config in Router %d", current_router_idx);
//                         }

//                         send_data_to_server(mqtt_client, current_router_idx);
//                         ESP_LOGI("LORAGW", "send_data_to_server on Router %d", current_router_idx);

//                         ESP_LOGI("LORAGW", "Slot %d finished...................................................", current_router_idx);
//                         current_router_idx++;
//                     }
//                 }
//                 // --- BƯỚC 7: Kết thúc 20 Router, tắt Timer Slot ---
//                 esp_timer_stop(slot_timer);

//                 uint32_t stray_val;
//                 xTaskNotifyWait(0xFFFFFFFF, 0xFFFFFFFF, &stray_val, 0);

//                 ESP_LOGI("LORAGW", "Cycle finished. Sleeping until next Beacon...");
//             } 
//         }
//     }
// }
// ==================== CODE GATEWAY TỐI ƯU ====================

void lora_gateway_task(void *pvParameters) {
    uint32_t notify_val;
    int current_router_idx = 0;
    uint16_t current_period_sec = PERIOD_DEFAULT; 
    uint32_t t_part1_ms = 2; // Thời gian chờ Router-Node đo đạc

    // Khởi tạo các Timer
    const esp_timer_create_args_t b_args = {.callback = &beacon_timer_callback, .name = "beacon"};
    const esp_timer_create_args_t s_args = {.callback = &slot_timer_callback, .name = "slot"};
    const esp_timer_create_args_t p1_args = {.callback = &t_part1_timer_callback, .name = "part1_timer"};

    esp_timer_create(&b_args, &beacon_timer);
    esp_timer_create(&s_args, &slot_timer);
    esp_timer_create(&p1_args, &t_part1_timer);

    // Kích hoạt chu kỳ đầu tiên
    xTaskNotify(xTaskGetCurrentTaskHandle(), (1 << 30), eSetBits);

    while (1) {
        ESP_LOGI("LORAGW", "Waiting for Beacon trigger...");
        xTaskNotifyWait(0, 0xFFFFFFFF, &notify_val, portMAX_DELAY);

        if (notify_val & (1 << 30)) {
            // 1. Cập nhật Period MỚI NHẤT từ MQTT (Mutex bảo vệ)
            if (xSemaphoreTake(xConfigMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                current_period_sec = g_period; // Lấy giá trị mới nhất
                xSemaphoreGive(xConfigMutex);
            }
            
            // Log ra để bạn thấy nó đã nhận Period mới chưa
            ESP_LOGW("TIMER", ">>> START CYCLE. Period: %d seconds", current_period_sec);

            // 2. Cài đặt Timer cho chu kỳ SAU (Phải dùng Period hiện tại)
            esp_timer_start_once(beacon_timer, (uint64_t)current_period_sec * 1000000);

            // 3. Gửi Beacon với Period hiện tại xuống Router
            send_beacon_to_routers(current_period_sec);
            
            // 4. Chờ thời gian đo đạc (Part 1)
            esp_timer_start_once(t_part1_timer, (uint64_t)t_part1_ms * 1000000);
            
            // --- Đợi hết thời gian đo đạc ---
            xTaskNotifyWait(0, (1 << 29), &notify_val, portMAX_DELAY);
            
            if (notify_val & (1 << 29)){
                ESP_LOGI("LORAGW", "Starting Router Collection...");
                current_router_idx = 0;
                
                // Bắt đầu Timer Slot (350ms)
                esp_timer_start_periodic(slot_timer, 350000); 
                xTaskNotify(xTaskGetCurrentTaskHandle(), (1 << 31), eSetBits); // Kích hoạt slot 0
                
                // --- VÒNG LẶP THU THẬP TỪNG ROUTER ---
                while (current_router_idx < ROUTER_COUNT) {
                    // Chờ tín hiệu bắt đầu Slot
                    xTaskNotifyWait(0, (1 << 31), &notify_val, portMAX_DELAY);
                    
                    if (notify_val & (1 << 31)) {
                        if (xSemaphoreTake(xConfigMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                            bool is_diff = false;
                            
                            // So sánh Router Config
                            if (memcmp(&g_router[current_router_idx].router.config, 
                                       &l_router_snapshot[current_router_idx].router.config, 
                                       sizeof(server_value_t)) != 0) is_diff = true;

                            // So sánh Node Config (nếu Router chưa khác)
                            if (!is_diff) {
                                for (int j = 0; j < 4; j++) {
                                    if (memcmp(&g_router[current_router_idx].child_node[j].config, 
                                               &l_router_snapshot[current_router_idx].child_node[j].config, 
                                               sizeof(server_value_t)) != 0) {
                                        is_diff = true;
                                        break;
                                    }
                                }
                            }

                            if (is_diff) {
                                // 1. Cập nhật Snapshot để không check lại lần sau
                                l_router_snapshot[current_router_idx].router.config = g_router[current_router_idx].router.config;
                                for(int k=0; k<4; k++) l_router_snapshot[current_router_idx].child_node[k].config = g_router[current_router_idx].child_node[k].config;
                                
                                // 2. Đóng gói dữ liệu Config
                                config_frame[current_router_idx].type = TYPE_CONFIG_GATEWAY_ROUTER;
                                config_frame[current_router_idx].id_router = current_router_idx;
                                
                                // Map dữ liệu từ Float sang LoRa
                                config_frame[current_router_idx].router_config.temp_air_threshold = float_to_lora(g_router[current_router_idx].router.config.temp_air_threshold);
                                config_frame[current_router_idx].router_config.humi_air_threshold = float_to_lora(g_router[current_router_idx].router.config.humi_air_threshold);
                                config_frame[current_router_idx].router_config.soil_moist_threshold = float_to_lora(g_router[current_router_idx].router.config.soil_moist_threshold);
                                
                                for(int k=0; k<4; k++) {
                                    config_frame[current_router_idx].node_config[k].temp_air_threshold = float_to_lora(g_router[current_router_idx].child_node[k].config.temp_air_threshold);
                                    config_frame[current_router_idx].node_config[k].humi_air_threshold = float_to_lora(g_router[current_router_idx].child_node[k].config.humi_air_threshold);
                                    config_frame[current_router_idx].node_config[k].soil_moist_threshold = float_to_lora(g_router[current_router_idx].child_node[k].config.soil_moist_threshold);
                                }

                                // 3. [KÍCH HOẠT GỬI LẠI] Reset bộ đếm gửi thành 3 lần
                                pending_config_count[current_router_idx] = 3; 
                                ESP_LOGW("LORAGW", "Detected NEW Config for Router %d. Will force send 3 times.", current_router_idx);
                            }
                            xSemaphoreGive(xConfigMutex);
                        }

                        // --- GIAO TIẾP LORA ---
                        // 1. Nhận dữ liệu (Ưu tiên nhận trước để Router xả buffer)
                        receive_data_from_router(current_router_idx, 200);

                        // 2. Gửi Config (Nếu còn lượt gửi trong hàng đợi)
                        if (pending_config_count[current_router_idx] > 0) {
                            send_config_to_router(current_router_idx);
                            pending_config_count[current_router_idx]--; // Trừ 1 lượt
                            ESP_LOGI("LORAGW", "Sent Config to Router %d (Remaining retries: %d)", current_router_idx, pending_config_count[current_router_idx]);
                        }

                        // 3. Đẩy lên MQTT
                        send_data_to_server(mqtt_client, current_router_idx);
                        
                        ESP_LOGI("LORAGW", "Slot %d finished.", current_router_idx);
                        current_router_idx++;
                    }
                }
                
                // Kết thúc chu kỳ
                esp_timer_stop(slot_timer);
                uint32_t stray_val;
                xTaskNotifyWait(0xFFFFFFFF, 0xFFFFFFFF, &stray_val, 0); // Xả notify thừa
                ESP_LOGI("LORAGW", "Cycle finished. Sleeping...");
            } 
        }
    }
}
void app_main(void)
{

    // Khởi tạo và check lỗi ban đầu của mọi ESP32
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
      ESP_ERROR_CHECK(nvs_flash_erase());
      ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    xConfigMutex = xSemaphoreCreateMutex();
    if (xConfigMutex == NULL) {
        ESP_LOGE("SYS", "Failed to create Mutex");
    }
    //Khởi tạo wifi
    wifi_init_sta();

    //Khởi tạo LoRa
    ESP_LOGI("SYS","Init Lora");
    if(Lora_init()==0){
        while(1){
            ESP_LOGI("SYS", "Lora init failed");
        }
    }
    // Config Lora (carrier frequency= 433MHz, cr=4/5, bandwidth=125KHz, spreading factor=7 )
    Lora_set_frequency(433e6);
    Lora_set_coding_rate(1);
    Lora_set_bandwidth(125);
    Lora_set_spreading_factor(7);
    Lora_set_TX_power(5);
    Lora_set_sync_word(0x12); //Same in Router
    Lora_enable_CRC(); 

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE, portMAX_DELAY);

    //Gửi Task
    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI("SYS", "Wi-Fi OK. Starting Telemetry sender task...");
        
        
        mqtt_app_start();

        xTaskCreate(lora_gateway_task, "lora_gateway_task", 8192, NULL, 10, &lora_task_handle);


    } else {
        ESP_LOGE("SYS", "Wi-Fi Failed. Telemetry sender task not started.");
    }
}