#ifndef LORA_PROTOCOL_H
#define LORA_PROTOCOL_H

#include <stdint.h>


typedef enum{
    TYPE_DATA_NODE_ROUTER = 0x00,
    TYPE_DATA_ROUTER_GATEWAY = 0x01,
    TYPE_BEACON_ROUTER_NODE = 0x02,
    TYPE_BEACON_GATEWAY_ROUTER = 0x03,
    TYPE_CONFIG_ROUTER_NODE = 0x04,
    TYPE_CONFIG_GATEWAY_ROUTER = 0x05,
} packet_type_t;


typedef struct __attribute__((packed)) {
    uint16_t temp_air;
    uint16_t humi_air;
    uint16_t soil_moist;
} data_profile_t;

typedef struct __attribute__((packed)) {
    uint16_t temp_air_threshold;
    uint16_t humi_air_threshold;
    uint16_t soil_moist_threshold;
} config_profile_t;

static inline uint16_t float_to_lora(float val) { return (uint16_t)(val * 10.0f + 0.5f); }
static inline float lora_to_float(uint16_t val) { return (float)val / 10.0f; }

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t id_router; 
    uint8_t id_node;
    data_profile_t node_data;
} data_node_router_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t id_router;
    uint8_t bitmask;
    data_profile_t router_data;
    data_profile_t node_data[4]; // nếu mở rộng thì nên thêm thành node_data[8]
} data_router_gateway_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t id_router;
    uint16_t period;
} beacon_router_node_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint16_t period;
} beacon_gateway_router_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t id_router; 
    uint8_t id_node;
    config_profile_t node_config;
} config_router_node_t;

typedef struct __attribute__((packed)) {
    uint8_t type;
    uint8_t id_router;
    config_profile_t router_config;
    config_profile_t node_config[4]; // nếu mở rộng thì nên thêm thành node_data[8]
} config_gateway_router_t;

#endif