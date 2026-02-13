
#ifndef _SX1278_H_
#define _SX1278_H_


void Lora_write_reg (uint8_t reg, uint8_t value);
void Lora_write_buffer (uint8_t reg,uint8_t *val , uint8_t len );
uint8_t Lora_read_reg(int reg);
void Lora_read_buffer(uint8_t reg,uint8_t *val, int len);
void Lora_Reset();
void Lora_explicit();
void Lora_standby_mode();
void Lora_sleep_mode();
void Lora_receive_continuous();
void Lora_receive_single();
void Lora_Tx_mode();
void Lora_set_frequency (long frequency);
void Lora_set_TX_power(uint8_t level );
void Lora_set_spreading_factor(uint8_t sf);
void Lora_set_DIO_mapping(uint8_t DIO,uint8_t mode);
int Lora_get_DIO_mapping(uint8_t DIO);
void Lora_set_bandwidth(int bw_khz);
int Lora_get_bandwidth();
void Lora_set_coding_rate(int cr);
int Lora_get_coding_rate();
void Lora_set_preamble_length(long length);
long Lora_get_preamble_length();
void Lora_set_sync_word(int sw);
void Lora_enable_CRC();
void Lora_disable_CRC();
int Lora_init();
void Lora_transmit_packet(uint8_t *buf,uint8_t size);
int Lora_receive_packet(uint8_t *buf,int size);
int Lora_received_packet();
uint8_t Lora_get_irq();
int Lora_get_packet_lost();
int lora_packet_rssi(void);
float lora_packet_snr(void);
#endif 
