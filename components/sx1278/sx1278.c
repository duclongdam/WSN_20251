#include <stdio.h>
#include <string.h> 
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "sx1278.h"

//     Register definitions 
#define RegFifo                  0x00 
#define RegOpMode                0x01 
#define RegFrMsb                 0x06 
#define RegFrMid                 0x07 
#define RegFrLsb                 0x08 
#define RegPaConfig              0x09 
#define RegLna                   0x0C 
#define RegFifoAddrPtr           0x0D
#define RegFifoTxBaseAddr        0x0E 
#define RegFifoRxBaseAddr        0x0F 
#define RegFifoRxCurrentAddr     0x10 
#define RegIrqFlagsMask          0x11 
#define RegIrqFlags              0x12 
#define RegRxNbBytes             0x13 
#define REG_PKT_RSSI_VALUE       0x1A
#define REG_PKT_SNR_VALUE        0x19
#define RegModemConfig1          0x1D 
#define RegModemConfig2          0x1E 
#define RegPreambleMsb           0x20 
#define RegPreambleLsb           0x21 
#define RegPayloadLength         0x22 
#define RegFifoRxByteAddr        0x25
#define RegModemConfig3          0x26 
#define RegDetectOptimize        0x31 
#define RegDetectionThreshold    0x37 
#define RegSyncWord              0x39 
#define RegDIOMapping_1          0x40
#define RegDIOMapping_2          0x41
#define RegVersion               0x42

// Transceiver Mode 
#define Mode_LongRange          0x80 
#define Mode_Sleep              0x00
#define Mode_StandBy            0x01 
#define Mode_Tx                 0x03 
#define Mode_Rx_Continuous      0x05
#define Mode_Rx_Single          0x06 
#define Mode_CAD                0x07 

#define IRQ_Tx_Done_Mask                   0x08 
#define IRQ_PAYLOAD_CRC_ERROR_Mask         0x20
#define IRQ_RX_Done_Mask                   0x40

// PA Config
#define PA_Boost                0x80 
// config SPI bus 
#define PIN_MOSI                23             
#define PIN_MISO                19
#define PIN_SCK                 18
#define PIN_CS                  5 
#define PIN_RST                 14 
#define PIN_DIO0                26

#define Timeout_Reset           100
#define TAG                     "LORA"
#define Max_Lora_Payload        255

static spi_device_handle_t _spi;
static long _frequency;
static int _send_packet_lost = 0;
static int _sbw=0 ;

// write value to Register 
void Lora_write_reg (uint8_t reg, uint8_t value){
    uint8_t out[2]={ reg|0x80 , value};
    uint8_t in[2]; 
    spi_transaction_t t={
        .length = 8 * sizeof(out),
        .tx_buffer = out,
        .rx_buffer = in, 
    };
    spi_device_transmit(_spi,&t);
}
// write value to buffer 
void Lora_write_buffer (uint8_t reg,uint8_t *val , uint8_t len ){
    uint8_t buffer[Max_Lora_Payload+1]; 
    buffer[0]= reg|0x80; 
    memcpy(&buffer[1],val,len);
    spi_transaction_t t={
        .length=8*(len+1),
        .tx_buffer = buffer
    };
    spi_device_polling_transmit(_spi,&t);

}
// read the current value of a Register 
uint8_t Lora_read_reg(int reg){
    uint8_t out[2],in[2]; 
    out[0]=reg & 0x7F; 
    out[1]=0xFF; 
    spi_transaction_t t={
        .length = 8*sizeof(out),
        .tx_buffer = out, 
        .rx_buffer = in, 
    };
    spi_device_transmit(_spi,&t);
    return in[1];
}
// read buffer 
void Lora_read_buffer(uint8_t reg, uint8_t *val, int len){
    if(len>Max_Lora_Payload) len=Max_Lora_Payload; 
    uint8_t tx_buf[len+1];
    uint8_t rx_buf[len+1];
    //
    memset(tx_buf,0,len+1);
    tx_buf[0]=reg & 0x7F; 
    spi_transaction_t t={
        .length = 8*(len+1),
        .tx_buffer= tx_buf, 
        .rx_buffer= rx_buf
    }; 
    spi_device_polling_transmit(_spi,&t); 
    memcpy(val,&rx_buf[1],len); 
}

// Reset sx1278 
void Lora_Reset(){
    gpio_set_level(PIN_RST,0);
    vTaskDelay(pdMS_TO_TICKS(1));
    gpio_set_level(PIN_RST,1);
    vTaskDelay(pdMS_TO_TICKS(10));
}

// configure explicit mode 
void Lora_explicit(){
    Lora_write_reg(RegModemConfig1,Lora_read_reg(RegModemConfig1)&0xFE);
}

// configure Standby mode 
void Lora_standby_mode(){
    Lora_write_reg(RegOpMode,Mode_LongRange|Mode_StandBy);
}

// configure Sleep mode 
void Lora_sleep_mode(){
    Lora_write_reg(RegOpMode,Mode_LongRange|Mode_Sleep);
}

//Sets the radio transceiver in receive mode.
void Lora_receive_continuous(){ 
    Lora_write_reg(RegOpMode,Mode_LongRange|Mode_Rx_Continuous); 
}
void Lora_receive_single(){
    Lora_write_reg(RegOpMode,Mode_LongRange|Mode_Rx_Single);
}
// config Lora Tx mode 
void Lora_Tx_mode(){
    Lora_write_reg(RegOpMode,Mode_LongRange|Mode_Tx);
}
// configure Carrier frequence 
void Lora_set_frequency (long frequency){
    _frequency=frequency; 
    uint64_t Frk= ((uint64_t)_frequency<<19)/32000000; 

    Lora_write_reg(RegFrMsb,(uint8_t)(Frk>>16));
    Lora_write_reg(RegFrMid,(uint8_t)(Frk>>8));
    Lora_write_reg(RegFrLsb,(uint8_t)(Frk>>0));
}

// configure Tx power 
void Lora_set_TX_power(uint8_t level ){
    if(level<2)  level=2;
    else if(level>17) level=17; 
    Lora_write_reg(RegPaConfig,PA_Boost|(level-2));
}
//set spreading factor (sf: 6-12)
void Lora_set_spreading_factor(uint8_t sf){
    if(sf<6) sf=6;
    else if (sf>12) sf=12; 
    if (sf==6){
        Lora_write_reg(RegDetectOptimize,0x05);
        Lora_write_reg(RegDetectionThreshold,0x0C);
    }
    else{
        Lora_write_reg(RegDetectOptimize,0x03);
        Lora_write_reg(RegDetectionThreshold,0x0A);
    }
    Lora_write_reg(RegModemConfig2,(Lora_read_reg(RegModemConfig2)&0x0F)| ((sf<<4)&0xF0) );
}

// set mapping of pin DIO0 to DIO5 
void Lora_set_DIO_mapping(uint8_t DIO,uint8_t mode){
    uint8_t _mode ; 
    if(DIO<4){
        _mode=Lora_read_reg(RegDIOMapping_1);
        if(DIO==0){
            _mode = _mode & 0x3F; 
            _mode = _mode |(mode<<6);
        }
        else if(DIO==1){
            _mode = _mode & 0xCF; 
            _mode = _mode | (mode<<4);
        }
        else if(DIO==2){
            _mode = _mode & 0xF3; 
            _mode = _mode | (mode<<2);
        }
        else if (DIO==3){
            _mode = _mode & 0xFC; 
            _mode = _mode | mode; 
        }
        Lora_write_reg(RegDIOMapping_1,_mode);
      //  ESP_LOGD(TAG,"RegDIOMapping_1=0x%02x",_mode);
    }
    if(4<=DIO){
        _mode = Lora_read_reg(RegDIOMapping_2);
        if(DIO==4){
            _mode = _mode & 0x3F; 
            _mode = _mode | (mode<<6); 
        }
        else if (DIO==5){
            _mode = _mode & 0xCF; 
            _mode = _mode | (mode<<4);
        }
        Lora_write_reg(RegDIOMapping_2,_mode);
       // ESP_LOGD(TAG,"RegDIOMapping_2=0x%02x",_mode);
    }
}

// Get mapping of DIO
int Lora_get_DIO_mapping(uint8_t DIO){
    uint8_t _mode ; 
    if(DIO<4){
        _mode=Lora_read_reg(RegDIOMapping_1);
        if(DIO==0){
            return((_mode>>6)&0x03);
        }
        else if(DIO==1){
            return ((_mode>>4)&0x03); 
        }
        else if(DIO==2){
            return ((_mode>>2)&0x03); 
        }
        else if(DIO==3){
            return (_mode&0x03); 
        }
    }
    if(4<=DIO){
        _mode = Lora_read_reg(RegDIOMapping_2);
        if(DIO==4){
            return ((_mode>>6)&0x03); 
        }
        else if(DIO==5){
            return ((_mode>>4)&0x03); 
        }
    }
    return 0 ; 
}

// set bandwidth 
void Lora_set_bandwidth(int bw_khz){
     uint8_t bw_val; 
     switch (bw_khz) {
        case 7:    bw_val = 0x00; break; // 7.8 kHz
        case 10:   bw_val = 0x01; break; // 10.4 kHz
        case 15:   bw_val = 0x02; break; // 15.6 kHz
        case 20:   bw_val = 0x03; break; // 20.8 kHz
        case 31:   bw_val = 0x04; break; // 31.25 kHz
        case 41:   bw_val = 0x05; break; // 41.7 kHz
        case 62:   bw_val = 0x06; break; // 62.5 kHz
        case 125:  bw_val = 0x07; break; // 125 kHz
        case 250:  bw_val = 0x08; break; // 250 kHz
        case 500:  bw_val = 0x09; break; // 500 kHz
        default:   bw_val = 0x07; break; // default 125 kHz
    }
    uint8_t ret=Lora_read_reg(RegModemConfig1)&0x0F;
    ret=ret|(bw_val<<4);
    Lora_write_reg(RegModemConfig1,ret);
    _sbw=bw_val;
}
// get band width 
int Lora_get_bandwidth(){
    return ((Lora_read_reg(RegModemConfig1)>>4)&0x0F);
}
// set coding rate (cr: 1-->4)
void Lora_set_coding_rate(int cr){
    if(cr<1) cr=1; 
    else if (cr>4) cr=4;
    Lora_write_reg(RegModemConfig1,(Lora_read_reg(RegModemConfig1)&0xF1)|(cr<<1));
}
// get coding rate 
int Lora_get_coding_rate(){
    return (Lora_read_reg(RegModemConfig1)>>1)&0x07; 
}

// set size of preamble 
void Lora_set_preamble_length(long length){
    Lora_write_reg(RegPreambleMsb,(uint8_t)(length>>8));
    Lora_write_reg(RegPreambleLsb,(uint8_t)(length));
}
// get size of preamble 
long Lora_get_preamble_length(){
    long ret=((Lora_read_reg(RegPreambleMsb))<<8) | Lora_read_reg(RegPreambleLsb);
    return ret ; 
}
//set Sync word 
void Lora_set_sync_word(int sw)
{
   Lora_write_reg(RegSyncWord, sw);
}
// enable packet CRC 
void Lora_enable_CRC(){
    Lora_write_reg(RegModemConfig2,Lora_read_reg(RegModemConfig2)|0x04);
}
// disable packet CRC 
void Lora_disable_CRC(){
    Lora_write_reg(RegModemConfig2,Lora_read_reg(RegModemConfig2)&0xFB);
}
// lora init 
int Lora_init(){

    gpio_set_direction(PIN_RST,GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_CS,GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_CS,1); 
    
    // config spi bus 
    esp_err_t ret; 
    spi_bus_config_t  spi_config={
        .mosi_io_num = PIN_MOSI, 
        .miso_io_num = PIN_MISO, 
        .sclk_io_num = PIN_SCK, 
        .quadwp_io_num = -1, 
        .quadhd_io_num = -1, 
        .max_transfer_sz = 256, 
    } ;

    ret=spi_bus_initialize(VSPI_HOST,&spi_config,1);
    ESP_ERROR_CHECK(ret);

    // config device sx1278 
    spi_device_interface_config_t dev_config={
        .mode=0, // CPOL=0  CPHA=0 
        .clock_speed_hz=9*1000*1000, // 9MHz
        .spics_io_num = PIN_CS, 
        .queue_size = 7, 
        .flags = 0 , 
    };
    ret = spi_bus_add_device(VSPI_HOST, &dev_config, &_spi);
    ESP_ERROR_CHECK(ret); 

    Lora_Reset();
    // check version 
    uint8_t version; 
    uint8_t i=0; 
    for(i=0 ; i<Timeout_Reset; i++){
        version=Lora_read_reg(RegVersion);
        if(version==0x12) break; 
        vTaskDelay(2);
    }
    if(i==Timeout_Reset) return 0 ; 

    Lora_sleep_mode(); // Fifo is cleared 
    Lora_write_reg(RegFifoTxBaseAddr,0);
    Lora_write_reg(RegFifoRxBaseAddr,0);
    Lora_write_reg(RegLna,Lora_read_reg(RegLna)| 0x03);
    Lora_write_reg(RegModemConfig3,0x04);
    Lora_set_TX_power(17);

    Lora_standby_mode();
    return 1; 
}
// Lora transmit packet 
void Lora_transmit_packet(uint8_t *buf,uint8_t size){
    Lora_standby_mode();
    Lora_write_reg(RegFifoAddrPtr,0);
    Lora_write_buffer(RegFifo,buf,size);
    Lora_write_reg(RegPayloadLength,size);
    Lora_Tx_mode();
    int loop = 0;
    int max_retry;
    if (_sbw < 2) {
       max_retry = 500;
    } else if (_sbw < 4) {
       max_retry = 250;
    } else if (_sbw < 6) {
       max_retry = 125;
    } else if (_sbw < 8) {
       max_retry = 60;
    } else {
       max_retry = 30;
    }
    while(1){
        int irq=Lora_read_reg(RegIrqFlags);
        if((irq & IRQ_Tx_Done_Mask)==IRQ_Tx_Done_Mask) break;
        loop++; 
        if(loop==max_retry) break; 
        vTaskDelay(2);
    }
    if (loop==max_retry) _send_packet_lost++; // count packet lost 
    Lora_write_reg(RegIrqFlags,0x08);
    Lora_sleep_mode(); 
}
// Lora receive packet 
int Lora_receive_packet(uint8_t* buf,int size){
    int len =0; 
    uint8_t irq; 

        irq=Lora_read_reg(RegIrqFlags);
        if( irq & IRQ_RX_Done_Mask){
            if(irq&IRQ_PAYLOAD_CRC_ERROR_Mask){ 
                Lora_write_reg(RegIrqFlags,0xFF);
                return -1;
            } 

            // read payload
            len=Lora_read_reg(RegRxNbBytes);
            // Set Fifo pointer 
            Lora_write_reg(RegFifoAddrPtr,Lora_read_reg(RegFifoRxCurrentAddr));
            if(len>size) len=size;
            Lora_read_buffer(RegFifo,buf,len);// Rx Ok 
            Lora_write_reg(RegIrqFlags,0xFF);
            return len; 
        }

    // check interrupt 
    return 0 ;  
}

int Lora_received_packet(){
    if (Lora_read_reg(RegIrqFlags)&IRQ_RX_Done_Mask) return 1; 
    return 0 ;
}
// Lora get irq 
uint8_t Lora_get_irq(){
    return (Lora_read_reg(RegIrqFlags));
}
// Lora get packet lost 
int Lora_get_packet_lost(){
   return _send_packet_lost;
}
int lora_packet_rssi(void)
{
   return (Lora_read_reg(REG_PKT_RSSI_VALUE) - (_frequency < 868E6 ? 164 : 157));
}
float 
lora_packet_snr(void)
{
   return ((int8_t)Lora_read_reg(REG_PKT_SNR_VALUE)) * 0.25;
}