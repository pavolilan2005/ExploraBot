/**
 * @file bus.c
 * @version 1.0.1
 * @brief Transacciones I²C y registro de dispositivos por dirección de siete bits.
 */
#include "bus.h"
#include <string.h>
i2c_master_bus_handle_t bus;
// All transactions after bootstrap belong to the sensor task.
static i2c_master_dev_handle_t devices[128];
void bus_init(void) {
    i2c_master_bus_config_t cfg = {.i2c_port=0,.sda_io_num=21,.scl_io_num=22,
        .clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,.flags.enable_internal_pullup=true};
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg,&bus));
}
bool probe(uint8_t a) {return i2c_master_probe(bus,a,15)==ESP_OK;}
/**
 * @brief Registra el dispositivo a 100 kHz y reutiliza su identificador en accesos posteriores.
 * @param a Dirección I²C de siete bits.
 * @return ESP_OK si el dispositivo está registrado, o el error del controlador.
 */
static esp_err_t attach(uint8_t a) {
    if (devices[a]) return ESP_OK;
    i2c_device_config_t cfg={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=a,.scl_speed_hz=100000};
    return i2c_master_bus_add_device(bus,&cfg,&devices[a]);
}
esp_err_t read_regs(uint8_t a,uint8_t reg,uint8_t *data,size_t count) {
    esp_err_t err=attach(a);
    return err==ESP_OK ? i2c_master_transmit_receive(devices[a],&reg,1,data,count,20) : err;
}
esp_err_t write_regs(uint8_t a,uint8_t reg,const uint8_t *data,size_t count) {
    uint8_t packet[65]={reg};
    if(count>sizeof(packet)-1) return ESP_ERR_INVALID_SIZE;
    memcpy(packet+1,data,count);
    esp_err_t err=attach(a);
    return err==ESP_OK ? i2c_master_transmit(devices[a],packet,count+1,20) : err;
}
