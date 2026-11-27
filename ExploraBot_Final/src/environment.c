/**
 * @file environment.c
 * @version 1.0.1
 * @brief Adquisición de temperatura, humedad y presión con el BME680.
 */
#include "environment.h"
#include "bus.h"
#include "bme68x.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static struct bme68x_dev dev;
static uint8_t addr;
static uint32_t next_ms;
static bool measuring;
/**
 * @brief Lee registros para el controlador Bosch.
 * @param reg Registro inicial.
 * @param[out] buf Búfer de destino.
 * @param n Número de bytes.
 * @param ctx Puntero a la dirección I²C activa.
 * @return Cero en caso de éxito o -1 si falla la transacción.
 */
static BME68X_INTF_RET_TYPE read_bme(uint8_t reg,uint8_t *buf,uint32_t n,void *ctx) {
    return read_regs(*(uint8_t*)ctx,reg,buf,n)==ESP_OK ? 0 : -1;
}
/**
 * @brief Escribe registros para el controlador Bosch.
 * @param reg Registro inicial.
 * @param buf Datos que se enviarán.
 * @param n Número de bytes.
 * @param ctx Puntero a la dirección I²C activa.
 * @return Cero en caso de éxito o -1 si falla la transacción.
 */
static BME68X_INTF_RET_TYPE write_bme(uint8_t reg,const uint8_t *buf,uint32_t n,void *ctx) {
    return write_regs(*(uint8_t*)ctx,reg,buf,n)==ESP_OK ? 0 : -1;
}
/**
 * @brief Proporciona al controlador Bosch su retardo en microsegundos.
 * @param us Duración de la espera.
 * @param ctx Contexto del controlador, sin uso.
 */
static void wait_us(uint32_t us,void *ctx) {
    (void)ctx;
    esp_rom_delay_us(us);
}
bool env_init(void) {
    dev.intf=BME68X_I2C_INTF; dev.read=read_bme; dev.write=write_bme;
    dev.delay_us=wait_us; dev.intf_ptr=&addr;
    for(addr=0x76;addr<=0x77;addr++) {
        if(!probe(addr) || bme68x_init(&dev)!=BME68X_OK) continue;
        struct bme68x_conf conf={.os_temp=BME68X_OS_2X,.os_pres=BME68X_OS_2X,.os_hum=BME68X_OS_2X};
        struct bme68x_heatr_conf heater={.enable=BME68X_DISABLE};
        return bme68x_set_conf(&conf,&dev)==0 &&
               bme68x_set_heatr_conf(BME68X_FORCED_MODE,&heater,&dev)==0;
    }
    return false;
}
void env_poll(sensors_t *s) {
    uint32_t now=now_ms();
    if((int32_t)(now-next_ms)<0) return;
    if(!measuring) {
        measuring=bme68x_set_op_mode(BME68X_FORCED_MODE,&dev)==0;
        next_ms=now+(measuring?75:1000);
        return;
    }
    struct bme68x_data data;
    uint8_t n=0;
    if(bme68x_get_data(BME68X_FORCED_MODE,&data,&n,&dev)==0 && n) {
        s->temp_c=data.temperature; s->pressure_hpa=data.pressure/100.0f;
        s->humidity=data.humidity; s->env_ms=now;
    }
    measuring=false; next_ms=now+925;
}
