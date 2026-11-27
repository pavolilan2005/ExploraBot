/**
 * @file sensors.cpp
 * @version 1.0.26
 * @brief Inicialización y muestreo de los sensores I²C desde una tarea FreeRTOS.
 */
#include "robot.h"
#include "bus.h"
#include "environment.h"
#include "VL53L0X.h"
#include "calibracion.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <cmath>
static sensors_t shared;
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static mag_cal_t custom;
static bool has_custom;
void sensors_set_mag_cal(const mag_cal_t *value) {
    portENTER_CRITICAL(&lock);
    custom=*value;
    has_custom=true;
    portEXIT_CRITICAL(&lock);
}
static VL53L0X tof[2];
static uint8_t imu;
static float bias, gravity[3];
/**
 * @brief Escribe un registro de un byte por I²C.
 * @param a Dirección de siete bits.
 * @param r Registro.
 * @param v Valor que se enviará.
 * @return Verdadero si la escritura termina correctamente.
 */
static bool write_byte(uint8_t a,uint8_t r,uint8_t v) {return write_regs(a,r,&v,1)==ESP_OK;}
/**
 * @brief Lee la velocidad angular del eje Z del MPU6050 antes de descontar el sesgo.
 * @param[out] v Velocidad en grados por segundo si la lectura tiene éxito.
 * @param[out] accel Aceleración en g de los tres ejes.
 * @return Verdadero si se recibió la muestra completa.
 */
static bool imu_sample(float &v,float accel[3]) {
    uint8_t b[14];
    if(read_regs(imu,0x3b,b,sizeof b)!=ESP_OK) return false;
    for(int i=0;i<3;i++) accel[i]=(int16_t)((b[2*i]<<8)|b[2*i+1])/16384.f;
    v=(int16_t)((b[12]<<8)|b[13])/131.0f;
    return true;
}
/**
 * @brief Identifica el MPU6050 y estima su sesgo con 150 lecturas en reposo.
 * @return Verdadero si la configuración, el sesgo y la varianza cumplen los criterios de arranque.
 */
static bool imu_init() {
    for(imu=0x68;imu<=0x69;imu++) {
        uint8_t id;
        if(!probe(imu) || read_regs(imu,0x75,&id,1)!=ESP_OK || id!=0x68) continue;
        if(!write_byte(imu,0x6b,1) || !write_byte(imu,0x1c,0) || !write_byte(imu,0x1b,0) || !write_byte(imu,0x1a,3)) continue;
        vTaskDelay(pdMS_TO_TICKS(100));
        float sum=0, squares=0;
        for(int i=0;i<150;i++) {
            float v,accel[3];
            if(!imu_sample(v,accel)) return false;
            for(int j=0;j<3;j++) gravity[j]+=accel[j]/150.f;
            sum+=v; squares+=v*v; vTaskDelay(pdMS_TO_TICKS(10));
        }
        bias=sum/150;
        return fabsf(bias)<8 && squares/150-bias*bias<1;
    }
    return false;
}
/**
 * @brief Verifica la identidad del QMC5883P y programa sus registros de medida.
 * @return Verdadero si el sensor responde y acepta la configuración.
 */
static bool mag_init() {
    uint8_t id;
    if(!probe(0x2c)||read_regs(0x2c,0,&id,1)!=ESP_OK||id!=0x80) return false;
    if(!write_byte(0x2c,0x0b,0x80)) return false;
    vTaskDelay(pdMS_TO_TICKS(15));
    return write_byte(0x2c,0x29,6)&&write_byte(0x2c,0x0b,8)&&write_byte(0x2c,0x0a,0xcd);
}
/**
 * @brief Aplica la calibración elipsoidal y filtra por magnitud y componente horizontal del campo.
 * @param[in,out] s Recibe el rumbo y su marca de tiempo cuando la muestra es válida.
 */
static void mag_poll(sensors_t &s) {
    uint8_t status,b[6];
    if(read_regs(0x2c,9,&status,1)!=ESP_OK || (status&3)!=1 || read_regs(0x2c,1,b,6)!=ESP_OK) return;
    portENTER_CRITICAL(&lock);
    mag_cal_t coeff=custom;
    bool use=has_custom;
    portEXIT_CRITICAL(&lock);
    const float *bias_mag=use?coeff.b:CAL_B;
    const float (*matrix)[3]=use?coeff.a:CAL_A;
    float raw[3],field[3]={};
    for(int i=0;i<3;i++) {
        s.mag_raw[i]=(int16_t)((b[2*i+1]<<8)|b[2*i])/37.5f;
        raw[i]=s.mag_raw[i]-bias_mag[i];
    }
    for(int i=0;i<3;i++) for(int j=0;j<3;j++) field[i]+=matrix[i][j]*raw[j];
    float horiz=hypotf(field[0],field[1]), norm=hypotf(horiz,field[2]);
    for(int i=0;i<3;i++) s.mag_cal[i]=field[i];
    s.mag_sample_ms=now_ms();
    if(norm>=(use?coeff.minimum:CAL_CAMPO_MIN_UT) && norm<=(use?coeff.maximum:CAL_CAMPO_MAX_UT) && horiz>0.1f*norm) {
        s.magnetic_deg=atan2f(-field[0],field[1])*57.29578f;
        s.magnetic_ms=s.mag_sample_ms;
    }
}
/**
 * @brief Asigna direcciones a los ToF por separado y publica muestras de los sensores disponibles.
 */
static void acquisition(void*) {
    bus_init();
    gpio_num_t pins[]={GPIO_NUM_4,GPIO_NUM_5};
    for(auto pin:pins) {gpio_set_direction(pin,GPIO_MODE_OUTPUT_OD); gpio_set_level(pin,0);}
    vTaskDelay(pdMS_TO_TICKS(10));
    bool online[2]={};
    for(int i=0;i<2;i++) {
        gpio_set_level(pins[i],1); vTaskDelay(pdMS_TO_TICKS(10));
        tof[i].setTimeout(100);
        if(probe(0x29) && tof[i].init()) {
            tof[i].setAddress(0x30+i);
            online[i]=probe(0x30+i) &&
                tof[i].setSignalRateLimit(0.1f) &&
                tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange,18) &&
                tof[i].setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange,14) &&
                tof[i].setMeasurementTimingBudget(33000);
        }
        if(online[i]) tof[i].startContinuous(60);
        else gpio_set_level(pins[i],0);
    }
    bool has_env=env_init(), has_mag=mag_init(), has_imu=imu_init();
    ESP_LOGI("sensores","ToF izq/der=%d/%d BME=%d QMC=%d MPU=%d",online[0],online[1],has_env,has_mag,has_imu);
    sensors_t s={};
    s.ready=true;
    s.mag_online=has_mag;
    for(;;) {
        float v,accel[3];
        if(has_imu && imu_sample(v,accel)) {
            float squared=0;
            for(int i=0;i<3;i++) {float d=accel[i]-gravity[i]; squared+=d*d;}
            s.accel_delta_g=sqrtf(squared);
            s.gyro_dps=v-bias; s.gyro_ms=now_ms();
        }
        for(int i=0;i<2;i++) {
            if(!online[i] || !(tof[i].readReg(0x13)&7)) continue;
            uint8_t data[12]={};
            tof[i].readMulti(0x14,data,12);
            bool leido=!tof[i].last_status;
            s.tof_status[i]=leido ? ((data[0]>>3)&15) : -1;
            bool valid=s.tof_status[i]==11;
            int mm=(data[10]<<8)|data[11];
            s.tof_raw_mm[i]=leido ? mm : -1;
            s.tof_mm[i]=valid && mm>0 && mm<=2000 ? mm:-1;
            s.tof_ms[i]=now_ms();
            tof[i].writeReg(0x0b,1);
        }
        if(has_env) env_poll(&s);
        if(has_mag) mag_poll(s);
        portENTER_CRITICAL(&lock); shared=s; portEXIT_CRITICAL(&lock);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
void sensors_snapshot(sensors_t *out) {
    portENTER_CRITICAL(&lock); *out=shared; portEXIT_CRITICAL(&lock);
}
void sensors_start(void) {xTaskCreate(acquisition,"sensores",6144,nullptr,4,nullptr);}
