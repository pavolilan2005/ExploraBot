/**
 * @file drive.c
 * @version 1.0.1
 * @brief Control del TB6612FNG, decodificación de encoders y captura del eco frontal.
 */
#include "robot.h"
#include "config.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdlib.h>

static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static const int encoder[2][2]={{34,35},{32,33}};
static int32_t ticks[2];
static uint8_t phase[2];
static uint32_t rising_us,echo_us,echo_ms;
static bool rising;
static const int8_t step[16]={0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};
/**
 * @brief Lee las dos fases del encoder como un valor de dos bits.
 * @param i Índice de rueda (0 izquierda, 1 derecha).
 * @return Estado actual de las fases A y B.
 */
static int levels(int i) {return gpio_get_level(encoder[i][0])*2+gpio_get_level(encoder[i][1]);}
/**
 * @brief Actualiza la cuenta firmada al detectar un flanco de cuadratura.
 * @param arg Índice de rueda codificado en el argumento de la interrupción.
 */
static void edge(void *arg) {
    int i=(intptr_t)arg;
    portENTER_CRITICAL_ISR(&lock);
    int next=levels(i);
    ticks[i]+=step[phase[i]*4+next]; phase[i]=next;
    portEXIT_CRITICAL_ISR(&lock);
}
void counts(int32_t out[2]) {
    portENTER_CRITICAL(&lock); out[0]=ticks[0]; out[1]=ticks[1]; portEXIT_CRITICAL(&lock);
}
/**
 * @brief Mide el ancho de ECHO entre el flanco ascendente y el descendente.
 * @param arg Argumento de la interrupción, sin uso.
 */
static void echo(void *arg) {
    uint32_t us=esp_timer_get_time();
    portENTER_CRITICAL_ISR(&lock);
    if(gpio_get_level(19)) {rising_us=us; rising=true;}
    else if(rising) {echo_us=us-rising_us; echo_ms=now_ms(); rising=false;}
    portEXIT_CRITICAL_ISR(&lock);
}
/**
 * @brief Genera un pulso TRIG de 10 µs en cada ciclo del sonar.
 * @param arg Argumento de FreeRTOS, sin uso.
 */
static void trigger_task(void *arg) {
    for(;;) {
        gpio_set_level(18,1); esp_rom_delay_us(10); gpio_set_level(18,0);
        vTaskDelay(pdMS_TO_TICKS(65));
    }
}
void sonar(int *mm,uint32_t *stamp) {
    portENTER_CRITICAL(&lock);
    uint32_t us=echo_us; *stamp=echo_ms;
    portEXIT_CRITICAL(&lock);
    *mm=us>=100 && us<=23500 ? (int)((us*343+1000)/2000) : -1;
}
/**
 * @brief Aplica el sentido y la magnitud del PWM a un canal del puente.
 * @param ch Canal LEDC.
 * @param pin1 Primera entrada de dirección.
 * @param pin2 Segunda entrada de dirección.
 * @param duty Consigna firmada entre -255 y 255.
 */
static void channel(int ch,int pin1,int pin2,int duty) {
    gpio_set_level(pin1,duty>0); gpio_set_level(pin2,duty<0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE,ch,abs(duty));
    ledc_update_duty(LEDC_LOW_SPEED_MODE,ch);
}
void motor(int left,int right) {
    if(!left && !right) gpio_set_level(23,0);
    channel(0,27,14,SIGNO_IZQ*left);
    channel(1,13,16,SIGNO_DER*right);
    if(left || right) gpio_set_level(23,1);
}
void drive_init(void) {
    gpio_config_t outs={.pin_bit_mask=(1ULL<<23)|(1ULL<<27)|(1ULL<<14)|(1ULL<<13)|(1ULL<<16)|(1ULL<<18),
                        .mode=GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&outs)); gpio_set_level(23,0);
    ledc_timer_config_t timer={.speed_mode=LEDC_LOW_SPEED_MODE,.duty_resolution=LEDC_TIMER_8_BIT,
        .timer_num=LEDC_TIMER_0,.freq_hz=12000,.clk_cfg=LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    for(int i=0;i<2;i++) {
        ledc_channel_config_t conf={.gpio_num=25+i,.speed_mode=LEDC_LOW_SPEED_MODE,.channel=i,.timer_sel=LEDC_TIMER_0};
        ESP_ERROR_CHECK(ledc_channel_config(&conf));
    }
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    gpio_config_t inputs={.pin_bit_mask=(1ULL<<32)|(1ULL<<33)|(1ULL<<34)|(1ULL<<35)|(1ULL<<19),
                          .mode=GPIO_MODE_INPUT,.intr_type=GPIO_INTR_ANYEDGE};
    ESP_ERROR_CHECK(gpio_config(&inputs));
    for(int i=0;i<2;i++) {
        phase[i]=levels(i);
        for(int j=0;j<2;j++) ESP_ERROR_CHECK(gpio_isr_handler_add(encoder[i][j],edge,(void*)(intptr_t)i));
    }
    ESP_ERROR_CHECK(gpio_isr_handler_add(19,echo,NULL));
    xTaskCreate(trigger_task,"sonar",2048,NULL,4,NULL);
}
