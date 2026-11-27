/**
 * @file robot.h
 * @version 1.0.26
 * @brief Datos de sensores e interfaces de adquisición y movimiento.
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_timer.h"
#ifdef __cplusplus
extern "C" {
#endif
/**
 * @brief Obtiene el reloj monotónico usado por el firmware.
 * @return Milisegundos desde el arranque, módulo 2³².
 */
static inline uint32_t now_ms(void) {return (uint32_t)(esp_timer_get_time()/1000);}
/** @brief Instantánea de sensores. Las marcas de tiempo están en ms desde el arranque y cero indica ausencia de muestra. */
typedef struct {
    bool ready;
    bool mag_online;       /**< El QMC completó su inicialización. */
    uint32_t mag_sample_ms; /**< Instante de la lectura anterior al filtro magnético. */
    float mag_raw[3], mag_cal[3]; /**< Vectores XYZ crudo y corregido en microteslas. */
    float accel_delta_g; /**< Diferencia respecto a la gravedad medida en reposo al arrancar, en g. */
    float gyro_dps, magnetic_deg, temp_c, humidity, pressure_hpa;
    uint32_t gyro_ms, magnetic_ms, env_ms, tof_ms[2];
    int tof_mm[2], tof_raw_mm[2], tof_status[2];
} sensors_t;
/**
 * @brief Crea la tarea que inicializa y sondea los dispositivos I²C.
 */
typedef struct { float b[3], a[3][3], minimum, maximum; } mag_cal_t;
void sensors_set_mag_cal(const mag_cal_t *value);
void sensors_start(void);
/**
 * @brief Copia el conjunto de muestras publicado por la tarea de sensores.
 * @param[out] out Destino de la instantánea.
 */
void sensors_snapshot(sensors_t *out);
/**
 * @brief Configura el puente en reposo, el PWM, las interrupciones de los encoders y el sonar.
 */
void drive_init(void);
/**
 * @brief Aplica consignas de rueda y deshabilita el puente cuando ambas valen cero.
 * @param left PWM izquierdo entre -255 y 255, positivo hacia adelante.
 * @param right PWM derecho con la misma convención.
 */
void motor(int left,int right);
/**
 * @brief Copia ambos contadores dentro de la misma sección crítica.
 * @param[out] out Cuentas acumuladas de izquierda y derecha, en ese orden.
 */
void counts(int32_t out[2]);
/**
 * @brief Convierte la duración del último eco en distancia, sin filtrar por antigüedad.
 * @param[out] mm Distancia frontal en milímetros o -1 si el pulso está fuera de rango.
 * @param[out] stamp Instante del último eco completo en milisegundos desde el arranque, o cero si aún no llegó.
 */
void sonar(int *mm,uint32_t *stamp);
#ifdef __cplusplus
}
#endif
