/**
 * @file environment.h
 * @version 1.0.1
 * @brief Interfaz de adquisición ambiental en modo forzado.
 */
#pragma once
#include "robot.h"
#ifdef __cplusplus
extern "C" {
#endif
/**
 * @brief Busca el BME680 en 0x76 y 0x77 y configura el muestreo con el calentador apagado.
 * @return Verdadero si el sensor quedó configurado.
 */
bool env_init(void);
/**
 * @brief Alterna el disparo de una conversión y la recogida del resultado en llamadas sucesivas.
 * @param[in,out] s Recibe temperatura, humedad, presión y marca de tiempo al obtener una muestra.
 */
void env_poll(sensors_t *s);
#ifdef __cplusplus
}
#endif
