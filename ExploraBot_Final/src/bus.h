/**
 * @file bus.h
 * @version 1.0.1
 * @brief Interfaz del bus I²C compartido por los sensores.
 */
#pragma once
#include "driver/i2c_master.h"
#ifdef __cplusplus
extern "C" {
#endif
extern i2c_master_bus_handle_t bus;
/**
 * @brief Inicializa el bus I²C maestro en SDA 21 y SCL 22.
 */
void bus_init(void);
/**
 * @brief Comprueba si un dispositivo reconoce su dirección en el bus.
 * @param address Dirección I²C de siete bits.
 * @return Verdadero si el dispositivo responde.
 */
bool probe(uint8_t address);
/**
 * @brief Escribe el índice del registro y lee la respuesta en una transacción combinada.
 * @param address Dirección I²C de siete bits.
 * @param reg Registro inicial.
 * @param[out] data Búfer con espacio para count bytes.
 * @param count Número de bytes solicitados.
 * @return ESP_OK en caso de éxito o el error del controlador.
 */
esp_err_t read_regs(uint8_t address,uint8_t reg,uint8_t *data,size_t count);
/**
 * @brief Envía el registro inicial y los datos en una sola escritura.
 * @param address Dirección I²C de siete bits.
 * @param reg Registro inicial.
 * @param data Bytes que se escribirán.
 * @param count Número de bytes, hasta 64.
 * @return ESP_OK en caso de éxito, ESP_ERR_INVALID_SIZE si excede 64 bytes o un error del bus.
 */
esp_err_t write_regs(uint8_t address,uint8_t reg,const uint8_t *data,size_t count);
#ifdef __cplusplus
}
#endif
