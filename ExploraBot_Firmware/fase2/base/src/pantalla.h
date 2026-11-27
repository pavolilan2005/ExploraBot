#pragma once

/** @file pantalla.h
 * @brief Pantalla ST7789 de la estacion terrena V1.
 * @version 1.0.2
 */
typedef enum { AVISO_NORMAL, AVISO_LIMITE, AVISO_ALERTA } aviso_t;

#define BASE_VERSION "1.0.7"
void pantalla_iniciar(void);
void pantalla_actualizar(const char *linea, aviso_t aviso, const char *version);
