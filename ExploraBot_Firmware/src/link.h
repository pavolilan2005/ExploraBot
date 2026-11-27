/**
 * @file link.h
 * @version 1.0.27
 * @brief Órdenes y funciones de comunicación del robot.
 */
#pragma once
#include "robot.h"
#define ROBOT_VERSION "1.0.30"
#include <stdbool.h>
#include <stdint.h>
/** @brief Órdenes que el enlace entrega al bucle de control. */
enum command { NONE, START_USB, START_RADIO, STOP, CAL, SAVE, STATUS,
               FORWARD_USB, REVERSE_USB, LEFT_USB, RIGHT_USB, CAL_MAG_USB, ANGLE_USB, SET_NORTH, SET_ORIGIN, FORWARD_CONT, REVERSE_CONT, WEB_KEEPALIVE, SET_POWER, POINT_CARDINAL, SAVE_MAG };
/** @brief Orden con su ángulo firmado en grados, positivo hacia la izquierda. */
typedef struct { enum command id; int degrees; uint32_t controller; bool radio; mag_cal_t cal; } robot_command_t;
/**
 * @brief Extrae una orden sin bloquear. Un ALTO pendiente vacía la cola.
 * @return Orden prioritaria o siguiente orden en cola, o NONE si no hay órdenes.
 */
robot_command_t next_command(void);
/**
 * @brief Consulta la última señal de la base asociada.
 * @return Milisegundos desde el arranque, o cero antes del primer contacto.
 */
uint32_t last_heartbeat(void);
/**
 * @brief Inicia la consola USB, ESP-NOW y el panel HTTP en la red local del robot.
 */
void link_init(void);
void radio_text(const char *message);
/**
 * @brief Publica la telemetría en el panel local y solicita su difusión por ESP-NOW.
 * @param message Cadena terminada en cero. El terminador se excluye del envío.
 */
void transmit(const char *message,float speed_cms,int power_percent);
