/**
 * @file config.h
 * @version 1.0.20
 * @brief Geometría del robot, polaridad de motores y umbrales de navegación.
 */
#pragma once
/** @brief Diámetro de rueda en milímetros. */
#define WHEEL_MM 65.0f
/** @brief Separación entre centros de rueda en milímetros. */
#define TRACK_MM 197.0f
/** @brief Distancia del centro del eje al sonar frontal en milímetros. */
#define SONAR_OFFSET_MM 81
/** @brief Distancia frontal de parada en milímetros. */
#define STOP_MM 200
/** @brief PWM nominal de avance en la escala de 8 bits. */
#define DRIVE_PWM 94
/** @brief PWM base máximo para avance con espacio confirmado delante y a los lados. */
#define CRUISE_PWM 145
/** @brief PWM nominal de giro en la escala de 8 bits. */
#define TURN_PWM 92
/** @brief Canal Wi-Fi de ESP-NOW. */
#define RADIO_CHANNEL 1
/** @brief Plazo del latido de la base en milisegundos. */
#define LINK_TIMEOUT_MS 1000
/** @brief Polaridad del motor izquierdo. */
#define SIGNO_IZQ 1
/** @brief Polaridad del motor derecho. */
#define SIGNO_DER (-1)
