/**
 * @file calibracion.h
 * @version 1.0.3
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-27 00:50
// 4357 puntos · radio de la esfera R = 9.31 µT
#pragma once

#define CAL_METODO  "elipsoide"

#define CAL_RADIO_UT 9.3065f
#define CAL_CAMPO_MIN_UT 8.1f
#define CAL_CAMPO_MAX_UT 13.0f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 13.243f, 8.636f, 8.553f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 0.99472f, 0.04986f, 0.02860f },
    { 0.04986f, 0.97513f, 0.07042f },
    { 0.02860f, 0.07042f, 1.04897f },
};
