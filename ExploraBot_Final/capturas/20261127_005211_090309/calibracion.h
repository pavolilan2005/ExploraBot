/**
 * @file calibracion.h
 * @version 1.0.3
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-27 00:52
// 2530 puntos · radio de la esfera R = 9.92 µT
#pragma once

#define CAL_METODO  "elipsoide"

#define CAL_RADIO_UT 9.9158f
#define CAL_CAMPO_MIN_UT 8.3f
#define CAL_CAMPO_MAX_UT 12.2f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 12.369f, 8.970f, 8.416f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 0.91913f, 0.07143f, 0.01269f },
    { 0.07143f, 1.02738f, 0.08777f },
    { 0.01269f, 0.08777f, 1.09358f },
};
