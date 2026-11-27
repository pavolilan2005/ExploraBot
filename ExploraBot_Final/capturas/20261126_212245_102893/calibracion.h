/**
 * @file calibracion.h
 * @version 1.0.3
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-26 21:22
// 4407 puntos · radio de la esfera R = 9.88 µT
#pragma once

#define CAL_METODO  "elipsoide"

#define CAL_RADIO_UT 9.8793f
#define CAL_CAMPO_MIN_UT 9.0f
#define CAL_CAMPO_MAX_UT 12.4f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 13.649f, 7.588f, 7.493f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 1.01329f, -0.00372f, -0.07465f },
    { -0.00372f, 1.00490f, 0.00807f },
    { -0.07465f, 0.00807f, 0.99330f },
};
