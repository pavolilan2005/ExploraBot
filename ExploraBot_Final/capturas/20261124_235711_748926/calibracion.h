/**
 * @file calibracion.h
 * @version 1.0.3
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-24 23:57
// 5429 puntos · radio de la esfera R = 8.95 µT
#pragma once

#define CAL_METODO  "elipsoide"

#define CAL_RADIO_UT 8.9518f
#define CAL_CAMPO_MIN_UT 4.8f
#define CAL_CAMPO_MAX_UT 29.8f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 9.044f, 3.614f, 13.379f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 0.90724f, -0.27913f, 0.31960f },
    { -0.27913f, 0.95401f, -0.22926f },
    { 0.31960f, -0.22926f, 1.88526f },
};
