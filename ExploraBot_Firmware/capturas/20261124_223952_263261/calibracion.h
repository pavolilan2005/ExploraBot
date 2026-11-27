/**
 * @file calibracion.h
 * @version 1.0.3
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-24 22:39
// 6000 puntos · radio de la esfera R = 9.50 µT
#pragma once

#define CAL_METODO  "elipsoide"

#define CAL_RADIO_UT 9.5046f
#define CAL_CAMPO_MIN_UT 7.5f
#define CAL_CAMPO_MAX_UT 11.0f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 18.727f, 7.742f, 17.759f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 1.02506f, 0.02148f, -0.08293f },
    { 0.02148f, 0.99383f, 0.00007f },
    { -0.08293f, 0.00007f, 0.99611f },
};
