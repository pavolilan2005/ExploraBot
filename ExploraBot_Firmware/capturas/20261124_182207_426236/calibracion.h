/**
 * @file calibracion.h
 * @version 1.0.2
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-24 18:22
// 4691 puntos · radio de la esfera R = 9.61 µT
#pragma once

#define CAL_METODO  "elipsoide"

#define CAL_RADIO_UT 9.6101f
#define CAL_CAMPO_MIN_UT 8.5f
#define CAL_CAMPO_MAX_UT 11.1f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 18.673f, 7.864f, 18.120f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 0.98309f, -0.00116f, -0.02273f },
    { -0.00116f, 1.02818f, 0.06358f },
    { -0.02273f, 0.06358f, 0.99867f },
};
