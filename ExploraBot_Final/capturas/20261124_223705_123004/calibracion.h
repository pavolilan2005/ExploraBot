/**
 * @file calibracion.h
 * @version 1.0.3
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-24 22:37
// 6000 puntos · radio de la esfera R = 9.71 µT
#pragma once

#define CAL_METODO  "extremos"

#define CAL_RADIO_UT 9.7112f
#define CAL_CAMPO_MIN_UT 7.7f
#define CAL_CAMPO_MAX_UT 12.4f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 18.706f, 7.506f, 17.986f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 0.97762f, 0.00000f, 0.00000f },
    { 0.00000f, 1.03020f, 0.00000f },
    { 0.00000f, 0.00000f, 0.99362f },
};
