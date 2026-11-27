/**
 * @file calibracion.h
 * @version 1.0.2
 * @brief Calibración del QMC5883P en microteslas.
 */
// Coeficientes de calibración del magnetómetro:  m_cal = A · (m_crudo − b)
// Generado por calibrar_magnetometro.py el 2026-11-24 18:28
// 4219 puntos · radio de la esfera R = 9.59 µT
#pragma once

#define CAL_METODO  "elipsoide"

#define CAL_RADIO_UT 9.5947f
#define CAL_CAMPO_MIN_UT 8.1f
#define CAL_CAMPO_MAX_UT 11.0f

// Hierro duro: centro de la nube de puntos, en µT
static const float CAL_B[3] = { 18.855f, 7.867f, 18.118f };

// Hierro blando: matriz que convierte el elipsoide en una esfera
static const float CAL_A[3][3] = {
    { 0.99776f, -0.00379f, -0.03017f },
    { -0.00379f, 0.99909f, 0.06144f },
    { -0.03017f, 0.06144f, 1.01255f },
};
