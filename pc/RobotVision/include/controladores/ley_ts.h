#pragma once
// =============================================================================
// controladores/ley_ts.h  —  LEY 1: difuso TAKAGI-SUGENO de orden 0 (PD difuso)
// =============================================================================
// Traduccion de 02_fuzzy_ts (config_fuzzy_ts.m, ley_fuzzy_ts.m, ts0_evaluar.m)
// con los MISMOS numeros.
//
// Entradas: x1 = sat(e, ±1)            error lateral normalizado (ya con zona muerta)
//           x2 = sat(angulo/theta_max, ±1)  angulo de la linea (ya con zona muerta)
// Pertenencias: triangulos uniformes con hombros (particion de la unidad)
//   x1: picos en -1 -0.5 0 0.5 1  (NB NS ZE PS PB)
//   x2: picos en -1 0 1           (N ZE P)
// Inferencia: w_ij = mu_i(x1)·mu_j(x2)  (norma-t producto)
// Salida TS-0: u = Σ w_ij c_ij / Σ w_ij,  c_ij = singleton de la regla (i, j)
// Giro: delta = u · G_u [RPM].  Sin integral, sin estado: es una funcion pura.
//
// Quien la llama: CoordinadorPosicion (coordinador_posicion.h), que le pasa el
// error y el angulo con la zona muerta del PC, suma el feedforward y aplica el
// tope de giro, el filtro y la rampa comunes a PID y TS.
// =============================================================================

#include "comun.h"
#include <array>
#include <cstddef>

namespace position_laws {
namespace ts {

// Parametros editables desde la pagina (valores por defecto = config_fuzzy_ts.m)
struct Params {
    float g_u_rpm = 30.0f;        // C.G_u: RPM de giro con u = 1
    float theta_max_deg = 30.0f;  // C.th_max: angulo que satura x2
};

// Triangulos con pico en p[i] y base en los picos vecinos; los extremos son
// hombros (mu = 1 mas alla del primer/ultimo pico). Copia de pertenencia() de
// ts0_evaluar.m.
template <std::size_t N>
inline std::array<float, N> membership(float x, const std::array<float, N>& p) {
    std::array<float, N> mu{};
    for (std::size_t i = 0; i < N; ++i) {
        if (i == 0 && x <= p[0]) { mu[i] = 1.0f; continue; }
        if (i == N - 1 && x >= p[N - 1]) { mu[i] = 1.0f; continue; }
        if (i > 0 && x >= p[i - 1] && x <= p[i])
            mu[i] = (x - p[i - 1]) / (p[i] - p[i - 1]);   // flanco de subida
        if (i < N - 1 && x >= p[i] && x <= p[i + 1])
            mu[i] = (p[i + 1] - x) / (p[i + 1] - p[i]);   // flanco de bajada
    }
    return mu;
}

// Devuelve u en [-1, 1] para x1, x2 ya normalizados (se saturan aqui tambien).
inline float evaluate(float x1, float x2) {
    static constexpr std::array<float, 5> peaks1{-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};
    static constexpr std::array<float, 3> peaks2{-1.0f, 0.0f, 1.0f};
    // Singletons de salida NB NM NS ZE PS PM PB (C.sing)
    static constexpr std::array<float, 7> singleton{
        -1.00f, -0.60f, -0.25f, 0.0f, 0.25f, 0.60f, 1.00f};
    // Reglas (C.reglas): filas x1 = NB NS ZE PS PB, columnas x2 = N ZE P.
    // El numero es el indice del singleton, empezando en 0 (en MATLAB, en 1).
    static constexpr int rules[5][3] = {
        {0, 0, 1},   // NB: NB NB NM
        {1, 2, 3},   // NS: NM NS ZE
        {2, 3, 4},   // ZE: NS ZE PS
        {3, 4, 5},   // PS: ZE PS PM
        {5, 6, 6}};  // PB: PM PB PB
    x1 = sat(x1, 1.0f);
    x2 = sat(x2, 1.0f);
    const auto m1 = membership(x1, peaks1);
    const auto m2 = membership(x2, peaks2);
    float sum_w = 0.0f, sum_wc = 0.0f;
    for (int i = 0; i < 5; ++i) {
        if (m1[i] == 0.0f) continue;   // regla apagada: no suma nada (mismo resultado)
        for (int j = 0; j < 3; ++j) {
            const float w = m1[i] * m2[j];          // fuerza de la regla (producto)
            sum_w += w;
            sum_wc += w * singleton[rules[i][j]];   // peso por su singleton
        }
    }
    return sum_w > 1e-9f ? sum_wc / sum_w : 0.0f;   // promedio ponderado
}

// >>> SALIDA DEL TS: giro en RPM. error_norm y angle_deg ya traen la zona muerta
// del PC (0.04 y 2 grados, las mismas de las simulaciones: C.zm_e, C.zm_ang).
inline float delta_rpm(float error_norm, float angle_deg, const Params& prm = Params{}) {
    const float x1 = sat(error_norm, 1.0f);
    const float x2 = sat(angle_deg / std::max(prm.theta_max_deg, 1.0f), 1.0f);
    return evaluate(x1, x2) * prm.g_u_rpm;
}

} // namespace ts
} // namespace position_laws
