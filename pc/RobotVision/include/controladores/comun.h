#pragma once
// =============================================================================
// controladores/comun.h  —  Piezas compartidas por todas las leyes de POSICION
// =============================================================================
//
// Aqui solo va lo que usan varias leyes a la vez:
//   - el numero de cada ley (el que viaja por el WebSocket y se guarda en el JSON),
//   - la saturacion simetrica,
//   - la geometria NOMINAL de las simulaciones (radio y distancia entre ruedas).
//
// Convencion de signos (la misma del PC y de las simulaciones de MATLAB):
//   e > 0      la linea esta a la DERECHA del carro
//   delta > 0  girar a la DERECHA  ->  izquierda = base + delta, derecha = base - delta
//
// Sin OpenCV ni dependencias del resto del programa: se compila y prueba solo.
// =============================================================================

#include <algorithm>

namespace position_laws {

// Identificador de la ley. El numero es el que viaja por el WebSocket.
enum class Law : int {
    Pid = 0,      // PID clasico                          -> ley_pid.h
    FuzzyTS = 1,  // Difuso Takagi-Sugeno de orden 0       -> ley_ts.h
    Mamdani = 2,  // Difuso Mamdani (FIS del .fis)         -> ley_mamdani.h
    Lqr = 3,      // LQR por camara                        -> ley_lqr.h
    LqrPose = 4   // LQR de pose (x, y, theta) con encoders -> ley_lqr_pose.h
};

inline const char* law_name(Law law) {
    switch (law) {
        case Law::FuzzyTS: return "Difuso TS";
        case Law::Mamdani: return "Difuso Mamdani";
        case Law::Lqr:     return "LQR";
        case Law::LqrPose: return "LQR de pose";
        default:           return "PID clasico";
    }
}

inline const char* law_key(Law law) {
    switch (law) {
        case Law::FuzzyTS: return "ts";
        case Law::Mamdani: return "mamdani";
        case Law::Lqr:     return "lqr";
        case Law::LqrPose: return "lqr_pose";
        default:           return "pid";
    }
}

// pi en float, una sola definicion para todas las leyes
inline constexpr float PI_F = 3.14159265358979323846f;

// Saturacion simetrica: lleva x al intervalo [-limit, limit].
inline float sat(float x, float limit) { return std::clamp(x, -limit, limit); }

// Geometria NOMINAL de las simulaciones (parametros_posicion.m): r = 0.012 m,
// D = 0.120 m. El Mamdani y el LQR se calcularon y probaron con estos valores,
// por eso NO se toman de la geometria medida del carro.
inline constexpr float SIM_WHEEL_RADIUS_M = 0.012f;
inline constexpr float SIM_TRACK_M = 0.120f;

// Velocidad lineal [m/s] de una consigna de rueda en RPM (80 RPM -> 0.1005 m/s).
inline float rpm_to_mps(float rpm) {
    return rpm * SIM_WHEEL_RADIUS_M * 2.0f * PI_F / 60.0f;
}

} // namespace position_laws
