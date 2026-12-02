#pragma once
// =============================================================================
// two_vector.h  —  Error de seguimiento con DOS vectores (cerca y lejos)
// =============================================================================
// Marco del carro: origen en el centro del eje de las ruedas, X a la derecha,
// Y hacia adelante, en cm (el mismo de GroundGeometry / LineResult::ground_path).
//
//   v1 = P_cerca : vector del eje al primer punto visto de la linea (inicio)
//   v2 = P_lejos : vector del eje al ultimo punto visto (final), o al punto que
//                  esta a far_cm sobre el camino si far_cm > 0
//   v3 = v2 - v1 : direccion de la linea entre los dos puntos
//
//   phi   = atan2(v3x, v3y)                  angulo de la linea (+ derecha)
//   e_eje = (x1*v3y - y1*v3x) / |v3|         distancia con signo del eje a la recta
//   x(L)  = x1 + (L - y1) * tan(phi)         donde cruza la recta a L cm delante del eje
//
// x(L) es el equivalente metrico del error lateral de la imagen medido en una
// fila; con L = 0 es el cruce en el eje. Solo es una recta: en una curva cerrada
// v3 es la cuerda entre los dos puntos.
// =============================================================================

#include "config.h"
#include <algorithm>
#include <cmath>
#include <vector>

struct TwoVector {
    bool valid = false;
    double near_x = 0, near_y = 0;   // v1 [cm]
    double far_x = 0, far_y = 0;     // v2 [cm]
    double v3x = 0, v3y = 0;         // v3 = v2 - v1 [cm]
    double phi_deg = 0;              // angulo de v3 respecto al eje del carro (+ derecha)
    double e_axle_cm = 0;            // distancia perpendicular eje -> recta (+ linea a la derecha)
    size_t near_index = 0, far_index = 0;   // indices en ground_path
};

// path: puntos de la linea en el suelo, ordenados desde el carro hacia adelante.
// far_cm: distancia sobre el camino desde P_cerca hasta P_lejos (0 = ultimo punto).
// min_len_cm: largo minimo de v3 para considerarlo valido.
inline TwoVector compute_two_vector(const std::vector<GroundPoint>& path,
                                    double far_cm = 0.0, double min_len_cm = 1.5) {
    TwoVector r;
    if (path.size() < 2) return r;
    r.near_index = 0;
    r.far_index = path.size() - 1;
    if (far_cm > 0.0) {
        double acc = 0.0;
        for (size_t i = 1; i < path.size(); ++i) {
            acc += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
            if (acc >= far_cm) { r.far_index = i; break; }
        }
    }
    const GroundPoint& a = path[r.near_index];
    const GroundPoint& b = path[r.far_index];
    r.near_x = a.x; r.near_y = a.y;
    r.far_x = b.x;  r.far_y = b.y;
    r.v3x = b.x - a.x; r.v3y = b.y - a.y;
    const double len = std::hypot(r.v3x, r.v3y);
    if (len < min_len_cm || r.v3y <= 0.0) return r;   // muy corto o apuntando hacia atras
    r.phi_deg = std::atan2(r.v3x, r.v3y) * 180.0 / 3.14159265358979323846;
    r.e_axle_cm = (a.x * r.v3y - a.y * r.v3x) / len;
    r.valid = std::isfinite(r.phi_deg) && std::isfinite(r.e_axle_cm);
    return r;
}

// Cruce de la recta de v3 a L cm delante del eje (+ linea a la derecha).
// El angulo se limita a +-60 grados para que tan() no explote.
inline double two_vector_lateral_at(const TwoVector& t, double L_cm) {
    const double phi = std::clamp(t.phi_deg, -60.0, 60.0) * 3.14159265358979323846 / 180.0;
    return t.near_x + (L_cm - t.near_y) * std::tan(phi);
}
