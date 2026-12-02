// Prueba de las formulas de dos vectores (two_vector.h). No usa camara ni red.
// Compilar: g++ -std=c++17 -Iinclude tests/two_vector_regression.cpp
#include "two_vector.h"
#include <cassert>
#include <cstdio>

static bool close(double a, double b, double tol = 1e-6) { return std::fabs(a - b) < tol; }

// Recta que pasa por (x0, 0) en el eje con angulo phi (+ derecha), vista de 18.5 a 23.5 cm
static std::vector<GroundPoint> line(double x0, double phi_deg) {
    std::vector<GroundPoint> p;
    const double t = std::tan(phi_deg * 3.14159265358979323846 / 180.0);
    for (double y = 18.5; y <= 23.5001; y += 0.25) p.push_back({x0 + y * t, y});
    return p;
}

int main() {
    // Recta centrada y recta: phi = 0, e = 0
    auto a = compute_two_vector(line(0.0, 0.0));
    assert(a.valid && close(a.phi_deg, 0.0) && close(a.e_axle_cm, 0.0));
    // Desplazada 2 cm a la derecha, paralela: e = +2, cruce a 20 cm = +2
    auto b = compute_two_vector(line(2.0, 0.0));
    assert(close(b.phi_deg, 0.0) && close(b.e_axle_cm, 2.0) && close(two_vector_lateral_at(b, 20.0), 2.0));
    // Girada 10 grados a la derecha y cruzando el eje en 0: phi = +10, e = 0, cruce a 20 cm = 20 tan10
    auto c = compute_two_vector(line(0.0, 10.0));
    assert(close(c.phi_deg, 10.0, 1e-9) && close(c.e_axle_cm, 0.0, 1e-9));
    assert(close(two_vector_lateral_at(c, 20.0), 20.0 * std::tan(10.0 * 3.14159265358979323846 / 180.0), 1e-9));
    // Simetria izquierda / derecha
    auto d = compute_two_vector(line(-1.5, -12.0)), e = compute_two_vector(line(1.5, 12.0));
    assert(close(d.phi_deg, -e.phi_deg) && close(d.e_axle_cm, -e.e_axle_cm));
    // Desplazada 2 cm y girada 10 grados: distancia perpendicular = 2 cos10
    auto f = compute_two_vector(line(2.0, 10.0));
    assert(close(f.e_axle_cm, 2.0 * std::cos(10.0 * 3.14159265358979323846 / 180.0), 1e-9));
    // Camino demasiado corto o hacia atras: no valido
    assert(!compute_two_vector({{0, 18.5}, {0, 19.0}}).valid);
    assert(!compute_two_vector({{0, 20.0}, {0, 18.0}}).valid);
    // P_lejos a una distancia fija sobre el camino
    auto g = compute_two_vector(line(0.0, 0.0), 2.0);
    assert(g.valid && close(g.far_y - g.near_y, 2.0, 0.26));
    std::printf("two_vector: TODO OK\n");
    return 0;
}
