// Prueba de position_laws.h contra los valores de las simulaciones de MATLAB
// (04_lqr/resultados/diseno_lqr.txt y ejemplos B3). Compilar con:
//   cmake --build <carpeta> --target PositionLawsTests
#include "position_laws.h"
#include <cmath>
#include <cstdio>

using namespace position_laws;

static int failures = 0;
static void check(const char* what, double got, double expected, double tol) {
    const bool ok = std::fabs(got - expected) <= tol;
    std::printf("%-34s %12.5f  esperado %12.5f  %s\n", what, got, expected, ok ? "OK" : "FALLA");
    if (!ok) ++failures;
}

int main() {
    // K del LQR para las velocidades de diseno_lqr.txt
    auto K = lqr::design_gain(0.20);
    check("LQR v=0.20 k_p", K[0], -145.5406, 1e-3);
    check("LQR v=0.20 k_phi", K[1], -13.5077, 1e-3);
    check("LQR v=0.20 k_u", K[2], 0.5170, 1e-3);
    K = lqr::design_gain(0.30);
    check("LQR v=0.30 k_p", K[0], -142.1142, 1e-3);
    // Ejemplos B3 con v = 0.30
    auto u = [&](double p, double phi, double up) { return -(K[0] * p + K[1] * phi + K[2] * up); };
    check("B3 x=[0.01 0 0]", u(0.01, 0, 0), 1.42114, 1e-4);
    check("B3 x=[0 0.1 0]", u(0, 0.1, 0), 1.49353, 1e-4);
    check("B3 x=[0.01 -0.05 1]", u(0.01, -0.05, 1), 0.11107, 1e-4);
    // K usada en la media pista real: 80 RPM -> 0.1005 m/s
    K = lqr::design_gain(rpm_to_mps(80.0f));
    check("LQR 80 RPM k_p", K[0], -149.3277, 2e-3);
    check("RPM por rad/s", lqr::rpm_per_rad_s(), 47.746, 1e-3);
    // Difusos: puntos de control evaluados con mamdani_v4.m y ts0_evaluar.m
    // espcar_mamdani.fis con 'lom' (valores del modelo de Octave mamdani_fis.m)
    check("Mamdani lom (0,0)", mamdani::evaluate(0.0f, 0.0f), 0.0, 1e-6);
    check("Mamdani lom (1,1)", mamdani::evaluate(1.0f, 1.0f), 0.94, 1e-6);
    check("Mamdani lom (-1,-1)", mamdani::evaluate(-1.0f, -1.0f), -0.88, 1e-6);
    check("Mamdani centroid (0,0)", mamdani::evaluate(0.0f, 0.0f, 1), -0.09513, 1e-4);
    check("TS (1,1)", ts::evaluate(1.0f, 1.0f), 1.0, 1e-6);
    check("TS (0,0)", ts::evaluate(0.0f, 0.0f), 0.0, 1e-6);
    check("TS (0.25,0)", ts::evaluate(0.25f, 0.0f), 0.125, 1e-6);
    std::printf(failures ? "\n%d FALLAS\n" : "\nTODO OK\n", failures);
    return failures ? 1 : 0;
}
