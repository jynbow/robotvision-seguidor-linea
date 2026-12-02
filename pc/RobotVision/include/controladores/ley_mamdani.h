#pragma once
// =============================================================================
// controladores/ley_mamdani.h  —  LEY 2: difuso MAMDANI (puro)
// =============================================================================
// FIS: el archivo espcar_mamdani.fis exportado de MATLAB (fis_motor.h), evaluado
// como evalfis. Escalado de 03_fuzzy_mamdani.
//
// Entradas: e_n  = sat(k_e e, ±1)
//           de_n = sat((e_n(k) - e_n(k-1))(T_nom/dt)/de_max, ±1),  T_nom = 0.040 s
//           de_n = 0 en la primera foto valida (al arrancar o al volver de la busqueda)
// Salida:   u = FIS(e_n, de_n) en [-1, 1]
// Giro:     delta = u · G   con G CONSTANTE en RPM ("G salida" en la pagina).
//
// MAMDANI PURO (pedido del ingeniero): ya no hay ganancia programada por
// velocidad (antes G_u = g_u·v) ni reduccion de la base segun |u| (antes
// base_ef = base (1 - kv_vel |u|)). Solo realimentacion: es un PD difuso.
// Sin tope de giro, filtro ni rampa (seccion A4 del diseno).
//
// Quien la llama: CoordinadorPosicion (coordinador_posicion.h).
// =============================================================================

#include "comun.h"
#include "fis_motor.h"

namespace position_laws {
namespace mamdani {

// Parametros editables desde la pagina
struct Params {
    float k_e = 1.0f;                 // ganancia de entrada del error
    float de_max = 0.20f;             // cambio de error que satura de_n (v4: 0.10)
    float t_nom_s = 0.040f;           // periodo nominal para escalar de_n
    float g_u_rpm_per_mps = 200.0f;   // (YA NO SE USA: era G_u = g_u * v)
    float kv_vel = 0.20f;             // (YA NO SE USA: Mamdani puro, base fija)
    float g_fija_rpm = 33.0f;         // Mamdani puro: delta_rpm = u * G (RPM fijas)
    float defuzz = 0.0f;              // 0 = el del .fis; 1 centroid, 2 lom, 3 mom, 4 som, 5 bisector
};

// Nombre del metodo de desdifusion para la pagina ("" = el del archivo).
inline const char* defuzz_name(int code) {
    switch (code) {
        case 1: return "centroid";
        case 2: return "lom";
        case 3: return "mom";
        case 4: return "som";
        case 5: return "bisector";
        default: return "";
    }
}

// Salida del FIS activo para e_n, de_n en [-1, 1].
// defuzz_code: 0 = el del archivo, 1 centroid, 2 lom, 3 mom, 4 som, 5 bisector.
inline float evaluate(float e, float de, int defuzz_code = 0) {
    const fis::Defuzz method = (defuzz_code >= 1 && defuzz_code <= 5)
        ? static_cast<fis::Defuzz>(defuzz_code) : fis::Defuzz::File;
    return fis::evaluate(fis::active(), e, de, method);
}

class Controller {
public:
    void reset() { previous_error_ = 0.0f; restart_ = true; }

    // Llamar cuando no hay linea: la proxima foto valida arranca con de_n = 0.
    void mark_line_lost() { restart_ = true; }

    struct Output { float delta_rpm = 0.0f; float u = 0.0f; float base_factor = 1.0f; };

    // error_norm: error lateral normalizado SIN zona muerta (la ley no la usa)
    // dt_s: tiempo desde la foto anterior.
    // base_rpm: se conserva en la firma por compatibilidad; el Mamdani puro no la usa.
    Output step(float error_norm, float dt_s, float base_rpm,
                const Params& prm = Params{}) {
        (void)base_rpm;
        const float e_n = sat(prm.k_e * error_norm, 1.0f);
        float de_n = 0.0f;
        if (restart_) {
            restart_ = false;                          // primera foto valida
        } else {
            const float dt = std::clamp(dt_s, 0.020f, 0.120f);
            de_n = sat((e_n - previous_error_) * (prm.t_nom_s / dt) /
                       std::max(prm.de_max, 1e-4f), 1.0f);
        }
        previous_error_ = e_n;
        Output out;
        out.u = evaluate(e_n, de_n, static_cast<int>(prm.defuzz));
        // >>> SALIDA DEL MAMDANI: u en [-1, 1] -> delta_rpm = u * G [RPM]
        out.delta_rpm = out.u * prm.g_fija_rpm;
        out.base_factor = 1.0f;
        return out;
    }

private:
    float previous_error_ = 0.0f;
    bool restart_ = true;
};

} // namespace mamdani
} // namespace position_laws
