#pragma once
// =============================================================================
// controladores/lqr_pose_params.h  —  Constantes del LQR de POSE (ley 4) (x, y, theta) editables en vivo
// =============================================================================
// Solo los parametros (sin dependencias) para poder incluirlo desde config.h.
// El controlador esta en ley_lqr_pose.h. Diseno: claude/DISENO_LQR_POSE_ODOMETRIA.md
// (lqr_odo_diseno.m / lqr_odo_simular.m).

namespace pose_lqr {

struct Params {
    // Pesos de Bryson: Q = diag(1/ex^2, 1/ey^2, 1/eth^2, 0, 0), R = diag(1/dv^2, 1/dw^2)
    float ex_max_m      = 0.05f;   // error longitudinal aceptable
    float ey_max_m      = 0.008f;  // error lateral aceptable
    float eth_max_rad   = 0.15f;   // error de rumbo aceptable (8.6 grados)
    float dv_max_mps    = 0.10f;   // correccion de velocidad aceptable
    float dw_max_rad_s  = 2.0f;    // correccion de giro aceptable
    // Lazo de velocidad de las ruedas (RST del hub) como 1er orden. 0 = LQR de 3 estados.
    float tau_act_s     = 0.10f;
    // Tiempo entre la captura de la foto y su llegada al PC (se ubica la foto con la
    // pose odometrica de ese instante).
    float cam_latency_ms = 60.0f;
    // Peso de la foto nueva al promediarla con la linea guardada.
    float fusion_alpha  = 0.25f;
    // Cuanto puede adelantarse el punto de referencia al carro (m).
    float lead_max_m    = 0.05f;
    // Geometria para la odometria (medida en el carro).
    float wheel_radius_m = 0.012f;
    float track_m        = 0.120f;
    // Pulsos por vuelta de rueda para la odometria. 0 = usar el que reporta el hub.
    float cpr_override   = 0.0f;
    // Sin linea a la vista: distancia maxima siguiendo la prolongacion antes de buscar (m).
    float blind_max_m    = 0.90f;
    // Factor de velocidad mientras se sigue la prolongacion (sin linea a la vista).
    float v_blind_ratio  = 0.80f;
    // Curvatura de la referencia: filtro pasa-bajos (s) y peso de la prealimentacion w_r = v kappa
    float kappa_tau_s    = 0.10f;
    float kappa_ff       = 1.0f;
    // Anti-volantazo: saturacion de los errores que ve el LQR y limite de la
    // aceleracion angular de la orden (0 = sin limite)
    float ey_sat_m       = 0.02f;
    float eth_sat_rad    = 0.35f;
    float w_slew_rad_s2  = 10.0f;
    // Velocidad de giro en el sitio al buscar la linea (RPM de cada rueda).
    float search_rpm     = 70.0f;
};

} // namespace pose_lqr
