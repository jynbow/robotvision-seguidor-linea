#pragma once
// ===================================================================
// rst_velocidad.h  —  RST discreto de VELOCIDAD de cada rueda (hub ESP32)
// ===================================================================
// Se ejecuta en la tarea "RST" (nucleo 0) cada Ts = 20 ms, junto con la
// medicion del encoder (filtrada con el Kalman de kalman_velocidad.h).
// La referencia llega del PC por UDP: "SPD:<RPM_M1_IZQ>:<RPM_M2_DER>".
//
// Implementacion directa de los dos bloques de Simulink:
//   prefiltro    Sf(z) rc(z) = T(z) r(z)
//                rc(k) = (t0 r(k) + t1 r(k-1) - s1f rc(k-1)) / s0f
//   controlador  (z - 1) u(z) = S(z) e(z),   e(k) = rc(k) - y(k)
//                u(k) = sat(u(k-1) + s0 e(k) + s1 e(k-1), +-PWM max)
//
// Este archivo usa constantes del .ino (MAX_CLOSED_LOOP_PWM,
// DIRECTION_CHANGE_GRACE_MS) y millis()/constrain() de Arduino: se incluye
// en el .ino DESPUES de esas constantes.
//
// Separado del .ino el 28/11/2026 sin cambiar ni una linea de la logica.
// ===================================================================

struct RSTDesign {
    float t0, t1;                 // Numerador del prefiltro T(z)/Sf(z).
    float prefilter_s0, prefilter_s1;
    float controller_s0, controller_s1; // Numerador de S(z)/R(z).
};

struct PIDController { // Nombre legado; internamente implementa el RST.
    RSTDesign rst;
    float    setpoint;
    float    reference_prev;
    float    conditioned_reference;
    float    conditioned_reference_prev;
    float    error_prev;
    float    output;
    float    delta_output;
    bool     enabled;
    bool     fault;
    uint8_t  direction_fault_count;
    uint32_t direction_grace_until_ms;
    uint32_t last_time;
    float    output_min, output_max;
};

// Coeficientes leidos directamente de los bloques de Simulink.
// En el bloque inferior, el numerador del controlador se deja exactamente
// como aparece en la captura, aunque no coincide con el denominador de su
// prefiltro.
constexpr RSTDesign RST_DIAGRAM_M1 = {
    0.082943517f,  0.066179960f,
    0.412665062f, -0.263541586f,
    0.412665062f, -0.263541586f
};
constexpr RSTDesign RST_DIAGRAM_M2 = {
    0.062402268f,  0.053516541f,
    0.426631417f, -0.310712607f,
    0.412665062f, -0.263541586f
};

// Asignacion solicitada: RST M1 del diagrama = rueda derecha fisica.
// Firmware M1 es izquierda; firmware M2 es derecha.
constexpr bool RST_DIAGRAM_M1_IS_RIGHT = true;

// -------------------------------------------------------------------
// Funciones del RST
// -------------------------------------------------------------------

void initRSTController(PIDController* pid, const RSTDesign& design) {
    pid->rst = design;
    pid->setpoint = 0;
    pid->reference_prev = 0;
    pid->conditioned_reference = 0;
    pid->conditioned_reference_prev = 0;
    pid->error_prev = 0;
    pid->output = 0; pid->delta_output = 0; pid->enabled = false;
    pid->fault = false; pid->direction_fault_count = 0;
    pid->direction_grace_until_ms = 0;
    pid->last_time = millis();
    pid->output_min = -MAX_CLOSED_LOOP_PWM;
    pid->output_max =  MAX_CLOSED_LOOP_PWM;
}

void resetRSTDynamics(PIDController* pid) {
    pid->reference_prev = 0.0f;
    pid->conditioned_reference = 0.0f;
    pid->conditioned_reference_prev = 0.0f;
    pid->error_prev = 0.0f;
    pid->output = 0.0f;
    pid->delta_output = 0.0f;
    pid->direction_fault_count = 0;
    pid->last_time = millis();
    pid->direction_grace_until_ms = pid->last_time + DIRECTION_CHANGE_GRACE_MS;
}

// Implementacion directa de los dos bloques de Simulink:
// Sf(z) rc(z) = T(z) r(z)
// (z - 1) u(z) = S(z) e(z), con e(k) = rc(k) - y(k).
float calculateRSTControl(PIDController* pid, float measured_rpm) {
    if (!pid->enabled) return 0.0f;
    const RSTDesign& c = pid->rst;
    if (fabsf(c.prefilter_s0) < 1e-9f) return 0.0f;

    const float conditioned =
        (c.t0 * pid->setpoint + c.t1 * pid->reference_prev -
         c.prefilter_s1 * pid->conditioned_reference_prev) /
        c.prefilter_s0;
    const float error = conditioned - measured_rpm;
    const float candidate = pid->output +
                            c.controller_s0 * error +
                            c.controller_s1 * pid->error_prev;
    const float new_output = constrain(candidate,
                                       pid->output_min,
                                       pid->output_max);
    pid->delta_output = new_output - pid->output;
    pid->output = new_output;
    pid->reference_prev = pid->setpoint;
    pid->conditioned_reference = conditioned;
    pid->conditioned_reference_prev = conditioned;
    pid->error_prev = error;
    pid->last_time = millis();
    // >>> SALIDA DEL RST: PWM con signo (-255..255) para el TB6612
    return pid->output;
}
