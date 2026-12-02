#pragma once
// =============================================================================
// controladores/rst_hub.h  —  RST de VELOCIDAD de cada rueda (corre en la ESP32)
// =============================================================================
// Opcion "RST en la ESP32" del lazo de velocidad (la otra es el PI en el PC,
// pi_velocidad.h). El RST NO se calcula en el PC: vive en el firmware del hub,
// archivo 3_firmware_hub_ESP32/UDP_LISTENER_ESP32/rst_velocidad.h. Desde el PC
// solo se le manda la referencia de RPM de cada rueda por UDP:
//
//     "SPD:<RPM_M1_IZQUIERDA>:<RPM_M2_DERECHA>"   (puerto 4210, 1 decimal)
//
// y el hub cierra el lazo cada Ts = 20 ms con el encoder de cada rueda.
//
// Ecuaciones que ejecuta el hub (dos bloques de Simulink):
//   prefiltro   Sf(z) rc(z) = T(z) r(z)
//               rc(k) = (t0 r(k) + t1 r(k-1) - s1f rc(k-1)) / s0f
//   controlador (z - 1) u(z) = S(z) e(z),  e(k) = rc(k) - y(k)
//               u(k) = sat(u(k-1) + s0 e(k) + s1 e(k-1), ±255)
//   (y = RPM medida, filtrada con un Kalman escalar por rueda)
//
// Coeficientes (rueda izquierda = RST "M2" del diagrama, derecha = "M1"):
//   M1: t0 = 0.082943517  t1 = 0.066179960  s0f = 0.412665062  s1f = -0.263541586
//       s0 = 0.412665062  s1 = -0.263541586
//   M2: t0 = 0.062402268  t1 = 0.053516541  s0f = 0.426631417  s1f = -0.310712607
//       s0 = 0.412665062  s1 = -0.263541586
// =============================================================================

#include "config.h"
#include "udp_controller.h"

namespace rst_hub {

// >>> SALIDA FISICA (modo RST): manda las referencias al RST del hub.
// La saturacion (±VISION_TEST_MAX_RPM) y el registro en la telemetria los hace
// UdpController::send_speed_references.
inline bool enviar_referencias(UdpController& udp, float left_rpm, float right_rpm,
                               SharedState& state) {
    return udp.send_speed_references(left_rpm, right_rpm, state);
}

} // namespace rst_hub
