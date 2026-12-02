#pragma once
// =============================================================================
// position_laws.h  —  Indice de las leyes de POSICION (un archivo por ley)
// =============================================================================
// Cada ley vive ahora en su propio archivo dentro de include/controladores/:
//
//   comun.h            numero de ley, saturacion, geometria nominal
//   ley_pid.h          LEY 0  PID clasico (error r - y, retardo, anti-windup)
//   ley_ts.h           LEY 1  Difuso Takagi-Sugeno de orden 0
//   ley_mamdani.h      LEY 2  Difuso Mamdani puro (+ fis_motor.h)
//   ley_lqr.h          LEY 3  LQR por camara (3 estados, phi[k-1])
//   ley_lqr_pose.h     LEY 4  LQR de pose (x, y, theta) con encoders
//   feedforward.h      Feedforward de curvatura comun a todas las leyes
//   coordinador_posicion.h  elige la ley, perdida/busqueda de linea, rampa y
//                           saturacion de ruedas (comun a todas)
//
// Velocidad de las ruedas:
//   pi_velocidad.h     PI de velocidad en el PC
//   rst_hub.h          RST de velocidad del hub (ESP32): formato SPD y ecuaciones
//
// Este archivo solo junta las leyes sin dependencias (TS, Mamdani, LQR) para
// que config.h pueda usar sus Params. Ley_pid.h, feedforward.h y el coordinador
// dependen de config.h y se incluyen aparte.
// =============================================================================

#include "controladores/comun.h"
#include "controladores/ley_ts.h"
#include "controladores/ley_mamdani.h"
#include "controladores/ley_lqr.h"
