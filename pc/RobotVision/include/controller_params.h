#pragma once
// =============================================================================
// controller_params.h  —  Constantes editables en vivo y guardado automático
// =============================================================================
//
// Una sola tabla describe TODAS las constantes que se pueden cambiar desde la
// página (nombre, grupo, límites, paso). Con esa tabla:
//   - la página arma el formulario de cada controlador (mensaje "param_schema"),
//   - el servidor valida y aplica lo que llega por el WebSocket,
//   - y se guarda/lee el archivo robotvision_controladores.json.
//
// El archivo se escribe cada vez que se aplica un cambio (PID, TS, Mamdani,
// LQR, PI de velocidad, Vmax, selección de controladores) y se lee al abrir
// el programa, así que siempre arranca con los últimos valores usados.
// Se guarda en la carpeta desde donde se ejecuta RobotVision.exe (1_ejecutar,
// porque INICIAR_ROBOTVISION.cmd hace "cd" a esa carpeta).
// =============================================================================

#include "config.h"
#include <string>
#include <vector>

inline constexpr const char* CONTROLLER_SETTINGS_FILE = "robotvision_controladores.json";
// FIS del Mamdani exportado de MATLAB (Export > To File), en la misma carpeta.
inline constexpr const char* MAMDANI_FIS_FILE = "espcar_mamdani.fis";

struct TunableParam {
    const char* key;      // nombre en el JSON y en el WebSocket
    const char* group;    // pid, ts, mamdani, lqr, pi
    const char* label;    // texto en la página
    const char* unit;     // unidad mostrada
    float min, max, step;
    bool in_form;         // false: ya tiene su propio control en la página
    float& (*ref)(SharedState&);   // dónde vive el valor
};

// Tabla completa (orden = orden en la página)
const std::vector<TunableParam>& tunable_params();

// Nombre legible de un grupo
const char* tunable_group_name(const std::string& group);

// JSON {"type":"param_schema",...} con grupos, límites y valores actuales.
// Llamar con state.mtx tomado.
std::string params_schema_json(SharedState& state);

// JSON con los valores actuales de un grupo (para confirmar un cambio).
// Llamar con state.mtx tomado.
std::string group_values_json(SharedState& state, const std::string& group);

// Ganancia K del LQR a la Vmax actual, como texto "[a, b, c]".
// Llamar con state.mtx tomado.
std::string lqr_gain_text(SharedState& state);

// Ganancia del LQR de pose a la Vmax actual (recta), como texto. Con state.mtx tomado.
std::string lqr_pose_gain_text(SharedState& state);

// Copia el estado a texto JSON (llamar con state.mtx tomado) y lo escribe en
// disco SIN el bloqueo (escritura atómica: archivo temporal + renombrar).
std::string serialize_controller_settings(SharedState& state);
bool write_controller_settings(const std::string& json, std::string* error = nullptr);

// Lee el archivo y aplica los valores válidos. Devuelve cuántos aplicó
// (0 si no existe). Llamar SIN el bloqueo: toma state.mtx internamente.
int load_controller_settings(SharedState& state, std::string* report = nullptr);

// Busca "clave": número en un texto JSON plano. NaN si no está.
float json_number(const std::string& text, const std::string& key);

// Lee MAMDANI_FIS_FILE y lo deja activo para el Mamdani. Si no está o tiene
// errores, sigue el FIS embebido. Llamar al arrancar, antes de los hilos.
bool load_mamdani_fis(std::string* report = nullptr);
