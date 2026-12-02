// ===================================================================
// ESP32 DUAL MOTOR CONTROL + RST + UDP LISTENER
// Doc 2 original con UDP integrado para recibir comandos del PC
// ===================================================================

#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_wifi_ap_get_sta_list.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>
#include <driver/ledc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <esp_random.h>
#include <WiFiUdp.h>           // ← NUEVO: para listener UDP

// ===================================================================
// CONFIGURACIÓN
// ===================================================================

const char* DEFAULT_SSID     = "ESP32_Control";
const char* DEFAULT_PASSWORD = "12345678";

// Pines Motor 1
const int enA = 13;
const int in1 = 32;
const int in2 = 33;

// Pines Motor 2
const int enB = 14;
const int in3 = 27;
const int in4 = 26;

// Sentido electrico respecto al avance real del carro.
// Con el cableado actual se invierten ambos motores para que un PWM positivo
// mueva ambas ruedas hacia delante. M2 se invierte porque sus cables quedaron
// intercambiados despues de volver a soldarlo.
const bool MOTOR1_INVERTED = false;
const bool MOTOR2_INVERTED = true;

// Pin standby / enable del driver
const int DRIVER_ENABLE_PIN = 25;

// Confirmacion visual de comandos recibidos. En la ESP32 clasica el
// LED integrado normalmente esta en GPIO2; se usa la definicion de la
// placa cuando esta disponible.
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif
const int      COMMAND_LED_PIN         = LED_BUILTIN;
const bool     COMMAND_LED_ACTIVE_HIGH = true;
const uint32_t COMMAND_LED_PULSE_MS    = 120;

// Pines Encoders segun la PCB Carro_Control
// J9 (izquierdo): pin 4 = SCZ1/GPIO23, pin 3 = SCZ2/GPIO22
// J10 (derecho):  pin 4 = SCD1/GPIO5,  pin 3 = SCD2/GPIO18
#define ENCODER_C1 23
#define ENCODER_C2 22
#define ENCODER_D1 5
#define ENCODER_D2 18

// Convencion de odometria: ambas ruedas deben contar positivo al avanzar.
// Con el cableado actual, los dos encoders usan el mismo signo logico.
constexpr int8_t ENCODER1_SIGN =  1;
constexpr int8_t ENCODER2_SIGN = -1;

// PWM
const int PWM_FREQUENCY  = 5000;
const int PWM_RESOLUTION = 8;
const int PWM_MAX_DUTY = (1 << PWM_RESOLUTION) - 1;

// Control RST discreto de velocidad. Los coeficientes entregados en Simulink
// se ejecutan a 50 Hz, junto con la medicion de encoder (Ts = 20 ms).
const float MAX_USER_RPM          = 3000.0f;
const float MIN_CONTROL_RPM       = 40.0f;
const float MAX_SAFE_TEST_RPM     = 3300.0f;
const int   MAX_CLOSED_LOOP_PWM   = PWM_MAX_DUTY;
// La medicion de velocidad y el RST trabajan juntos a 50 Hz. Con 140 CPR,
// una cuenta en 20 ms equivale a 21.43 RPM. El Kalman reduce esa cuantizacion
// sin cambiar el periodo Ts=20 ms usado al disenar los RST.
const int   PID_CONTROL_FREQUENCY = 50;
const int   PID_INTERVAL_MS   = 1000 / PID_CONTROL_FREQUENCY;
// Estas ganancias antiguas se conservan solo para poder leer configuraciones
// guardadas previamente; el control activo ya no es PID.
const float DEFAULT_KP        = 0.10f;
const float DEFAULT_KI        = 0.15f;
const float DEFAULT_KD        = 0.002f;
const uint32_t SPEED_COMMAND_TIMEOUT_MS = 500;
const uint8_t DIRECTION_FAULT_SAMPLES   = 3;
const uint32_t DIRECTION_CHANGE_GRACE_MS = 300;

// Encoder / RPM

const int   DEFAULT_PPR          = 140;
const int   DEFAULT_RPM_INTERVAL = PID_INTERVAL_MS;
const int   WATCHDOG_TIMEOUT     = 3;

// Arranque seguro: el TB6612 queda en STANDBY. Habilítelo conscientemente
// desde la página de la ESP32 después de levantar las ruedas.
const bool START_DRIVER_DISABLED = true;

// ── NUEVO: Puerto UDP ──────────────────────────────────────────────
#define UDP_LISTEN_PORT 4210
#define UDP_BUFFER_SIZE 64
#define UDP_TELEMETRY_PORT 4211
const uint32_t UDP_TELEMETRY_MAGIC = 0x33544D52UL;

// Conversión
const float SECONDS_TO_MINUTES = 60.0f;
float inv_pulsos_por_rev = 1.0f / DEFAULT_PPR;

// ===================================================================
// ESTRUCTURAS
// ===================================================================

struct SystemConfig {
    int   pulsosPorRevolucion;
    int   intervaloRPM;
    float factorCorreccionRPM;
    char  ssidAP[32];
    char  passwordAP[32];
    bool  debugMode;
    float kp1, ki1, kd1;
    float kp2, ki2, kd2;
};

// RST discreto de velocidad (coeficientes, estructura y funciones):
#include "rst_velocidad.h"

// Kalman de velocidad de cada rueda (estructura, Q, R y funciones):
#include "kalman_velocidad.h"

struct MotorCommand {
    uint8_t  motor;
    int16_t  pwm;
    uint32_t timestamp;
};

struct SensorData {
    float raw_rpm1, raw_rpm2;
    int actual_pwm1, actual_pwm2;
    uint32_t interval_ms;
    long  encoder1, encoder2;
    float rpm1, rpm2;
    float rev1, rev2;
    char  direction1[12];
    char  direction2[12];
    char  robotDir[20];
    float setpoint_rpm1, setpoint_rpm2;
    bool  pid_enabled1, pid_enabled2;
    float pid_output1, pid_output2;
    float pid_delta1, pid_delta2;
    bool  pid_fault1, pid_fault2;
    uint32_t timestamp;
    uint32_t encoder_epoch;
};

// Muestra binaria coherente: todos estos campos se capturan en el mismo ciclo
// de 20 ms en que se leen los encoders. El PC no vuelve a consultar por HTTP.
struct __attribute__((packed)) MotorTelemetryPacketV3 {
    uint32_t magic;
    uint16_t version;
    uint16_t packet_size;
    uint32_t sequence;
    uint32_t sample_ms;
    uint32_t uptime_ms;
    uint32_t boot_id;
    uint32_t reset_epoch;
    int32_t  encoder1;
    int32_t  encoder2;
    int32_t  cpr;
    uint8_t  flags;
    uint8_t  reserved[3];
    float setpoint1;
    float setpoint2;
    float rpm1;
    float rpm2;
    float pwm1;
    float pwm2;
};

struct MotorConfig {
    ledc_channel_t pwmChannel;
    uint8_t        pinEnable;
    uint8_t        pin1, pin2;
    ledc_timer_t   timer;
};

// ===================================================================
// VARIABLES GLOBALES
// ===================================================================

SystemConfig config;
Preferences  preferences;

PIDController pidController1, pidController2;

const MotorConfig motorConfigs[2] = {
    {LEDC_CHANNEL_0, enA, in1, in2, LEDC_TIMER_0},
    {LEDC_CHANNEL_1, enB, in3, in4, LEDC_TIMER_1}
};

// Encoders
volatile uint32_t encoderResetEpoch = 0;
uint32_t telemetryBootId = 0;
volatile long     encoderCount1 = 0, encoderCount2 = 0;
volatile uint32_t encoder1_state = 0, encoder2_state = 0;
volatile uint32_t encoder1EdgesA = 0, encoder1EdgesB = 0;
volatile uint32_t encoder2EdgesA = 0, encoder2EdgesB = 0;
uint32_t lastEncoded1 = 0, lastEncoded2 = 0;
portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

long  encoderCount1_prev = 0, encoderCount2_prev = 0;
float rpm1 = 0.0f, rpm2 = 0.0f;
float revolutions1 = 0.0f, revolutions2 = 0.0f;
float filtered_rpm1 = 0.0f, filtered_rpm2 = 0.0f;
SpeedKalman speedKalman1 = {0.0f, 0.0f, false};
SpeedKalman speedKalman2 = {0.0f, 0.0f, false};
// SPEED_KALMAN_Q y SPEED_KALMAN_R -> kalman_velocidad.h

char    motor1_direction[12] = "Detenido";
char    motor2_direction[12] = "Detenido";
char    robot_direction[20]  = "Detenido";
int16_t current_pwm1 = 0, current_pwm2 = 0;

WebServer server(80);
DNSServer dnsServer;

TaskHandle_t encoderTaskHandle = NULL;
TaskHandle_t webTaskHandle     = NULL;
TaskHandle_t motorTaskHandle   = NULL;
TaskHandle_t pidTaskHandle     = NULL;
TaskHandle_t udpTaskHandle     = NULL;   // ← NUEVO

QueueHandle_t motorCommandQueue;
QueueHandle_t sensorDataQueue;
QueueHandle_t telemetryDataQueue;

// ── NUEVO: objetos UDP ─────────────────────────────────────────────
WiFiUDP udp;
char    udp_buf[UDP_BUFFER_SIZE];
IPAddress telemetryTargetIp;
bool telemetryTargetKnown = false;
uint32_t telemetrySequence = 0;
uint32_t telemetryDroppedSamples = 0;

SensorData currentSensorData;
char       jsonBuffer[768];

volatile bool     commandLedOn    = false;
volatile uint32_t commandLedOffAt = 0;

// Estado compartido entre la tarea UDP (Core 1) y el RST (Core 0).
portMUX_TYPE controlMux = portMUX_INITIALIZER_UNLOCKED;
bool     speedCommandActive = false;
uint32_t lastSpeedCommandMs = 0;
bool     webManualActive = false;
bool identificationMode = false;
bool identificationRunning = false;
uint32_t identificationHeartbeatMs = 0;
const uint32_t IDENTIFICATION_TIMEOUT_MS = 1000;
uint32_t webManualUntilMs = 0;
// Solo es un failsafe por pérdida de red. Mientras se mantiene pulsado, la
// pagina renueva la orden cada 100 ms; al soltar envia STOP inmediatamente.
const uint32_t WEB_MANUAL_FAILSAFE_MS = 400;

static const DRAM_ATTR int8_t encoder_table[] = {
    0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0
};

enum LogLevel { LOG_ERROR=0, LOG_WARN=1, LOG_INFO=2, LOG_DEBUG=3 };

// ===================================================================
// HTML de control manual por referencias de velocidad (RPM)
// ===================================================================

const char htmlPage[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html><head>
<title>Robot Control</title>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<style>
*{margin:0;padding:0;box-sizing:border-box}
body{background:#0a0a0a;color:#e0e0e0;font-family:monospace;padding:8px;user-select:none}
h2{color:#00e676;text-align:center;padding:8px 0;letter-spacing:2px;font-size:16px}
.stream{width:100%;max-width:640px;display:block;margin:0 auto 8px;border:2px solid #00e676;border-radius:6px;background:#111}
.panel{background:#141414;padding:10px;margin:6px 0;border-radius:8px;border:1px solid #222;font-size:13px}
.panel p{margin:3px 0}
.val{color:#00e676;font-weight:bold}
.dir{color:#ffeb3b;font-size:15px;font-weight:bold}
.ctrl{display:grid;grid-template-columns:repeat(3,70px);grid-template-rows:repeat(3,70px);gap:6px;justify-content:center;margin:10px auto}
.btn{background:#1e1e1e;border:2px solid #333;border-radius:10px;color:#fff;font-size:22px;cursor:pointer;display:flex;align-items:center;justify-content:center;transition:all 0.1s;-webkit-tap-highlight-color:transparent;touch-action:none;text-decoration:none}
.btn:active,.btn.active{background:#00e676;border-color:#00e676;color:#000;transform:scale(0.93)}
.stop-btn{background:#1e1e1e;border:2px solid #f44336;border-radius:10px;color:#f44336;font-size:18px;cursor:pointer;display:flex;align-items:center;justify-content:center;touch-action:none;text-decoration:none}
.stop-btn:active{background:#f44336;color:#fff}
.empty{visibility:hidden}
.bottom{display:flex;gap:8px;margin:8px 0}
.bottom button{flex:1;padding:10px;border:1px solid #333;border-radius:6px;background:#1e1e1e;color:#aaa;cursor:pointer;font-family:monospace;font-size:12px}
.bottom button:active{background:#333}
.telemetry{width:100%;height:160px;border:0;display:block;background:#141414}
.hint{text-align:center;color:#888;font-size:11px;margin-top:-4px}
</style></head><body
onmouseup="if(window.ecibotHolding){clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';}"
ontouchend="if(window.ecibotHolding){clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';}">
<h2>&#9679; ROBOT CONTROL</h2>
<p style="text-align:center"><a href="/identificacion" style="color:#00e676">Identificacion de motores: PWM directo y RPM</a></p>

<img class="stream" src="http://192.168.4.50:81/stream" id="camStream">

<div class="panel"><iframe class="telemetry" src="/telemetry"></iframe></div>

<div class="ctrl">
  <div class="empty"></div>
  <button type="button" class="btn"
          onmousedown="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: ADELANTE';fetch('/move?dir=forward',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=forward',{cache:'no-store'});},100);return false"
          ontouchstart="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: ADELANTE';fetch('/move?dir=forward',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=forward',{cache:'no-store'});},100);return false"
          onmouseleave="if(window.ecibotHolding){clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';}">&#9650;</button>
  <div class="empty"></div>
  <button type="button" class="btn"
          onmousedown="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: IZQUIERDA';fetch('/move?dir=left',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=left',{cache:'no-store'});},100);return false"
          ontouchstart="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: IZQUIERDA';fetch('/move?dir=left',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=left',{cache:'no-store'});},100);return false"
          onmouseleave="if(window.ecibotHolding){clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';}">&#9664;</button>
  <button type="button" class="stop-btn" id="stopButton"
          onmousedown="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';return false"
          ontouchstart="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';return false">&#9632;</button>
  <button type="button" class="btn"
          onmousedown="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: DERECHA';fetch('/move?dir=right',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=right',{cache:'no-store'});},100);return false"
          ontouchstart="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: DERECHA';fetch('/move?dir=right',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=right',{cache:'no-store'});},100);return false"
          onmouseleave="if(window.ecibotHolding){clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';}">&#9654;</button>
  <div class="empty"></div>
  <button type="button" class="btn"
          onmousedown="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: ATRAS';fetch('/move?dir=backward',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=backward',{cache:'no-store'});},100);return false"
          ontouchstart="clearInterval(window.ecibotHoldTimer);window.ecibotHolding=true;document.getElementById('commandStatus').textContent='Mando: ATRAS';fetch('/move?dir=backward',{cache:'no-store'});window.ecibotHoldTimer=setInterval(function(){fetch('/move?dir=backward',{cache:'no-store'});},100);return false"
          onmouseleave="if(window.ecibotHolding){clearInterval(window.ecibotHoldTimer);window.ecibotHolding=false;fetch('/move?dir=stop',{cache:'no-store'});document.getElementById('commandStatus').textContent='Mando: STOP';}">&#9660;</button>
  <div class="empty"></div>
</div>
<div class="hint">Mantenga pulsado para mover &middot; al soltar se detiene</div>
<div class="panel" id="commandStatus">Mando directo: listo</div>
<noscript><div class="panel" style="color:#f44336">JavaScript está desactivado en el navegador.</div></noscript>

<div class="bottom">
  <button onclick="fetch('/resetEncoders')">Reset Encoders</button>
  <button onclick="fetch('/toggleDriver')">Toggle Driver</button>
</div>

</body></html>
)rawliteral";

// ===================================================================
// UTILIDADES
// ===================================================================

void writeCommandLed(bool on) {
    digitalWrite(COMMAND_LED_PIN,
                 (on == COMMAND_LED_ACTIVE_HIGH) ? HIGH : LOW);
}

// Pulso no bloqueante: no retrasa el comando ni la orden de STOP.
void signalCommandReceived() {
    writeCommandLed(true);
    commandLedOffAt = millis() + COMMAND_LED_PULSE_MS;
    commandLedOn = true;
}

void updateCommandLed() {
    if (commandLedOn &&
        static_cast<int32_t>(millis() - commandLedOffAt) >= 0) {
        writeCommandLed(false);
        commandLedOn = false;
    }
}

void logMessage(LogLevel level, const char* format, ...) {
    if (!config.debugMode && level > LOG_WARN) return;
    const char* lv[] = {"ERROR","WARN","INFO","DEBUG"};
    Serial.printf("[%s] ", lv[level]);
    va_list args; va_start(args, format);
    vprintf(format, args); va_end(args);
    Serial.println();
}

bool isValidNumber(const String& str) {
    if (str.length() == 0) return false;
    size_t start = (str[0] == '-') ? 1 : 0;
    if (start == str.length()) return false;
    for (size_t i = start; i < str.length(); i++)
        if (!isDigit(str[i]) && str[i] != '.') return false;
    return true;
}

// initRSTController, resetRSTDynamics, calculateRSTControl -> rst_velocidad.h
// resetSpeedKalman, updateSpeedKalman                     -> kalman_velocidad.h

void loadConfiguration() {
    preferences.begin("motor-ctrl", false);
    // Perfil de los motores de 3000 RPM: 140 flancos decodificados por vuelta.
    // La clave r_ppr evita que la NVS reutilice el antiguo valor de 271.
    config.pulsosPorRevolucion = preferences.getInt("r_ppr", DEFAULT_PPR);
    // El RST discreto requiere que medicion y control usen exactamente el
    // mismo periodo con el que se implementaron sus coeficientes.
    config.intervaloRPM        = PID_INTERVAL_MS;
    config.factorCorreccionRPM = preferences.getFloat("r_rpm_fac", 1.0f);
    size_t sl = preferences.getString("ssid", config.ssidAP, sizeof(config.ssidAP));
    if (!sl) strcpy(config.ssidAP, DEFAULT_SSID);
    size_t pl = preferences.getString("pass", config.passwordAP, sizeof(config.passwordAP));
    if (!pl) strcpy(config.passwordAP, DEFAULT_PASSWORD);
    config.debugMode = preferences.getBool("debug", false);
    // Claves nuevas: impiden que unas ganancias antiguas (2.0/0.5/0.1)
    // guardadas en NVS se apliquen accidentalmente a esta primera prueba.
    config.kp1 = preferences.getFloat("qpid_kp1", DEFAULT_KP);
    config.ki1 = preferences.getFloat("qpid_ki1", DEFAULT_KI);
    config.kd1 = preferences.getFloat("qpid_kd1", DEFAULT_KD);
    config.kp2 = preferences.getFloat("qpid_kp2", DEFAULT_KP);
    config.ki2 = preferences.getFloat("qpid_ki2", DEFAULT_KI);
    config.kd2 = preferences.getFloat("qpid_kd2", DEFAULT_KD);
    preferences.end();
    inv_pulsos_por_rev = 1.0f / config.pulsosPorRevolucion;
}

// ===================================================================
// INTERRUPCIONES DE ENCODER
// ===================================================================

void IRAM_ATTR updateEncoder1() {
    uint32_t pins = REG_READ(GPIO_IN_REG);
    uint32_t newState = ((pins >> ENCODER_C1) & 1) << 1 |
                        ((pins >> ENCODER_C2) & 1);
    portENTER_CRITICAL_ISR(&encoderMux);
    uint32_t changed = lastEncoded1 ^ newState;
    if (changed & 0b10) encoder1EdgesA = encoder1EdgesA + 1;   // volatile: sin ++ (C++20)
    if (changed & 0b01) encoder1EdgesB = encoder1EdgesB + 1;
    encoder1_state = newState;
    const long step1 = ENCODER1_SIGN *
                         encoder_table[(lastEncoded1 << 2) | encoder1_state];
    encoderCount1 = encoderCount1 + step1;   // volatile: sin += (C++20)
    lastEncoded1 = encoder1_state;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

void IRAM_ATTR updateEncoder2() {
    uint32_t pins = REG_READ(GPIO_IN_REG);
    uint32_t newState = ((pins >> ENCODER_D1) & 1) << 1 |
                        ((pins >> ENCODER_D2) & 1);
    portENTER_CRITICAL_ISR(&encoderMux);
    uint32_t changed = lastEncoded2 ^ newState;
    if (changed & 0b10) encoder2EdgesA = encoder2EdgesA + 1;   // volatile: sin ++ (C++20)
    if (changed & 0b01) encoder2EdgesB = encoder2EdgesB + 1;
    encoder2_state = newState;
    const long step2 = ENCODER2_SIGN *
                         encoder_table[(lastEncoded2 << 2) | encoder2_state];
    encoderCount2 = encoderCount2 + step2;   // volatile: sin += (C++20)
    lastEncoded2 = encoder2_state;
    portEXIT_CRITICAL_ISR(&encoderMux);
}

// ===================================================================
// HARDWARE
// ===================================================================

void setupMotorPWM() {
    for (int i = 0; i < 2; i++) {
        ledc_timer_config_t tc = {
            .speed_mode      = LEDC_LOW_SPEED_MODE,
            .duty_resolution = (ledc_timer_bit_t)PWM_RESOLUTION,
            .timer_num       = motorConfigs[i].timer,
            .freq_hz         = (uint32_t)PWM_FREQUENCY,
            .clk_cfg         = LEDC_AUTO_CLK
        };
        ESP_ERROR_CHECK(ledc_timer_config(&tc));
        ledc_channel_config_t cc = {
            .gpio_num   = motorConfigs[i].pinEnable,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = motorConfigs[i].pwmChannel,
            .intr_type  = LEDC_INTR_DISABLE,   // explicito (antes 0 por omision)
            .timer_sel  = motorConfigs[i].timer,
            .duty       = 0,
            .hpoint     = 0,
            .flags      = {0}                  // explicito (antes 0 por omision)
        };
        ESP_ERROR_CHECK(ledc_channel_config(&cc));
        pinMode(motorConfigs[i].pin1, OUTPUT);
        pinMode(motorConfigs[i].pin2, OUTPUT);
        digitalWrite(motorConfigs[i].pin1, LOW);
        digitalWrite(motorConfigs[i].pin2, LOW);
    }
}

void setupEncoders() {
    pinMode(ENCODER_C1, INPUT_PULLUP); pinMode(ENCODER_C2, INPUT_PULLUP);
    pinMode(ENCODER_D1, INPUT_PULLUP); pinMode(ENCODER_D2, INPUT_PULLUP);

    // Empezar desde el estado electrico real evita una cuenta falsa al arrancar.
    lastEncoded1 = ((uint32_t)digitalRead(ENCODER_C1) << 1) |
                    (uint32_t)digitalRead(ENCODER_C2);
    lastEncoded2 = ((uint32_t)digitalRead(ENCODER_D1) << 1) |
                    (uint32_t)digitalRead(ENCODER_D2);
    encoder1_state = lastEncoded1;
    encoder2_state = lastEncoded2;

    attachInterrupt(digitalPinToInterrupt(ENCODER_C1), updateEncoder1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER_C2), updateEncoder1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER_D1), updateEncoder2, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER_D2), updateEncoder2, CHANGE);

    Serial.printf("[ENC] IZQ GPIO%d/GPIO%d estado=%d%d | "
                  "DER GPIO%d/GPIO%d estado=%d%d | CPR=%d\n",
                  ENCODER_C1, ENCODER_C2,
                  digitalRead(ENCODER_C1), digitalRead(ENCODER_C2),
                  ENCODER_D1, ENCODER_D2,
                  digitalRead(ENCODER_D1), digitalRead(ENCODER_D2),
                  config.pulsosPorRevolucion);
}

// ===================================================================
// CONTROL DE MOTOR
// ===================================================================

// Prepara direccion y duty, pero permite aplazar la actualizacion del canal.
// Esto se usa para cargar ambos motores antes de arrancarlos juntos.
void IRAM_ATTR prepareMotorOutput(uint8_t idx, int16_t value) {
    if (idx > 1) return;
    value = constrain(value, -PWM_MAX_DUTY, PWM_MAX_DUTY);
    if (idx == 0) current_pwm1 = value; else current_pwm2 = value;
    const MotorConfig* m = &motorConfigs[idx];
    // Normaliza el sentido: un valor positivo siempre significa avance.
    bool invert = (idx == 0) ? MOTOR1_INVERTED : MOTOR2_INVERTED;
    if (value > 0) {
        digitalWrite(m->pin1, invert ? LOW  : HIGH);
        digitalWrite(m->pin2, invert ? HIGH : LOW);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, m->pwmChannel, value);
    } else if (value < 0) {
        digitalWrite(m->pin1, invert ? HIGH : LOW);
        digitalWrite(m->pin2, invert ? LOW  : HIGH);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, m->pwmChannel, -value);
    } else {
        digitalWrite(m->pin1, LOW); digitalWrite(m->pin2, LOW);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, m->pwmChannel, 0);
    }
}

void IRAM_ATTR controlMotorOptimized(uint8_t idx, int16_t value) {
    if (idx > 1) return;
    prepareMotorOutput(idx, value);
    const MotorConfig* m = &motorConfigs[idx];
    ledc_update_duty(LEDC_LOW_SPEED_MODE, m->pwmChannel);
}

void IRAM_ATTR controlBothMotorsOptimized(int16_t value1, int16_t value2) {
    prepareMotorOutput(0, value1);
    prepareMotorOutput(1, value2);
    // Los dos duty ya estan cargados. Las actualizaciones consecutivas quedan
    // separadas solo por unas pocas instrucciones, no por dos peticiones WiFi.
    ledc_update_duty(LEDC_LOW_SPEED_MODE, motorConfigs[0].pwmChannel);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, motorConfigs[1].pwmChannel);
}

void disableSpeedControl(bool clearFaults) {
    portENTER_CRITICAL(&controlMux);
    speedCommandActive = false;
    identificationRunning = false;
    webManualActive = false;
    webManualUntilMs = 0;
    PIDController* pids[2] = {&pidController1, &pidController2};
    for (int i = 0; i < 2; ++i) {
        pids[i]->enabled = false;
        pids[i]->setpoint = 0.0f;
        pids[i]->output = 0.0f;
        pids[i]->delta_output = 0.0f;
        pids[i]->error_prev = 0.0f;
        pids[i]->direction_fault_count = 0;
        pids[i]->direction_grace_until_ms = 0;
        if (clearFaults) pids[i]->fault = false;
    }
    controlMotorOptimized(0, 0);
    controlMotorOptimized(1, 0);
    portEXIT_CRITICAL(&controlMux);
}

void setSpeedReferences(float rpm_m1, float rpm_m2) {
    portENTER_CRITICAL(&controlMux);
    const bool identifying = identificationMode;
    portEXIT_CRITICAL(&controlMux);
    if (identifying) return;
    rpm_m1 = constrain(rpm_m1, -MAX_USER_RPM, MAX_USER_RPM);
    rpm_m2 = constrain(rpm_m2, -MAX_USER_RPM, MAX_USER_RPM);

    if (fabsf(rpm_m1) < MIN_CONTROL_RPM &&
        fabsf(rpm_m2) < MIN_CONTROL_RPM) {
        disableSpeedControl(false);
        return;
    }

    portENTER_CRITICAL(&controlMux);
    if (identificationMode) { portEXIT_CRITICAL(&controlMux); return; }
    lastSpeedCommandMs = millis();
    speedCommandActive = true;

    // Una falla de signo/velocidad detiene las dos ruedas y queda enclavada
    // hasta recibir CMD:STOP. No se permite avanzar con un solo lazo activo.
    if (pidController1.fault || pidController2.fault) {
        pidController1.enabled = false;
        pidController2.enabled = false;
        speedCommandActive = false;
        portEXIT_CRITICAL(&controlMux);
        controlMotorOptimized(0, 0);
        controlMotorOptimized(1, 0);
        return;
    }

    PIDController* pids[2] = {&pidController1, &pidController2};
    const float refs[2] = {rpm_m1, rpm_m2};

    for (int i = 0; i < 2; ++i) {
        PIDController* pid = pids[i];
        const float new_ref = refs[i];
        const bool valid_ref = fabsf(new_ref) >= MIN_CONTROL_RPM;
        const bool direction_changed = pid->setpoint * new_ref < 0.0f;
        const bool starting = !pid->enabled;

        pid->setpoint = valid_ref ? new_ref : 0.0f;
        pid->output_min = new_ref >= 0.0f ? 0.0f : -MAX_CLOSED_LOOP_PWM;
        pid->output_max = new_ref >= 0.0f ? MAX_CLOSED_LOOP_PWM : 0.0f;
        pid->enabled = valid_ref && !pid->fault;

        if (!pid->enabled) {
            resetRSTDynamics(pid);
        } else if (starting || direction_changed) {
            resetRSTDynamics(pid);
        }
    }
    portEXIT_CRITICAL(&controlMux);
}

// ===================================================================
// CÁLCULO RPM
// ===================================================================

void calcularRPMYDireccion() {
    static uint32_t lastT = 0;
    static uint32_t lastEncoderReport = 0;
    static long reportCount1Prev = 0, reportCount2Prev = 0;
    uint32_t now = millis();
    if (now - lastT < (uint32_t)config.intervaloRPM) return;
    float dt = (now - lastT) * 0.001f;

    long count1, count2;
    uint32_t edges1A, edges1B, edges2A, edges2B;
    uint32_t state1, state2, resetEpoch;
    portENTER_CRITICAL(&encoderMux);
    count1 = encoderCount1;
    count2 = encoderCount2;
    resetEpoch = encoderResetEpoch;
    edges1A = encoder1EdgesA;
    edges1B = encoder1EdgesB;
    edges2A = encoder2EdgesA;
    edges2B = encoder2EdgesB;
    state1 = encoder1_state;
    state2 = encoder2_state;
    portEXIT_CRITICAL(&encoderMux);

    long p1 = count1 - encoderCount1_prev;
    long p2 = count2 - encoderCount2_prev;
    rpm1 = (p1 * inv_pulsos_por_rev) * (SECONDS_TO_MINUTES / dt) * config.factorCorreccionRPM;
    rpm2 = (p2 * inv_pulsos_por_rev) * (SECONDS_TO_MINUTES / dt) * config.factorCorreccionRPM;
    filtered_rpm1 = updateSpeedKalman(&speedKalman1, rpm1, dt);
    filtered_rpm2 = updateSpeedKalman(&speedKalman2, rpm2, dt);
    encoderCount1_prev = count1;
    encoderCount2_prev = count2;
    lastT = now;
    revolutions1 = count1 * inv_pulsos_por_rev;
    revolutions2 = count2 * inv_pulsos_por_rev;

    // El puerto serie es mucho más lento que el lazo de 20 ms. Reportar a
    // 1 Hz evita que una impresión bloquee la tarea de encoder y atrase el PID.
    if (now - lastEncoderReport >= 1000) {
        uint32_t reportDt = now - lastEncoderReport;
        long reportDelta1 = count1 - reportCount1Prev;
        long reportDelta2 = count2 - reportCount2Prev;
        float testRpm1 = reportDelta1 * 60000.0f /
                         (config.pulsosPorRevolucion * reportDt);
        float testRpm2 = reportDelta2 * 60000.0f /
                         (config.pulsosPorRevolucion * reportDt);
        Serial.printf("[ENC] IZQ total=%ld delta=%+ld rpm=%.1f | "
                      "DER total=%ld delta=%+ld rpm=%.1f\n",
                      count1, reportDelta1, testRpm1,
                      count2, reportDelta2, testRpm2);
        if (config.debugMode) {
            Serial.printf("[RAW] IZQ A=%lu B=%lu estado=%lu%lu | "
                          "DER A=%lu B=%lu estado=%lu%lu\n",
                          (unsigned long)edges1A, (unsigned long)edges1B,
                          (unsigned long)((state1 >> 1) & 1),
                          (unsigned long)(state1 & 1),
                          (unsigned long)edges2A, (unsigned long)edges2B,
                          (unsigned long)((state2 >> 1) & 1),
                          (unsigned long)(state2 & 1));
        }
        reportCount1Prev = count1;
        reportCount2Prev = count2;
        lastEncoderReport = now;
    }

    strcpy(motor1_direction, current_pwm1>0?"Adelante":current_pwm1<0?"Atras":"Detenido");
    strcpy(motor2_direction, current_pwm2>0?"Adelante":current_pwm2<0?"Atras":"Detenido");

    float diff = fabs(filtered_rpm1 - filtered_rpm2);
    float avg  = (fabs(filtered_rpm1) + fabs(filtered_rpm2)) * 0.5f;
    if (avg < 10) strcpy(robot_direction, "Detenido");
    else if (diff < avg*0.1f)
        strcpy(robot_direction, (filtered_rpm1>0&&filtered_rpm2>0)?"Adelante":"Atras");
    else
        strcpy(robot_direction, fabs(filtered_rpm1)>fabs(filtered_rpm2)?"Gir.Derecha":"Gir.Izquierda");

    currentSensorData.encoder1 = count1;
    currentSensorData.encoder2 = count2;
    currentSensorData.raw_rpm1 = rpm1;
    currentSensorData.raw_rpm2 = rpm2;
    currentSensorData.interval_ms = (uint32_t)lroundf(dt * 1000.0f);
    currentSensorData.rpm1     = filtered_rpm1;
    currentSensorData.rpm2     = filtered_rpm2;
    currentSensorData.rev1     = revolutions1;
    currentSensorData.rev2     = revolutions2;
    strcpy(currentSensorData.direction1, motor1_direction);
    strcpy(currentSensorData.direction2, motor2_direction);
    strcpy(currentSensorData.robotDir,   robot_direction);
    portENTER_CRITICAL(&controlMux);
    currentSensorData.setpoint_rpm1 = pidController1.setpoint;
    currentSensorData.actual_pwm1 = current_pwm1;
    currentSensorData.actual_pwm2 = current_pwm2;
    currentSensorData.setpoint_rpm2 = pidController2.setpoint;
    currentSensorData.pid_enabled1  = pidController1.enabled;
    currentSensorData.pid_enabled2  = pidController2.enabled;
    currentSensorData.pid_output1   = pidController1.output;
    currentSensorData.pid_output2   = pidController2.output;
    currentSensorData.pid_delta1    = pidController1.delta_output;
    currentSensorData.pid_delta2    = pidController2.delta_output;
    currentSensorData.pid_fault1    = pidController1.fault;
    currentSensorData.pid_fault2    = pidController2.fault;
    portEXIT_CRITICAL(&controlMux);
    currentSensorData.timestamp     = now;
    currentSensorData.encoder_epoch = resetEpoch;

    if (sensorDataQueue) xQueueOverwrite(sensorDataQueue, &currentSensorData);
    if (telemetryDataQueue &&
        xQueueSend(telemetryDataQueue, &currentSensorData, 0) != pdPASS) {
        // Nunca bloquear la lectura de encoders. Si el WiFi se retrasa, se
        // descarta la muestra más antigua y se conserva la recién medida.
        SensorData discarded;
        xQueueReceive(telemetryDataQueue, &discarded, 0);
        if (xQueueSend(telemetryDataQueue, &currentSensorData, 0) != pdPASS) {
            telemetryDroppedSamples++;
        }
    }
}

// ===================================================================
// ── NUEVO: UDP LISTENER ────────────────────────────────────────────
// ===================================================================

void udpListenerInit() {
    udp.begin(UDP_LISTEN_PORT);
    Serial.printf("[UDP] Escuchando en puerto %d\n", UDP_LISTEN_PORT);
}

void sendMotorTelemetrySample(const SensorData& sample) {
    if (!telemetryTargetKnown) return;

    bool manualActive;
    portENTER_CRITICAL(&controlMux);
    manualActive = webManualActive || identificationMode;
    portEXIT_CRITICAL(&controlMux);

    MotorTelemetryPacketV3 packet{};
    packet.magic       = UDP_TELEMETRY_MAGIC;
    packet.version     = 3;
    packet.packet_size = sizeof(packet);
    packet.sequence    = ++telemetrySequence;
    packet.sample_ms   = sample.timestamp;
    packet.uptime_ms   = millis();
    packet.boot_id     = telemetryBootId;
    packet.reset_epoch = sample.encoder_epoch;
    packet.encoder1    = static_cast<int32_t>(sample.encoder1);
    packet.encoder2    = static_cast<int32_t>(sample.encoder2);
    packet.cpr         = config.pulsosPorRevolucion;
    packet.flags       = digitalRead(DRIVER_ENABLE_PIN) ? 0x01 : 0x00;
    if (sample.pid_fault1) packet.flags |= 0x02;
    if (sample.pid_fault2) packet.flags |= 0x04;
    if (manualActive)      packet.flags |= 0x08;
    packet.setpoint1 = sample.setpoint_rpm1;
    packet.setpoint2 = sample.setpoint_rpm2;
    packet.rpm1      = sample.rpm1;
    packet.rpm2      = sample.rpm2;
    packet.pwm1      = static_cast<float>(sample.actual_pwm1);
    packet.pwm2      = static_cast<float>(sample.actual_pwm2);

    udp.beginPacket(telemetryTargetIp, UDP_TELEMETRY_PORT);
    udp.write(reinterpret_cast<const uint8_t*>(&packet), sizeof(packet));
    udp.endPacket();
}

/**
 * Protocolos aceptados:
 *   SPD:<RPM_M1>:<RPM_M2>       referencia para los dos controladores RST
 *   CMD:<ACCION>:<RPM1>:<RPM2>  compatibilidad manual; tambien usa los RST
 */
void parseAndExecuteUDP(const char* msg) {
    signalCommandReceived();

    if (strncmp(msg, "SPD:", 4) == 0) {
        // No usar sscanf("%f"): algunas configuraciones de la biblioteca C
        // embebida omiten el soporte de flotantes. strtof es explícito y
        // permite comprobar los dos separadores del protocolo.
        char* end1 = nullptr;
        char* end2 = nullptr;
        const char* value1 = msg + 4;
        float ref1 = strtof(value1, &end1);
        if (end1 == value1 || *end1 != ':') {
            Serial.printf("[UDP] Referencia RPM invalida: %s\n", msg);
            disableSpeedControl(false);
            return;
        }

        const char* value2 = end1 + 1;
        float ref2 = strtof(value2, &end2);
        if (end2 == value2 || (*end2 != '\0' && *end2 != '\r' && *end2 != '\n')) {
            Serial.printf("[UDP] Referencia RPM invalida: %s\n", msg);
            disableSpeedControl(false);
            return;
        }

        setSpeedReferences(ref1, ref2);
        return;
    }

    char  action[16] = {0};
    int   rpm1 = 0, rpm2 = 0;

    if (sscanf(msg, "CMD:%15[^:]:%d:%d", action, &rpm1, &rpm2) < 1) {
        Serial.printf("[UDP] Formato invalido: %s\n", msg);
        return;
    }

    rpm1 = constrain(rpm1, 0, (int)MAX_USER_RPM);
    rpm2 = constrain(rpm2, 0, (int)MAX_USER_RPM);

    // STOP detiene inmediatamente y libera fallas enclavadas. Los demás
    // comandos se convierten en referencias de velocidad; nunca aplican PWM.
    if (strcmp(action, "STOP") == 0) {
        Serial.println("[UDP] STOP");
        disableSpeedControl(true);
        return;
    }

    Serial.printf("[UDP] %s  REF1=%d RPM  REF2=%d RPM\n", action, rpm1, rpm2);

    if (strcmp(action, "FWD") == 0) {
        setSpeedReferences((float)rpm1, (float)rpm2);
    } else if (strcmp(action, "BWD") == 0) {
        setSpeedReferences(-(float)rpm1, -(float)rpm2);
    } else if (strcmp(action, "LEFT") == 0) {
        setSpeedReferences((float)rpm1, (float)rpm2);
    } else if (strcmp(action, "RIGHT") == 0) {
        setSpeedReferences((float)rpm1, (float)rpm2);
    } else {
        Serial.printf("[UDP] Accion desconocida: %s\n", action);
    }
}

// ===================================================================
// TAREAS FREERTOS
// ===================================================================

void encoderTask(void* p) {
    TickType_t xLast = xTaskGetTickCount();
    while (1) {
        calcularRPMYDireccion();
        vTaskDelayUntil(&xLast, pdMS_TO_TICKS(config.intervaloRPM));
    }
}

void pidTask(void* p) {
    TickType_t xLast = xTaskGetTickCount();
    uint32_t lastPidReport = 0;
    while (1) {
        const uint32_t now = millis();
        bool timedOut = false;
        bool faultDetected = false;
        bool active = false;
        int16_t out1 = 0, out2 = 0;
        float sp1 = 0.0f, sp2 = 0.0f;
        float du1 = 0.0f, du2 = 0.0f;

        if (!digitalRead(DRIVER_ENABLE_PIN)) {
            // No acumular mando mientras el puente está en STANDBY; así no hay
            // un salto brusco cuando el usuario lo habilite.
            portENTER_CRITICAL(&controlMux);
            if (pidController1.enabled) resetRSTDynamics(&pidController1);
            if (pidController2.enabled) resetRSTDynamics(&pidController2);
            identificationRunning = false;
            controlMotorOptimized(0, 0);
            controlMotorOptimized(1, 0);
            portEXIT_CRITICAL(&controlMux);
            vTaskDelayUntil(&xLast, pdMS_TO_TICKS(PID_INTERVAL_MS));
            continue;
        }

        portENTER_CRITICAL(&controlMux);
        bool webManualExpired = false;
        if (identificationMode) {
            if (identificationRunning &&
                (uint32_t)(now - identificationHeartbeatMs) > IDENTIFICATION_TIMEOUT_MS) {
                identificationRunning = false;
                controlMotorOptimized(0, 0);
                controlMotorOptimized(1, 0);
            }
            portEXIT_CRITICAL(&controlMux);
            vTaskDelayUntil(&xLast, pdMS_TO_TICKS(PID_INTERVAL_MS));
            continue;
        }
        if (webManualActive) {
            if ((int32_t)(webManualUntilMs - now) > 0) {
                // El mantenimiento del comando vive en la ESP, no en el
                // navegador. Así no vence el watchdog mientras sigue pulsado.
                lastSpeedCommandMs = now;
            } else {
                webManualActive = false;
                webManualUntilMs = 0;
                webManualExpired = true;
            }
        }
        active = speedCommandActive;
        if (active && (webManualExpired ||
            (uint32_t)(now - lastSpeedCommandMs) > SPEED_COMMAND_TIMEOUT_MS)) {
            timedOut = true;
            speedCommandActive = false;
            pidController1.enabled = false;
            pidController2.enabled = false;
            pidController1.output = pidController2.output = 0.0f;
            pidController1.delta_output = pidController2.delta_output = 0.0f;
        }

        if (!timedOut && active) {
            PIDController* pids[2] = {&pidController1, &pidController2};
            const float measurements[2] = {rpm1, rpm2};

            for (int i = 0; i < 2; ++i) {
                PIDController* pid = pids[i];
                if (!pid->enabled) continue;

                const float measured = measurements[i];
                if (fabsf(measured) > MAX_SAFE_TEST_RPM) {
                    pid->fault = true;
                }

                const bool directionGraceFinished =
                    (int32_t)(now - pid->direction_grace_until_ms) >= 0;
                if (directionGraceFinished &&
                    fabsf(measured) >= MIN_CONTROL_RPM &&
                    pid->setpoint * measured < 0.0f) {
                    if (pid->direction_fault_count < 255) pid->direction_fault_count++;
                } else {
                    pid->direction_fault_count = 0;
                }

                if (pid->direction_fault_count >= DIRECTION_FAULT_SAMPLES) {
                    pid->fault = true;
                }
                if (pid->fault) faultDetected = true;
            }

            if (faultDetected) {
                speedCommandActive = false;
                pidController1.enabled = false;
                pidController2.enabled = false;
                pidController1.output = pidController2.output = 0.0f;
                pidController1.delta_output = pidController2.delta_output = 0.0f;
            } else {
                if (pidController1.enabled) {
                    out1 = (int16_t)lroundf(
                        calculateRSTControl(&pidController1, rpm1));
                }
                if (pidController2.enabled) {
                    out2 = (int16_t)lroundf(
                        calculateRSTControl(&pidController2, rpm2));
                }
                sp1 = pidController1.setpoint;
                sp2 = pidController2.setpoint;
                du1 = pidController1.delta_output;
                du2 = pidController2.delta_output;
            }
        }

        // Mantener la decisión de modo y la escritura de actuadores en la
        // misma sección crítica evita que un PWM PID atrasado pise un STOP
        // recibido simultáneamente por el otro núcleo.
        if (timedOut || faultDetected) {
            controlBothMotorsOptimized(0, 0);
        } else if (active && speedCommandActive) {
            controlBothMotorsOptimized(out1, out2);
        }
        portEXIT_CRITICAL(&controlMux);

        if (timedOut) {
            Serial.println("[SEGURIDAD] Timeout SPD: motores detenidos");
        } else if (faultDetected) {
            Serial.println("[FALLO RST] Signo de encoder incorrecto o sobrevelocidad. Envie STOP para liberar.");
        } else if (active) {
            if (now - lastPidReport >= 500) {
                Serial.printf("[RST] M1 SP=%6.1f RPM=%6.1f dU=%+6.2f PWM=%d | "
                              "M2 SP=%6.1f RPM=%6.1f dU=%+6.2f PWM=%d\n",
                              sp1, rpm1, du1, out1,
                              sp2, rpm2, du2, out2);
                lastPidReport = now;
            }
        }
        vTaskDelayUntil(&xLast, pdMS_TO_TICKS(PID_INTERVAL_MS));
    }
}

void motorTask(void* p) {
    // Sin watchdog: usa timeout de 500ms en lugar de portMAX_DELAY
    // portMAX_DELAY bloquea indefinidamente → watchdog no se puede resetear
    MotorCommand cmd;
    while (1) {
        // Esperar comando máximo 500ms, luego continuar el loop
        if (xQueueReceive(motorCommandQueue, &cmd, pdMS_TO_TICKS(500)) == pdPASS) {
            if (cmd.motor>=1 && cmd.motor<=2 && cmd.pwm>=-PWM_MAX_DUTY && cmd.pwm<=PWM_MAX_DUTY) {
                portENTER_CRITICAL(&controlMux);
                bool blocked = identificationMode;
                portEXIT_CRITICAL(&controlMux);
                if (blocked) continue;
                disableSpeedControl(false);
                portENTER_CRITICAL(&controlMux);
                if (!identificationMode)
                controlMotorOptimized(cmd.motor-1, cmd.pwm);
                portEXIT_CRITICAL(&controlMux);
            }
        }
        // Sin yield extra: el timeout de xQueueReceive ya cede el CPU
    }
}

void webServerTask(void* p) {
    uint32_t last_stack_report = 0;
    while (1) {
        server.handleClient();
        dnsServer.processNextRequest();
        updateCommandLed();
        // Reportar stack mínimo cada 5 segundos para detectar overflow
        if (millis() - last_stack_report > 5000) {
            Serial.printf("[STACK] Web=%d Enc=%d PID=%d Mot=%d UDP=%d\n",
                uxTaskGetStackHighWaterMark(webTaskHandle),
                uxTaskGetStackHighWaterMark(encoderTaskHandle),
                uxTaskGetStackHighWaterMark(pidTaskHandle),
                uxTaskGetStackHighWaterMark(motorTaskHandle),
                uxTaskGetStackHighWaterMark(udpTaskHandle));
            last_stack_report = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ── NUEVA TAREA UDP ────────────────────────────────────────────────
void udpTask(void* p) {
    // Sin watchdog aquí: la tarea es no-bloqueante con yield de 10ms
    Serial.printf("[UDP] Tarea en Core %d\n", xPortGetCoreID());
    while (1) {
        int packetSize = udp.parsePacket();
        if (packetSize > 0) {
            telemetryTargetIp = udp.remoteIP();
            telemetryTargetKnown = true;
            int len = udp.read(udp_buf, UDP_BUFFER_SIZE - 1);
            if (len > 0) {
                udp_buf[len] = '\0';
                if (strncmp(udp_buf, "TEL:SUB", 7) == 0) {
                    // La suscripción solo registra la IP del PC. No modifica
                    // referencias, PWM ni el estado del controlador.
                    continue;
                }
                bool manualActive;
                portENTER_CRITICAL(&controlMux);
                manualActive = webManualActive || identificationMode;
                portEXIT_CRITICAL(&controlMux);

                // Mientras el mando web está pulsado, éste tiene precedencia
                // sobre las referencias automáticas. STOP siempre conserva prioridad.
                if (!manualActive || strncmp(udp_buf, "CMD:STOP", 8) == 0) {
                    parseAndExecuteUDP(udp_buf);
                }
            }
        }
        SensorData telemetrySample;
        while (telemetryDataQueue &&
               xQueueReceive(telemetryDataQueue, &telemetrySample, 0) == pdPASS) {
            sendMotorTelemetrySample(telemetrySample);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

// ===================================================================
// HANDLERS WEB
// ===================================================================

void handleRoot() {
    // Evita que el telefono conserve una version anterior de la interfaz.
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.send_P(200, "text/html", htmlPage);
}

void handlePWM() {
    portENTER_CRITICAL(&controlMux);
    bool blocked = identificationMode;
    portEXIT_CRITICAL(&controlMux);
    if (blocked) { server.send(409,"text/plain","Use la pagina de identificacion"); return; }
    // Salida directa reservada para calibración/identificación mediante la
    // URL /setPWM. La interfaz de control remoto no utiliza este endpoint.
    signalCommandReceived();
    if (!server.hasArg("motor") || !server.hasArg("value")) {
        server.send(400,"text/plain","Missing params"); return;
    }
    int motor = server.arg("motor").toInt();
    int value = server.arg("value").toInt();
    if (motor<1||motor>2||value<-PWM_MAX_DUTY||value>PWM_MAX_DUTY) {
        server.send(400,"text/plain","Invalid"); return;
    }
    MotorCommand cmd = {(uint8_t)motor,(int16_t)value,(uint32_t)millis()};
    xQueueSend(motorCommandQueue, &cmd, pdMS_TO_TICKS(100));
    server.send(200,"text/plain","OK");
}

void handleToggleDriver() {
    signalCommandReceived();
    bool cur = digitalRead(DRIVER_ENABLE_PIN);
    disableSpeedControl(false);
    digitalWrite(DRIVER_ENABLE_PIN, !cur);
    Serial.printf("[DRIVER] STBY = %s\n", !cur ? "HIGH (ON)" : "LOW (STANDBY)");
    server.send(200,"text/plain", !cur ? "Driver ON" : "Driver OFF");
}

void handleGetAllData() {
    // Copia coherente publicada por la tarea encoder; no leer campos mientras
    // esa tarea actualiza currentSensorData en el otro nucleo.
    SensorData sample{};
    if (!sensorDataQueue || xQueuePeek(sensorDataQueue, &sample, 0) != pdPASS) {
        server.send(503, "application/json", "{\"error\":\"no_sample\"}");
        return;
    }
    bool manualActive;
    portENTER_CRITICAL(&controlMux);
    manualActive = webManualActive;
    portEXIT_CRITICAL(&controlMux);
    snprintf(jsonBuffer, sizeof(jsonBuffer),
        "{\"enc1\":%ld,\"enc2\":%ld,\"rev1\":%.2f,\"rev2\":%.2f,"
        "\"rpm1\":%.1f,\"rpm2\":%.1f,\"dir1\":\"%s\",\"dir2\":\"%s\","
        "\"sp1\":%.1f,\"sp2\":%.1f,\"pwm1\":%.1f,\"pwm2\":%.1f,"
        "\"du1\":%.2f,\"du2\":%.2f,\"pid1\":%s,\"pid2\":%s,"
        "\"fault1\":%s,\"fault2\":%s,"
        "\"robotDir\":\"%s\",\"driverEnabled\":%s,"
        "\"telemetry_version\":2,\"sample_ms\":%lu,\"uptime_ms\":%lu,"
        "\"boot_id\":%lu,\"reset_epoch\":%lu,\"cpr\":%d,\"manual_active\":%s}",
        sample.encoder1, sample.encoder2,
        sample.rev1, sample.rev2,
        sample.rpm1, sample.rpm2,
        sample.direction1, sample.direction2,
        sample.setpoint_rpm1, sample.setpoint_rpm2,
        sample.pid_output1, sample.pid_output2,
        sample.pid_delta1, sample.pid_delta2,
        sample.pid_enabled1 ? "true" : "false",
        sample.pid_enabled2 ? "true" : "false",
        sample.pid_fault1 ? "true" : "false",
        sample.pid_fault2 ? "true" : "false",
        sample.robotDir,
        digitalRead(DRIVER_ENABLE_PIN) ? "true" : "false",
        (unsigned long)sample.timestamp, (unsigned long)millis(),
        (unsigned long)telemetryBootId, (unsigned long)sample.encoder_epoch,
        config.pulsosPorRevolucion, manualActive ? "true" : "false");
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.send(200,"application/json", jsonBuffer);
}

void handleTelemetryPage() {
    char telemetryPage[1600];
    bool driverEnabled = digitalRead(DRIVER_ENABLE_PIN);

    snprintf(telemetryPage, sizeof(telemetryPage),
        "<!DOCTYPE html><html><head>"
        "<meta http-equiv='refresh' content='1'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<style>*{box-sizing:border-box}body{margin:0;background:#141414;color:#e0e0e0;"
        "font-family:monospace;font-size:13px}p{margin:4px 0}.v{color:#00e676;font-weight:bold}"
        ".d{color:#ffeb3b;font-weight:bold}.on{color:#00e676}.off{color:#f44336}</style>"
        "</head><body>"
        "<p>Estado: <span class='d'>%s</span></p>"
        "<p>M1 IZQ: <span class='v'>%.0f</span> SP | <span class='v'>%.1f</span> RPM | PWM %.0f | dU %+.2f</p>"
        "<p>M2 DER: <span class='v'>%.0f</span> SP | <span class='v'>%.1f</span> RPM | PWM %.0f | dU %+.2f</p>"
        "<p>Enc: M1 <span class='v'>%ld</span> | M2 <span class='v'>%ld</span> | RST %s/%s | Falla %s/%s</p>"
        "<p>Driver: <span class='%s'>%s</span> | Web: <span class='on'>Conectado</span></p>"
        "</body></html>",
        currentSensorData.robotDir,
        currentSensorData.setpoint_rpm1, currentSensorData.rpm1,
        currentSensorData.pid_output1, currentSensorData.pid_delta1,
        currentSensorData.setpoint_rpm2, currentSensorData.rpm2,
        currentSensorData.pid_output2, currentSensorData.pid_delta2,
        currentSensorData.encoder1, currentSensorData.encoder2,
        currentSensorData.pid_enabled1 ? "ON" : "OFF",
        currentSensorData.pid_enabled2 ? "ON" : "OFF",
        currentSensorData.pid_fault1 ? "SI" : "NO",
        currentSensorData.pid_fault2 ? "SI" : "NO",
        driverEnabled ? "on" : "off",
        driverEnabled ? "ON" : "OFF");

    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.sendHeader("Pragma", "no-cache");
    server.sendHeader("Expires", "0");
    server.send(200, "text/html", telemetryPage);
}

void handleCamIP() {
    // API moderna de ESP-IDF 5 / Arduino-ESP32 3.x.
    // Devuelve las IP de los clientes conectados al punto de acceso.
    wifi_sta_list_t wifiStaList = {};
    wifi_sta_mac_ip_list_t wifiStaIpList = {};

    esp_err_t err = esp_wifi_ap_get_sta_list(&wifiStaList);
    if (err == ESP_OK) {
        err = esp_wifi_ap_get_sta_list_with_ip(&wifiStaList, &wifiStaIpList);
    }

    if (err != ESP_OK) {
        Serial.printf("[WiFi] No se pudo obtener la lista de clientes: 0x%x\n", err);
        server.send(200, "application/json", "[]");
        return;
    }

    String json = "[";
    bool first = true;
    for (int i = 0; i < wifiStaIpList.num; i++) {
        uint32_t address = wifiStaIpList.sta[i].ip.addr;
        if (address == 0) continue;
        if (!first) json += ",";
        json += "\"";
        json += IPAddress(address).toString();
        json += "\"";
        first = false;
    }
    json += "]";
    server.send(200, "application/json", json);
}

void handleUdpCmd() {
    if (!server.hasArg("cmd")) { server.send(400,"text/plain","Missing cmd"); return; }
    String cmdStr = server.arg("cmd");
    // Ejecutar el comando UDP directamente (misma función que el listener UDP)
    parseAndExecuteUDP(cmdStr.c_str());

    if (cmdStr.startsWith("CMD:STOP")) {
        server.send(200, "text/plain", "STOP");
        return;
    }

    bool active, pid1Enabled, pid2Enabled, fault1, fault2;
    float sp1, sp2, out1, out2;
    portENTER_CRITICAL(&controlMux);
    active      = speedCommandActive;
    pid1Enabled = pidController1.enabled;
    pid2Enabled = pidController2.enabled;
    fault1      = pidController1.fault;
    fault2      = pidController2.fault;
    sp1         = pidController1.setpoint;
    sp2         = pidController2.setpoint;
    out1        = pidController1.output;
    out2        = pidController2.output;
    portEXIT_CRITICAL(&controlMux);

    char reply[128];
    if (!digitalRead(DRIVER_ENABLE_PIN)) {
        server.send(409, "text/plain", "DRIVER OFF: pulse Toggle Driver");
    } else if (fault1 || fault2) {
        server.send(409, "text/plain", "FALLA RST: pulse STOP para liberar");
    } else if (!active || !pid1Enabled || !pid2Enabled) {
        server.send(409, "text/plain", "RST NO ACTIVO");
    } else {
        snprintf(reply, sizeof(reply),
                 "RST ON | SP %.0f/%.0f RPM | PWM %.0f/%.0f",
                 sp1, sp2, out1, out2);
        server.send(200, "text/plain", reply);
    }
}

void handleWebMove() {
    if (!server.hasArg("dir")) {
        server.send(400, "text/plain", "Missing dir");
        return;
    }

    signalCommandReceived();
    String direction = server.arg("dir");

    if (direction == "stop") {
        disableSpeedControl(true);
        Serial.println("[WEB MANUAL] STOP");
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "text/plain", "STOP | RST OFF");
        return;
    } else {
        if (!digitalRead(DRIVER_ENABLE_PIN)) {
            Serial.println("[WEB MANUAL] Rechazado: DRIVER OFF");
            server.send(409, "text/plain", "DRIVER OFF: pulse Toggle Driver");
            return;
        }

        portENTER_CRITICAL(&controlMux);
        const bool faultLatched = pidController1.fault || pidController2.fault;
        portEXIT_CRITICAL(&controlMux);
        if (faultLatched) {
            Serial.println("[WEB MANUAL] Rechazado: FALLA RST enclavada");
            server.send(409, "text/plain", "FALLA RST: pulse STOP para liberar");
            return;
        }

        float ref1 = 0.0f;
        float ref2 = 0.0f;
        if (direction == "forward") {
            ref1 = 180.0f; ref2 = 180.0f;
        } else if (direction == "backward") {
            ref1 = -180.0f; ref2 = -180.0f;
        } else if (direction == "left") {
            ref1 = 100.0f; ref2 = 180.0f;
        } else if (direction == "right") {
            ref1 = 180.0f; ref2 = 100.0f;
        } else {
            server.send(400, "text/plain", "Invalid dir");
            return;
        }

        setSpeedReferences(ref1, ref2);
        bool commandActive = false;
        bool pid1Enabled = false;
        bool pid2Enabled = false;
        float output1 = 0.0f;
        float output2 = 0.0f;
        portENTER_CRITICAL(&controlMux);
        if (speedCommandActive &&
            pidController1.enabled && pidController2.enabled) {
            webManualActive = true;
            webManualUntilMs = millis() + WEB_MANUAL_FAILSAFE_MS;
        }
        commandActive = speedCommandActive;
        pid1Enabled = pidController1.enabled;
        pid2Enabled = pidController2.enabled;
        output1 = pidController1.output;
        output2 = pidController2.output;
        portEXIT_CRITICAL(&controlMux);
        Serial.printf("[WEB MANUAL] %s SP=%.0f/%.0f RPM\n",
                      direction.c_str(), ref1, ref2);

        if (!commandActive || !pid1Enabled || !pid2Enabled) {
            server.send(409, "text/plain", "RST NO ACTIVO");
            return;
        }

        char reply[128];
        snprintf(reply, sizeof(reply),
                 "RST ON | SP %.0f/%.0f RPM | PWM inicial %.0f/%.0f",
                 ref1, ref2, output1, output2);
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "text/plain", reply);
        return;
    }
}

void handleResetEncoders() {
    signalCommandReceived();
    portENTER_CRITICAL(&encoderMux);
    encoderResetEpoch = encoderResetEpoch + 1;   // volatile: sin ++ (C++20)
    encoderCount1 = 0;
    encoderCount2 = 0;
    encoderCount1_prev = 0;
    encoderCount2_prev = 0;
    encoder1EdgesA = 0;
    encoder1EdgesB = 0;
    encoder2EdgesA = 0;
    encoder2EdgesB = 0;
    portEXIT_CRITICAL(&encoderMux);
    resetSpeedKalman(&speedKalman1, 0.0f);
    resetSpeedKalman(&speedKalman2, 0.0f);
    rpm1 = rpm2 = 0.0f;
    filtered_rpm1 = filtered_rpm2 = 0.0f;
    server.send(200,"text/plain","OK");
}

// ===================================================================
// SETUP
// ===================================================================

#include "motor_identification.h"

void setup() {
    telemetryBootId = esp_random();
    Serial.begin(115200);
    delay(100);
    Serial.println("\n===== ESP32 MOTOR CONTROL RST + UDP =====");

    pinMode(COMMAND_LED_PIN, OUTPUT);
    writeCommandLed(false);

    loadConfiguration();
    // El firmware M1 maneja la rueda izquierda y M2 la derecha. Segun la
    // asignacion indicada, el RST M1 del diagrama pertenece a la derecha.
    initRSTController(&pidController1,
                      RST_DIAGRAM_M1_IS_RIGHT ? RST_DIAGRAM_M2 : RST_DIAGRAM_M1);
    initRSTController(&pidController2,
                      RST_DIAGRAM_M1_IS_RIGHT ? RST_DIAGRAM_M1 : RST_DIAGRAM_M2);
    Serial.printf("[RST] Ts=%d ms | FW M1(IZQ)=RST %s | FW M2(DER)=RST %s | PWM max=%d\n",
                  PID_INTERVAL_MS,
                  RST_DIAGRAM_M1_IS_RIGHT ? "M2" : "M1",
                  RST_DIAGRAM_M1_IS_RIGHT ? "M1" : "M2",
                  MAX_CLOSED_LOOP_PWM);
    Serial.printf("[RPM] Encoder Ts=%d ms | Kalman Q=%.1f R=%.1f\n",
                  config.intervaloRPM, SPEED_KALMAN_Q, SPEED_KALMAN_R);

    // Watchdog deshabilitado — no necesario para control manual
    // esp_task_wdt_init(WATCHDOG_TIMEOUT, true);

    // Hardware
    pinMode(DRIVER_ENABLE_PIN, OUTPUT);
    digitalWrite(DRIVER_ENABLE_PIN, START_DRIVER_DISABLED ? LOW : HIGH);
    if (START_DRIVER_DISABLED)
        Serial.println("[SEGURIDAD] TB6612 en STANDBY. Levante las ruedas y habilite Driver desde la web.");
    setupMotorPWM();
    setupEncoders();

    // Colas FreeRTOS
    motorCommandQueue = xQueueCreate(10, sizeof(MotorCommand));
    sensorDataQueue   = xQueueCreate(1,  sizeof(SensorData));  // longitud 1: requerido por xQueueOverwrite
    telemetryDataQueue = xQueueCreate(32, sizeof(SensorData));

    // WiFi AP
    WiFi.mode(WIFI_AP);
    // Canal 11: evita el canal 1 predeterminado, normalmente mas congestionado.
    // Red visible y maximo 4 clientes (camara, PC y margen de diagnostico).
    WiFi.softAP("ESP32_Control", "12345678", 11, false, 4);
    delay(100);
    WiFi.softAPConfig(IPAddress(192,168,4,1), IPAddress(192,168,4,1), IPAddress(255,255,255,0));
    Serial.printf("[WiFi] AP: ESP32_Control | IP: 192.168.4.1\n");

    dnsServer.start(53, "*", WiFi.softAPIP());

    // ── NUEVO: iniciar UDP después del WiFi ───────────────────────
    udpListenerInit();

    // Servidor web
    server.on("/",              handleRoot);
    setupIdentificationRoutes();
    server.on("/setPWM",        handlePWM);
    server.on("/toggleDriver",  handleToggleDriver);
    server.on("/getAllData",     handleGetAllData);
    server.on("/telemetry",      handleTelemetryPage);
    server.on("/resetEncoders", handleResetEncoders);
    server.on("/udpCmd",        handleUdpCmd);
    server.on("/move",          handleWebMove);
    server.on("/camIP",         handleCamIP);
    server.begin();

    memset(&currentSensorData, 0, sizeof(currentSensorData));
    strcpy(currentSensorData.direction1, "Detenido");
    strcpy(currentSensorData.direction2, "Detenido");
    strcpy(currentSensorData.robotDir,   "Detenido");

    // Tareas FreeRTOS
    // El encoder tiene prioridad sobre el PID para que, al despertar ambos a
    // 20 ms, el controlador consuma primero la medicion más reciente.
    xTaskCreatePinnedToCore(encoderTask, "Encoder", 8192, NULL, 4, &encoderTaskHandle, 0);
    xTaskCreatePinnedToCore(pidTask,     "RST",     8192, NULL, 3, &pidTaskHandle,     0);
    xTaskCreatePinnedToCore(motorTask,   "Motor",   4096, NULL, 2, &motorTaskHandle,   0);
    xTaskCreatePinnedToCore(webServerTask,"Web",   12288, NULL, 1, &webTaskHandle,     1);

    // ── NUEVA TAREA UDP (Core 1, prioridad 1 — junto a web) ───────
    xTaskCreatePinnedToCore(udpTask, "UDP", 4096, NULL, 1, &udpTaskHandle, 1);

    Serial.println("[OK] Sistema listo");
    Serial.println("     Web:  http://192.168.4.1");
    Serial.printf ("     UDP:  puerto %d\n", UDP_LISTEN_PORT);

    vTaskDelete(NULL);
}

void loop() {
    // No se usa — FreeRTOS controla todo
}
