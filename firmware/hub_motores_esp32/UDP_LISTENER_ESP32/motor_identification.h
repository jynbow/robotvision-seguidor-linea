#pragma once

// La captura se realiza en la ESP para no perder el transitorio por la
// latencia de las peticiones HTTP del navegador. Se registra a 200 Hz y la
// RPM se calcula sobre una ventana movil de 20 ms.
constexpr uint32_t IDENT_LOG_SAMPLE_US = 1000;
constexpr uint32_t IDENT_LOG_RPM_WINDOW_US = 10000;
constexpr size_t IDENT_LOG_CAPACITY = 2000;  // 10 segundos a 5 ms.
constexpr uint32_t IDENT_AUTO_WARMUP_MS = 15000;
constexpr uint32_t IDENT_AUTO_BASELINE_MS = 3000;
constexpr uint32_t IDENT_AUTO_STEP_MS = 4000;
constexpr int16_t IDENT_AUTO_PWM_INITIAL = 100;
constexpr int16_t IDENT_AUTO_PWM_FINAL = 110;

struct IdentificationLogSample {
    uint32_t time_us;
    int32_t encoder_count;
    int16_t signed_pwm;
    int16_t reserved;
    float rpm_encoder;
};

IdentificationLogSample identificationLog[IDENT_LOG_CAPACITY];
portMUX_TYPE identificationLogMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool identificationLogActive = false;
volatile bool identificationLogFull = false;
volatile uint8_t identificationLogMotor = 1;
volatile size_t identificationLogCount = 0;
volatile uint32_t identificationLogStartUs = 0;
volatile uint32_t identificationLogGeneration = 0;
TaskHandle_t identificationLogTaskHandle = nullptr;
volatile bool identificationAutoActive = false;
volatile uint8_t identificationAutoPhase = 0;  // 1: espera, 2: PWM100, 3: PWM110.
volatile uint8_t identificationAutoMotor = 1;
volatile int8_t identificationAutoDirection = 1;
volatile uint32_t identificationAutoPhaseStartMs = 0;

// Se incluye al final del firmware principal para reutilizar exactamente la
// misma lectura de encoder, conversion a RPM y salida PWM del robot.
const char identificationPage[] PROGMEM = R"ident(
<!doctype html><html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Control de velocidad de motores</title>
<style>
*{box-sizing:border-box}body{font:16px system-ui;background:#101820;color:#edf4f7;max-width:850px;margin:auto;padding:18px}
button,input,select{font:inherit;padding:10px;margin:4px;border-radius:6px;border:1px solid #526672}button{cursor:pointer}input{width:105px}
section{background:#20313d;padding:16px;margin:14px 0;border-radius:10px}.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}
.value{font-size:1.35rem;color:#5de3ca;font-weight:700}.stop{background:#b92332;color:white}.record{background:#087f5b;color:white}
.download{background:#2457a6;color:white}#error{color:#ffb57c;font-weight:600}small{color:#b9cbd7}a{color:#5de3ca}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(170px,1fr));gap:8px}.metric{background:#172630;padding:10px;border-radius:7px}
</style></head><body>
<h1>Control de velocidad de motores</h1>
<p>Control RST independiente por rueda y pruebas PWM. Levanta las ruedas antes de habilitar el driver.</p>
<p id="config">Conectando...</p>
<div class="row">
 <button onclick="action('enter')">1. Preparar pruebas</button>
 <button onclick="action('enable')">2. Habilitar driver</button>
 <button class="stop" onclick="stopAll()">STOP ambos</button>
 <button onclick="action('exit')">Salir</button>
</div>
<p id="status"></p><p id="error" role="alert"></p>

<section>
 <h2>PWM manual de un motor (lazo abierto)</h2>
 <div class="row">
  <label>Motor <select id="motor" onchange="changeMotor()"><option value="1">Motor 1 - izquierdo</option><option value="2">Motor 2 - derecho</option></select></label>
  <label>Sentido <select id="direction"><option value="1">Adelante</option><option value="-1">Atras</option></select></label>
  <label>Duty <input id="duty" type="number" min="0" max="255" step="1" value="0"></label>
 </div>
 <div class="row">
  <button onclick="apply(-1)">-1</button><button onclick="apply(0)">Aplicar PWM</button><button onclick="apply(1)">+1</button>
  <button class="stop" onclick="motorStop()">Detener motor</button>
 </div>
 <small>Al aplicar PWM se apaga automáticamente el otro motor. Para invertir el sentido, detén primero la rueda y espera a que pare.</small>
</section>

<section>
 <h2>Control RST de velocidad</h2>
 <p>Escribe la referencia independiente de cada rueda. Cada motor se realimenta con la RPM de su encoder.</p>
 <div class="row">
  <label>RPM izquierda M1 <input id="rstRpm1" type="number" min="0" max="3000" step="1" value="180"></label>
  <label>RPM derecha M2 <input id="rstRpm2" type="number" min="0" max="3000" step="1" value="180"></label>
  <label>Sentido <select id="rstDirection"><option value="1">Adelante</option><option value="-1">Atras</option></select></label>
 </div>
 <div class="row">
  <button class="record" onclick="startRST()">Aplicar referencias RPM</button>
  <button class="stop" onclick="stopAll()">Detener ambos</button>
 </div>
 <p id="rstStatus">M1 izquierda: SP 0, RPM 0, PWM 0 | M2 derecha: SP 0, RPM 0, PWM 0</p>
 <small>Valores permitidos: 0 para detener o 50-3000 RPM. RST del diagrama M2 en la izquierda y RST del diagrama M1 en la derecha.</small>
</section>

<section>
 <h2>Medicion actual</h2>
 <div class="grid">
  <div class="metric">PWM con signo<br><span class="value" id="pwm">0</span></div>
  <div class="metric">Duty 0-255<br><span class="value" id="dutyApplied">0</span></div>
  <div class="metric">Duty porcentual<br><span class="value" id="percent">0 %</span></div>
  <div class="metric">RPM encoder<br><span class="value" id="rawRpm">0</span></div>
  <div class="metric">RPM filtrada (solo visual)<br><span class="value" id="filteredRpm">0</span></div>
  <div class="metric">Cuentas encoder<br><span class="value" id="encoder">0</span></div>
 </div>
 <p id="sample"></p>
</section>

<section>
 <h2>Grabacion CSV</h2>
 <div class="row">
  <button class="record" onclick="startRecording()">Iniciar grabacion</button>
  <button class="stop" onclick="stopRecording()">Detener grabacion</button>
  <button class="download" onclick="downloadCsv()">Descargar CSV</button>
  <button onclick="clearRecording()">Borrar datos</button>
 </div>
 <p id="recordStatus">Sin grabar. Muestras: 0</p>
 <small>La ESP captura cada 5 ms y calcula la RPM con una ventana movil de 20 ms. Capacidad: 2000 muestras (10 segundos). Detener la grabacion no detiene el motor; usa Detener motor o STOP ambos.</small>
</section>

<section>
 <h2>Ensayo automatico 100 a 110</h2>
 <p>Aplica PWM 100 durante 15 s. Luego graba 3 s en PWM 100, cambia a PWM 110, graba 4 s y finalmente detiene el motor y la captura.</p>
 <div class="row">
  <button class="record" onclick="startAutomaticTest()">Iniciar ensayo automatico</button>
  <button class="stop" onclick="cancelAutomaticTest()">Cancelar ensayo</button>
 </div>
 <p id="autoStatus">Ensayo automático detenido</p>
</section>

<a href="/">Volver al control</a>
<script>
const $=id=>document.getElementById(id);
let maximum=255,mode=false,driver=false,busy=false;
let recording=false,automatic=false,rstActive=false,recordedMotor=1,recordCount=0,recordCapacity=2000,lastHeartbeat=0;

async function post(values){
 const r=await fetch('/api/identificacion',{method:'POST',body:new URLSearchParams(values),cache:'no-store'});
 if(!r.ok)throw Error(await r.text());
}
async function action(name){
 if(busy)return;busy=true;
 try{await post({action:name});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}finally{busy=false;}
}
async function apply(step){
 if(busy)return;
 const input=Number($('duty').value);
 if(!Number.isInteger(input)||input<0||input>maximum){$('error').textContent='Introduce un entero entre 0 y '+maximum;return;}
 const duty=Math.max(0,Math.min(maximum,input+step));
 $('duty').value=duty;
 const motor=Number($('motor').value);
 const signed=duty*Number($('direction').value);
 busy=true;
 try{await post({action:'set',motor,value:signed});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}finally{busy=false;}
}
async function motorStop(){
 $('duty').value=0;
 const motor=Number($('motor').value);
 try{await post({action:'set',motor,value:0});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}
}
async function startRST(){
 if(busy||automatic)return;
 const rpm1=Number($('rstRpm1').value),rpm2=Number($('rstRpm2').value);
 const valid=v=>Number.isInteger(v)&&v>=0&&v<=3000&&(v===0||v>=50);
 if(!valid(rpm1)||!valid(rpm2)){
  $('error').textContent='Cada referencia debe ser 0 o un entero entre 50 y 3000 RPM';return;
 }
 const direction=Number($('rstDirection').value);
 busy=true;
 try{await post({action:'rst_start',rpm1,rpm2,direction});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}finally{busy=false;}
}
async function stopAll(){
 $('duty').value=0;
 try{await post({action:'stop'});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}
}
async function changeMotor(){
 if(recording||automatic){$('motor').value=recordedMotor;$('error').textContent='Deten la prueba antes de cambiar de motor';return;}
 $('duty').value=0;
 try{await post({action:'stop'});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}
}
$('duty').onkeydown=e=>{if(e.key==='Enter')apply(0);};

async function startAutomaticTest(){
 if(automatic)return;
 if(!mode||!driver){$('error').textContent='Entra al modo identificacion y habilita el driver';return;}
 recordedMotor=Number($('motor').value);
 const direction=Number($('direction').value);
 try{await post({action:'auto_start',motor:recordedMotor,direction});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}
}
async function cancelAutomaticTest(){
 try{await post({action:'auto_cancel'});$('error').textContent='';}
 catch(e){$('error').textContent=e.message;}
}

async function startRecording(){
 if(recording)return;
 if(!mode||!driver){$('error').textContent='Entra al modo identificacion y habilita el driver antes de grabar';return;}
 recordedMotor=Number($('motor').value);
 try{await post({action:'record_start',motor:recordedMotor});recording=true;recordCount=0;$('motor').disabled=true;$('error').textContent='';updateRecordStatus();}
 catch(e){$('error').textContent=e.message;}
}
async function stopRecording(){
 try{await post({action:'record_stop'});recording=false;$('motor').disabled=false;$('error').textContent='';updateRecordStatus();}
 catch(e){$('error').textContent=e.message;}
}
async function clearRecording(){
 if(recording){$('error').textContent='Deten primero la grabacion';return;}
 try{await post({action:'record_clear'});recordCount=0;$('error').textContent='';updateRecordStatus();}
 catch(e){$('error').textContent=e.message;}
}
function updateRecordStatus(){
 const duration=(recordCount*0.005).toFixed(3);
 $('recordStatus').textContent=(recording?'GRABANDO EN LA ESP':'Grabacion detenida')+' | Motor '+recordedMotor+' | Muestras: '+recordCount+'/'+recordCapacity+' | Tiempo: '+duration+' s';
}
function downloadCsv(){
 if(recording){$('error').textContent='Deten primero la grabacion';return;}
 if(!recordCount){$('error').textContent='No hay muestras para descargar';return;}
 window.location='/api/identificacion/csv';$('error').textContent='';
}

async function poll(){
 try{
  const now=Date.now();
  if((mode||rstActive)&&!document.hidden&&now-lastHeartbeat>=300){await post({action:'heartbeat'});lastHeartbeat=now;}
  const r=await fetch('/api/identificacion',{cache:'no-store'});
  if(!r.ok)throw Error('Esperando datos del encoder');
  const d=await r.json();mode=d.mode;driver=d.driver;maximum=d.max;
  recording=d.log_active;automatic=d.auto_active;rstActive=d.rst_active;recordCount=d.log_count;recordCapacity=d.log_capacity;recordedMotor=d.log_motor;
  $('motor').disabled=recording||automatic||rstActive;$('direction').disabled=automatic||rstActive;$('duty').disabled=automatic||rstActive;
  $('rstRpm1').disabled=automatic;$('rstRpm2').disabled=automatic;$('rstDirection').disabled=automatic;
  if(recording||automatic)$('motor').value=recordedMotor;updateRecordStatus();
  const phaseNames={0:'Detenido',1:'Estabilizando en PWM 100',2:'Grabando PWM 100',3:'Grabando PWM 110'};
  $('autoStatus').textContent=(automatic?'ACTIVO: ':'')+(phaseNames[d.auto_phase]||'Desconocido')+(automatic?' | Restante fase: '+(d.auto_remaining_ms/1000).toFixed(1)+' s':'');
  $('duty').max=maximum;
  $('config').textContent=`PWM ${d.bits} bits: 0-${d.max}, ${d.hz} Hz. Encoder: ${d.cpr} cuentas/vuelta; factor RPM ${d.factor}.`;
  $('status').textContent=`Modo: ${rstActive?'RST cerrado':mode?'IDENTIFICACION PWM':'normal'} | Driver: ${driver?'ON':'OFF'} | ${(d.running||rstActive)?'Motores activos':'Detenido'}`;
  $('rstStatus').textContent=`M1 izquierda: SP ${Number(d.sp1).toFixed(1)}, RPM ${Number(d.raw1).toFixed(2)}, PWM ${d.pwm1} | M2 derecha: SP ${Number(d.sp2).toFixed(1)}, RPM ${Number(d.raw2).toFixed(2)}, PWM ${d.pwm2}`;
  const m=Number($('motor').value),pwm=Number(d['pwm'+m]);
  $('pwm').textContent=pwm;$('dutyApplied').textContent=Math.abs(pwm);
  $('percent').textContent=(100*Math.abs(pwm)/maximum).toFixed(2)+' %';
  $('rawRpm').textContent=Number(d['raw'+m]).toFixed(2);
  $('filteredRpm').textContent=Number(d['rpm'+m]).toFixed(2);
  $('encoder').textContent=d['enc'+m];
  $('sample').textContent=`Muestra ESP: ${d.ms} ms; intervalo real de RPM: ${d.dt} ms.`;
 }catch(e){mode=false;driver=false;$('status').textContent='Sin conexion: PWM detenido por timeout';$('error').textContent=e.message;}
 setTimeout(poll,100);
}
function leave(){navigator.sendBeacon('/api/identificacion',new URLSearchParams({action:'stop'}));}
addEventListener('pagehide',leave);document.addEventListener('visibilitychange',()=>{if(document.hidden)leave();});
updateRecordStatus();poll();
</script></body></html>
)ident";

bool identificationInteger(const String& text, int low, int high, int& value) {
    if (!text.length()) return false;
    char* end = nullptr;
    long parsed = strtol(text.c_str(), &end, 10);
    if (end == text.c_str() || *end != '\0' || parsed < low || parsed > high)
        return false;
    value = (int)parsed;
    return true;
}

void identificationLoggerTask(void*) {
    uint32_t generationSeen = 0;
    long countHistory[5] = {};
    uint32_t timeHistory[5] = {};
    uint8_t writeIndex = 0;
    uint8_t historyCount = 0;
    TickType_t lastWake = xTaskGetTickCount();

    while (true) {
        const uint32_t nowMs = millis();
        bool startAutomaticLog = false;
        bool finishAutomaticLog = false;

        // Secuencia temporal ejecutada localmente: no depende del retardo WiFi.
        portENTER_CRITICAL(&controlMux);
        if (identificationAutoActive) {
            const bool connectionAlive =
                (uint32_t)(nowMs - identificationHeartbeatMs) <=
                IDENTIFICATION_TIMEOUT_MS;
            const bool safe = identificationMode &&
                              digitalRead(DRIVER_ENABLE_PIN) && connectionAlive;
            const uint32_t elapsed = nowMs - identificationAutoPhaseStartMs;
            const uint8_t motorIndex = identificationAutoMotor - 1;

            if (!safe) {
                controlMotorOptimized(0,0);
                controlMotorOptimized(1,0);
                identificationRunning = false;
                identificationAutoActive = false;
                identificationAutoPhase = 0;
                finishAutomaticLog = true;
            } else if (identificationAutoPhase == 1 &&
                       elapsed >= IDENT_AUTO_WARMUP_MS) {
                identificationAutoPhase = 2;
                identificationAutoPhaseStartMs = nowMs;
                startAutomaticLog = true;
            } else if (identificationAutoPhase == 2 &&
                       elapsed >= IDENT_AUTO_BASELINE_MS) {
                controlMotorOptimized(
                    motorIndex,
                    identificationAutoDirection * IDENT_AUTO_PWM_FINAL);
                identificationAutoPhase = 3;
                identificationAutoPhaseStartMs = nowMs;
            } else if (identificationAutoPhase == 3 &&
                       elapsed >= IDENT_AUTO_STEP_MS) {
                controlMotorOptimized(motorIndex,0);
                identificationRunning = false;
                identificationAutoActive = false;
                identificationAutoPhase = 0;
                finishAutomaticLog = true;
            }
        }
        portEXIT_CRITICAL(&controlMux);

        if (startAutomaticLog || finishAutomaticLog) {
            portENTER_CRITICAL(&identificationLogMux);
            if (startAutomaticLog) {
                identificationLogMotor = identificationAutoMotor;
                identificationLogCount = 0;
                identificationLogFull = false;
                identificationLogStartUs = micros();
                identificationLogGeneration = identificationLogGeneration + 1;   // volatile: sin ++
                identificationLogActive = true;
            }
            if (finishAutomaticLog) identificationLogActive = false;
            portEXIT_CRITICAL(&identificationLogMux);
        }

        bool active;
        uint8_t motor;
        uint32_t startUs;
        uint32_t generation;
        portENTER_CRITICAL(&identificationLogMux);
        active = identificationLogActive;
        motor = identificationLogMotor;
        startUs = identificationLogStartUs;
        generation = identificationLogGeneration;
        portEXIT_CRITICAL(&identificationLogMux);

        if (generation != generationSeen) {
            generationSeen = generation;
            writeIndex = 0;
            historyCount = 0;
        }

        if (active) {
            long encoderCount;
            portENTER_CRITICAL(&encoderMux);
            encoderCount = motor == 1 ? encoderCount1 : encoderCount2;
            portEXIT_CRITICAL(&encoderMux);

            int16_t pwm;
            portENTER_CRITICAL(&controlMux);
            pwm = motor == 1 ? current_pwm1 : current_pwm2;
            portEXIT_CRITICAL(&controlMux);

            const uint32_t nowUs = micros();
            float measuredRpm = 0.0f;
            if (historyCount >= 4) {
                const uint8_t oldIndex = (writeIndex + 5 - 4) % 5;
                const uint32_t dtUs = nowUs - timeHistory[oldIndex];
                const long delta = encoderCount - countHistory[oldIndex];
                if (dtUs > 0 && config.pulsosPorRevolucion > 0) {
                    measuredRpm = delta * 60000000.0f /
                        (config.pulsosPorRevolucion * static_cast<float>(dtUs));
                    measuredRpm *= config.factorCorreccionRPM;
                }
            }
            countHistory[writeIndex] = encoderCount;
            timeHistory[writeIndex] = nowUs;
            writeIndex = (writeIndex + 1) % 5;
            if (historyCount < 5) ++historyCount;

            portENTER_CRITICAL(&identificationLogMux);
            if (identificationLogActive) {
                const size_t index = identificationLogCount;
                if (index < IDENT_LOG_CAPACITY) {
                    identificationLog[index] = {
                        nowUs - startUs,
                        static_cast<int32_t>(encoderCount),
                        pwm,
                        0,
                        measuredRpm
                    };
                    identificationLogCount = index + 1;
                }
                if (identificationLogCount >= IDENT_LOG_CAPACITY) {
                    identificationLogActive = false;
                    identificationLogFull = true;
                }
            }
            portEXIT_CRITICAL(&identificationLogMux);
        }

        vTaskDelayUntil(&lastWake,
                        pdMS_TO_TICKS(IDENT_LOG_SAMPLE_US / 1000));
    }
}

void handleIdentificationData() {
    SensorData sample{};
    if (xQueuePeek(sensorDataQueue, &sample, 0) != pdPASS) {
        server.send(503,"text/plain","Esperando encoder"); return;
    }
    portENTER_CRITICAL(&controlMux);
    bool mode = identificationMode, running = identificationRunning;
    bool rstActive = speedCommandActive;
    bool autoActive = identificationAutoActive;
    uint8_t autoPhase = identificationAutoPhase;
    uint32_t autoElapsed = millis() - identificationAutoPhaseStartMs;
    portEXIT_CRITICAL(&controlMux);
    uint32_t autoDuration = autoPhase == 1 ? IDENT_AUTO_WARMUP_MS :
                            autoPhase == 2 ? IDENT_AUTO_BASELINE_MS :
                            autoPhase == 3 ? IDENT_AUTO_STEP_MS : 0;
    uint32_t autoRemaining = autoActive && autoElapsed < autoDuration ?
                             autoDuration - autoElapsed : 0;
    bool logActive, logFull;
    uint8_t logMotor;
    size_t logCount;
    portENTER_CRITICAL(&identificationLogMux);
    logActive = identificationLogActive;
    logFull = identificationLogFull;
    logMotor = identificationLogMotor;
    logCount = identificationLogCount;
    portEXIT_CRITICAL(&identificationLogMux);

    char data[768];
    snprintf(data,sizeof(data),
        "{\"mode\":%s,\"running\":%s,\"driver\":%s,\"bits\":%d,\"max\":%d,\"hz\":%d,"
        "\"cpr\":%d,\"factor\":%.5f,\"ms\":%lu,\"dt\":%lu,"
        "\"pwm1\":%d,\"pwm2\":%d,\"raw1\":%.3f,\"raw2\":%.3f,"
        "\"rst_active\":%s,\"sp1\":%.3f,\"sp2\":%.3f,"
        "\"rpm1\":%.3f,\"rpm2\":%.3f,\"enc1\":%ld,\"enc2\":%ld,"
        "\"log_active\":%s,\"log_full\":%s,\"log_motor\":%u,"
        "\"log_count\":%u,\"log_capacity\":%u,"
        "\"auto_active\":%s,\"auto_phase\":%u,\"auto_remaining_ms\":%lu}",
        mode?"true":"false",running?"true":"false",
        digitalRead(DRIVER_ENABLE_PIN)?"true":"false",
        PWM_RESOLUTION,PWM_MAX_DUTY,PWM_FREQUENCY,config.pulsosPorRevolucion,
        config.factorCorreccionRPM,(unsigned long)sample.timestamp,
        (unsigned long)sample.interval_ms,sample.actual_pwm1,sample.actual_pwm2,
        sample.raw_rpm1,sample.raw_rpm2,rstActive?"true":"false",
        sample.setpoint_rpm1,sample.setpoint_rpm2,
        sample.rpm1,sample.rpm2,sample.encoder1,sample.encoder2,
        logActive?"true":"false",logFull?"true":"false",logMotor,
        static_cast<unsigned>(logCount),static_cast<unsigned>(IDENT_LOG_CAPACITY),
        autoActive?"true":"false",autoPhase,(unsigned long)autoRemaining);
    server.sendHeader("Cache-Control","no-store");
    server.send(200,"application/json",data);
}

void handleIdentificationCommand() {
    const String action = server.arg("action");
    if (action == "heartbeat") {
        const uint32_t now = millis();
        portENTER_CRITICAL(&controlMux);
        identificationHeartbeatMs = now;
        if (speedCommandActive && webManualActive) {
            lastSpeedCommandMs = now;
            webManualUntilMs = now + IDENTIFICATION_TIMEOUT_MS;
        }
        portEXIT_CRITICAL(&controlMux);
        server.send(200,"text/plain","OK"); return;
    }
    if (action == "stop") {
        portENTER_CRITICAL(&controlMux);
        identificationAutoActive=false; identificationAutoPhase=0;
        portEXIT_CRITICAL(&controlMux);
        portENTER_CRITICAL(&identificationLogMux);
        identificationLogActive=false;
        portEXIT_CRITICAL(&identificationLogMux);
        disableSpeedControl(true);
        server.send(200,"text/plain","STOP"); return;
    }
    if (action == "enter" || action == "exit") {
        portENTER_CRITICAL(&controlMux);
        identificationMode = true;
        portEXIT_CRITICAL(&controlMux);
        disableSpeedControl(false);
        if (action == "exit") {
            digitalWrite(DRIVER_ENABLE_PIN,LOW);
            portENTER_CRITICAL(&identificationLogMux);
            identificationLogActive = false;
            portEXIT_CRITICAL(&identificationLogMux);
            portENTER_CRITICAL(&controlMux);
            identificationMode = false;
            identificationAutoActive = false;
            identificationAutoPhase = 0;
            portEXIT_CRITICAL(&controlMux);
        }
        server.send(200,"text/plain","OK"); return;
    }
    if (action == "rst_start") {
        int rpmLeft=0,rpmRight=0,rstDirection=0;
        const bool parsed =
            identificationInteger(server.arg("rpm1"),0,(int)MAX_USER_RPM,rpmLeft) &&
            identificationInteger(server.arg("rpm2"),0,(int)MAX_USER_RPM,rpmRight) &&
            identificationInteger(server.arg("direction"),-1,1,rstDirection) &&
            rstDirection != 0;
        const bool validRanges =
            (rpmLeft == 0 || rpmLeft >= (int)MIN_CONTROL_RPM) &&
            (rpmRight == 0 || rpmRight >= (int)MIN_CONTROL_RPM);
        if (!parsed || !validRanges) {
            server.send(400,"text/plain","Cada RPM debe ser 0 o estar entre 50 y 3000"); return;
        }
        if (!digitalRead(DRIVER_ENABLE_PIN)) {
            server.send(409,"text/plain","Habilita primero el driver"); return;
        }
        portENTER_CRITICAL(&controlMux);
        const bool fault = pidController1.fault || pidController2.fault;
        const float requestedLeft = rstDirection * (float)rpmLeft;
        const float requestedRight = rstDirection * (float)rpmRight;
        const bool reversing = speedCommandActive &&
            (pidController1.setpoint * requestedLeft < 0.0f ||
             pidController2.setpoint * requestedRight < 0.0f);
        if (!reversing) {
            identificationMode = false;
            identificationRunning = false;
            identificationAutoActive = false;
            identificationAutoPhase = 0;
        }
        portEXIT_CRITICAL(&controlMux);
        if (reversing) {
            server.send(409,"text/plain","Deten ambos motores antes de invertir el sentido"); return;
        }
        if (fault) {
            disableSpeedControl(false);
            server.send(409,"text/plain","Pulsa STOP para liberar la falla RST"); return;
        }
        portENTER_CRITICAL(&identificationLogMux);
        identificationLogActive = false;
        portEXIT_CRITICAL(&identificationLogMux);

        disableSpeedControl(false);
        if (rpmLeft == 0 && rpmRight == 0) {
            server.send(200,"text/plain","RST detenido"); return;
        }
        setSpeedReferences(requestedLeft,requestedRight);
        portENTER_CRITICAL(&controlMux);
        const bool started = speedCommandActive;
        if (started) {
            const uint32_t now = millis();
            webManualActive = true;
            lastSpeedCommandMs = now;
            webManualUntilMs = now + IDENTIFICATION_TIMEOUT_MS;
        }
        portEXIT_CRITICAL(&controlMux);
        server.send(started?200:409,"text/plain",started?"RST activo":"No se pudo activar RST");
        return;
    }
    int motor=0,value=0,direction=0,pairPwm1=0,pairPwm2=0;
    if (action == "pair_start" &&
        (!identificationInteger(server.arg("pwm1"),0,PWM_MAX_DUTY,pairPwm1) ||
         !identificationInteger(server.arg("pwm2"),0,PWM_MAX_DUTY,pairPwm2) ||
         !identificationInteger(server.arg("direction"),-1,1,direction) ||
         direction == 0)) {
        server.send(400,"text/plain","Duty o sentido invalido"); return;
    }
    if ((action == "set" || action == "record_start" || action == "auto_start") &&
        (!identificationInteger(server.arg("motor"),1,2,motor) ||
         (action == "set" &&
          !identificationInteger(server.arg("value"),-PWM_MAX_DUTY,PWM_MAX_DUTY,value)) ||
         (action == "auto_start" &&
          (!identificationInteger(server.arg("direction"),-1,1,direction) || direction==0)))) {
        server.send(400,"text/plain","Motor o duty invalido"); return;
    }
    int status=200; const char* message="OK";
    portENTER_CRITICAL(&controlMux);
    if (!identificationMode) {status=409; message="Entra primero al modo identificacion";}
    else if (action == "enable") {
        if (identificationAutoActive) {status=409;message="Cancela primero el ensayo automatico";}
        else {
            controlMotorOptimized(0,0); controlMotorOptimized(1,0);
            identificationRunning=false;
            digitalWrite(DRIVER_ENABLE_PIN,HIGH);
        }
    } else if (action == "pair_start") {
        const int signedPwm1 = direction * pairPwm1;
        const int signedPwm2 = direction * pairPwm2;
        if (!digitalRead(DRIVER_ENABLE_PIN)) {status=409;message="Habilita primero el driver";}
        else if (identificationAutoActive) {status=409;message="Cancela primero el ensayo automatico";}
        else if (pidController1.fault || pidController2.fault) {status=409;message="Pulsa STOP para liberar la falla";}
        else if (current_pwm1*signedPwm1<0 || current_pwm2*signedPwm2<0) {
            status=409;message="Deten ambos motores antes de invertir el sentido";
        } else {
            controlBothMotorsOptimized(signedPwm1,signedPwm2);
            identificationRunning=(signedPwm1!=0 || signedPwm2!=0);
            identificationHeartbeatMs=millis();
        }
    } else if (action == "record_start") {
        if (!digitalRead(DRIVER_ENABLE_PIN)) {status=409;message="Habilita primero el driver";}
        else if (identificationAutoActive) {status=409;message="Ya hay un ensayo automatico activo";}
        else {
            portENTER_CRITICAL(&identificationLogMux);
            identificationLogMotor = static_cast<uint8_t>(motor);
            identificationLogCount = 0;
            identificationLogFull = false;
            identificationLogStartUs = micros();
            identificationLogGeneration = identificationLogGeneration + 1;   // volatile: sin ++
            identificationLogActive = true;
            portEXIT_CRITICAL(&identificationLogMux);
        }
    } else if (action == "auto_start") {
        if (!digitalRead(DRIVER_ENABLE_PIN)) {status=409;message="Habilita primero el driver";}
        else if (pidController1.fault || pidController2.fault) {status=409;message="Pulsa STOP para liberar la falla";}
        else if (identificationAutoActive) {status=409;message="Ya hay un ensayo automatico activo";}
        else {
            controlMotorOptimized(0,0);
            controlMotorOptimized(1,0);
            controlMotorOptimized(motor-1,direction*IDENT_AUTO_PWM_INITIAL);
            identificationRunning=true;
            identificationHeartbeatMs=millis();
            identificationAutoMotor=static_cast<uint8_t>(motor);
            identificationAutoDirection=static_cast<int8_t>(direction);
            identificationAutoPhase=1;
            identificationAutoPhaseStartMs=millis();
            identificationAutoActive=true;
            portENTER_CRITICAL(&identificationLogMux);
            identificationLogActive=false;
            identificationLogFull=false;
            identificationLogCount=0;
            identificationLogMotor=static_cast<uint8_t>(motor);
            portEXIT_CRITICAL(&identificationLogMux);
        }
    } else if (action == "auto_cancel") {
        identificationAutoActive=false;
        identificationAutoPhase=0;
        identificationRunning=false;
        controlMotorOptimized(0,0);
        controlMotorOptimized(1,0);
        portENTER_CRITICAL(&identificationLogMux);
        identificationLogActive=false;
        portEXIT_CRITICAL(&identificationLogMux);
    } else if (action == "record_stop") {
        if (identificationAutoActive) {status=409;message="Usa Cancelar ensayo";}
        else {
            portENTER_CRITICAL(&identificationLogMux);
            identificationLogActive = false;
            portEXIT_CRITICAL(&identificationLogMux);
        }
    } else if (action == "record_clear") {
        if (identificationAutoActive) {status=409;message="Usa Cancelar ensayo";}
        else {
            portENTER_CRITICAL(&identificationLogMux);
            if (identificationLogActive) {status=409;message="Deten primero la grabacion";}
            else {identificationLogCount=0;identificationLogFull=false;}
            portEXIT_CRITICAL(&identificationLogMux);
        }
    } else if (action == "set") {
        const int previous = motor==1 ? current_pwm1 : current_pwm2;
        if (!digitalRead(DRIVER_ENABLE_PIN)) {status=409;message="Habilita primero el driver";}
        else if (identificationAutoActive) {status=409;message="Cancela primero el ensayo automatico";}
        else if (pidController1.fault || pidController2.fault) {status=409;message="Pulsa STOP para liberar la falla";}
        else if (previous*value<0) {status=409;message="Deten el motor antes de invertir el sentido";}
        else {
            // Identificacion individual: antes de mover el seleccionado se
            // fuerza el otro motor a duty cero.
            controlMotorOptimized(motor==1 ? 1 : 0,0);
            controlMotorOptimized(motor-1,value);
            identificationRunning=(current_pwm1!=0 || current_pwm2!=0);
            identificationHeartbeatMs=millis();
        }
    } else {status=400;message="Accion invalida";}
    portEXIT_CRITICAL(&controlMux);
    server.send(status,"text/plain",message);
}

void handleIdentificationCsv() {
    bool active;
    size_t count;
    uint8_t motor;
    portENTER_CRITICAL(&identificationLogMux);
    active = identificationLogActive;
    count = identificationLogCount;
    motor = identificationLogMotor;
    portEXIT_CRITICAL(&identificationLogMux);

    if (active) {
        server.send(409,"text/plain","Deten primero la grabacion"); return;
    }
    if (count == 0) {
        server.send(404,"text/plain","No hay muestras"); return;
    }

    const String filename = "motor_" + String(motor) + "_identificacion.csv";
    server.sendHeader("Content-Disposition","attachment; filename=\"" + filename + "\"");
    server.sendHeader("Cache-Control","no-store");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200,"text/csv; charset=utf-8","");
    server.sendContent("tiempo_ms,motor,sentido,duty_0_255,pwm_con_signo,rpm_encoder,cuentas_encoder,periodo_muestreo_ms\r\n");

    String chunk;
    chunk.reserve(1024);
    char line[160];
    for (size_t i = 0; i < count; ++i) {
        const IdentificationLogSample& s = identificationLog[i];
        const char* direction = s.signed_pwm > 0 ? "adelante" :
                                s.signed_pwm < 0 ? "atras" : "detenido";
        snprintf(line,sizeof(line),"%.3f,%u,%s,%u,%d,%.3f,%ld,%.3f\r\n",
                 s.time_us / 1000.0f,motor,direction,
                 static_cast<unsigned>(abs(s.signed_pwm)),s.signed_pwm,
                 s.rpm_encoder,static_cast<long>(s.encoder_count),
                 IDENT_LOG_SAMPLE_US / 1000.0f);
        chunk += line;
        if (chunk.length() >= 900) {
            server.sendContent(chunk);
            chunk = "";
        }
    }
    if (chunk.length()) server.sendContent(chunk);
    server.sendContent("");
}

void setupIdentificationRoutes() {
    server.on("/identificacion",HTTP_GET,[](){
        server.sendHeader("Cache-Control","no-store");
        server.send_P(200,"text/html; charset=utf-8",identificationPage);
    });
    server.on("/api/identificacion",HTTP_GET,handleIdentificationData);
    server.on("/api/identificacion",HTTP_POST,handleIdentificationCommand);
    server.on("/api/identificacion/csv",HTTP_GET,handleIdentificationCsv);
    if (!identificationLogTaskHandle) {
        xTaskCreatePinnedToCore(identificationLoggerTask,"IdentLog",3072,nullptr,
                                2,&identificationLogTaskHandle,1);
    }
}
