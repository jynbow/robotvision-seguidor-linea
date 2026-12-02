// =============================================================================
// main.cpp — Servidor HTTP + WebSocket embebido + HTML de interfaz
//
// DEPENDENCIAS (header-only, colocar en /include):
//   - crow_all.h      → https://github.com/CrowCpp/Crow/releases (crow_all.h)
//   - asio.hpp + ...  → https://think-async.com/Asio/ (standalone, sin Boost)
//
// El HTML/CSS/JS completo está embebido como string literal (R"html(...)html")
// para que el ejecutable sea totalmente autónomo.
// =============================================================================

// Crow con Asio standalone (ASIO_STANDALONE viene del CMake)
#include "crow_all.h"

#include "config.h"
#include "vision.h"
#include "udp_controller.h"
#include "controladores/coordinador_posicion.h"   // leyes 0-3 + feedforward
#include "controladores/ley_lqr_pose.h"         // ley 4
#include "two_vector.h"
#include "pc_speed_loop.h"
#include "controller_params.h"
#include "motor_telemetry.h"
#include "run_options.h"
#include "image_study_page.h"
#include "video_analysis_page.h"
#include <codecvt>
#include <locale>

#include <iostream>
#include <set>
#include <mutex>
#include <thread>
#include <chrono>
#include <atomic>
#include <string>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <limits>

// =============================================================================
// HTML / CSS / JS  —  Interfaz completa embebida
// Estética: industrial/futurista oscuro, fuentes técnicas, grid asimétrico
// =============================================================================

static const char* HTML_PAGE = R"html(
<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ROBOT VISION — Control Center</title>
<link href="https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Orbitron:wght@400;700;900&display=swap" rel="stylesheet">
<style>
  /* ── Variables ── */
  :root {
    --bg:       #080c10;
    --surface:  #0d1117;
    --panel:    #111820;
    --border:   #1e3a5f;
    --accent:   #00d4ff;
    --accent2:  #ff6b35;
    --green:    #00ff88;
    --warn:     #ffcc00;
    --red:      #ff3355;
    --text:     #c8d8e8;
    --dim:      #4a6a8a;
    --font-mono: 'Share Tech Mono', monospace;
    --font-head: 'Orbitron', monospace;
  }

  * { margin: 0; padding: 0; box-sizing: border-box; }

  body {
    background: var(--bg);
    color: var(--text);
    font-family: var(--font-mono);
    height: 100vh;
    overflow: hidden;
  }

  /* ── Fondo animado con grid ── */
  body::before {
    content: '';
    position: fixed; inset: 0; z-index: 0;
    background-image:
      linear-gradient(var(--border) 1px, transparent 1px),
      linear-gradient(90deg, var(--border) 1px, transparent 1px);
    background-size: 40px 40px;
    opacity: 0.15;
    pointer-events: none;
  }

  .app {
    position: relative; z-index: 1;
    width: 100%; max-width: 1600px; height: 100vh;
    padding: 8px; margin: 0 auto;
    display: flex; flex-direction: column; overflow: hidden;
  }

  /* ── Header ── */
  header {
    display: flex;
    align-items: center;
    justify-content: space-between;
    padding: 7px 14px;
    background: var(--surface);
    border: 1px solid var(--border);
    border-left: 4px solid var(--accent);
    margin-bottom: 6px;
    clip-path: polygon(0 0, calc(100% - 20px) 0, 100% 20px, 100% 100%, 0 100%);
  }

  header h1 {
    font-family: var(--font-head);
    font-size: 1.05rem;
    font-weight: 900;
    letter-spacing: 0.2em;
    color: var(--accent);
    text-shadow: 0 0 20px rgba(0,212,255,0.5);
  }

  .status-bar {
    display: flex;
    gap: 14px;
    font-size: 0.75rem;
  }

  .status-item {
    display: flex;
    align-items: center;
    gap: 6px;
  }

  .dot {
    width: 8px; height: 8px;
    border-radius: 50%;
    background: var(--dim);
    transition: all 0.3s;
  }
  .dot.on  { background: var(--green); box-shadow: 0 0 8px var(--green); }
  .dot.warn { background: var(--warn); box-shadow: 0 0 8px var(--warn); }

  /* ── Layout principal ── */
  .main-grid {
    display: grid;
    grid-template-columns: minmax(0, 1fr) minmax(0, 1fr) 350px;
    grid-template-rows: minmax(230px, 1fr) 275px;
    gap: 8px;
    flex: 1;
    min-height: 0;
  }

  /* ── Paneles genéricos ── */
  .panel {
    background: var(--panel);
    border: 1px solid var(--border);
    padding: 8px;
    position: relative;
    overflow: hidden;
  }

  .panel::before {
    content: '';
    position: absolute;
    top: 0; left: 0; right: 0;
    height: 2px;
    background: linear-gradient(90deg, transparent, var(--accent), transparent);
    opacity: 0.6;
  }

  .panel-title {
    font-family: var(--font-head);
    font-size: 0.65rem;
    letter-spacing: 0.15em;
    color: var(--dim);
    margin-bottom: 4px;
    text-transform: uppercase;
  }

  /* ── Video feeds ── */
  .video-panel {
    grid-column: span 1;
    display: flex;
    flex-direction: column;
    min-width: 0;
    min-height: 0;
  }

  .video-wrapper {
    position: relative;
    width: 100%;
    background: #000;
    border: 1px solid var(--border);
    min-height: 0;
    flex: 1;
    display: flex;
    align-items: center;
    justify-content: center;
  }

  .video-wrapper img {
    width: 100%;
    height: 100%;
    object-fit: contain;
    display: block;
  }

  .video-label {
    position: absolute;
    top: 8px; left: 8px;
    background: rgba(0,0,0,0.7);
    color: var(--accent);
    font-size: 0.65rem;
    padding: 2px 8px;
    border: 1px solid var(--accent);
    letter-spacing: 0.1em;
  }

  .no-signal {
    color: var(--dim);
    font-size: 0.8rem;
    letter-spacing: 0.1em;
    text-align: center;
    padding: 40px;
  }

  .scanline {
    position: absolute;
    inset: 0;
    background: repeating-linear-gradient(
      0deg,
      transparent,
      transparent 2px,
      rgba(0,0,0,0.15) 2px,
      rgba(0,0,0,0.15) 4px
    );
    pointer-events: none;
  }

  /* ── Panel de datos ── */
  .data-panel {
    grid-column: 3; grid-row: 1 / 3;
    overflow-y: auto;
    min-height: 0;
    scrollbar-width: thin;
    scrollbar-color: var(--border) transparent;
  }

  /* ── Métricas ── */
  .metric {
    display: flex;
    justify-content: space-between;
    align-items: baseline;
    padding: 3px 0;
    border-bottom: 1px solid rgba(30,58,95,0.5);
  }

  .metric:last-child { border-bottom: none; }

  .metric-label {
    font-size: 0.58rem;
    color: var(--dim);
    letter-spacing: 0.08em;
  }

  .metric-value {
    font-size: 0.80rem;
    font-weight: bold;
    color: var(--accent);
    text-shadow: 0 0 10px rgba(0,212,255,0.3);
    font-family: var(--font-head);
  }

  .metric-value.warn    { color: var(--warn);  text-shadow: 0 0 10px rgba(255,204,0,0.3); }
  .metric-value.danger  { color: var(--red);   text-shadow: 0 0 10px rgba(255,51,85,0.3); }
  .metric-value.ok      { color: var(--green); text-shadow: 0 0 10px rgba(0,255,136,0.3); }

  /* ── Ecuación de línea ── */
  .equation-box {
    background: rgba(0,212,255,0.05);
    border: 1px solid rgba(0,212,255,0.2);
    padding: 5px;
    margin: 4px 0;
    font-size: 0.75rem;
    text-align: center;
    letter-spacing: 0.05em;
    color: var(--green);
    font-family: var(--font-head);
  }

  /* ── Control de teclado ── */
  .keyboard-panel {
    grid-column: 1 / 3;
    min-height: 0;
    overflow: hidden;
  }

  .key-grid {
    display: grid;
    grid-template-columns: repeat(3, 52px);
    grid-template-rows: repeat(2, 52px);
    gap: 6px;
    justify-content: center;
    margin: 5px 0;
  }

  .key-btn {
    width: 52px; height: 52px;
    background: var(--surface);
    border: 1px solid var(--border);
    color: var(--dim);
    font-family: var(--font-head);
    font-size: 0.8rem;
    cursor: pointer;
    transition: all 0.1s;
    display: flex;
    align-items: center;
    justify-content: center;
    clip-path: polygon(0 0, calc(100%-6px) 0, 100% 6px, 100% 100%, 0 100%);
  }

  .key-btn:hover { border-color: var(--accent); color: var(--accent); }

  .key-btn.active {
    background: rgba(0,212,255,0.15);
    border-color: var(--accent);
    color: var(--accent);
    box-shadow: 0 0 15px rgba(0,212,255,0.3), inset 0 0 10px rgba(0,212,255,0.1);
  }

  .key-btn.stop-btn {
    grid-column: 2; grid-row: 2;
  }
  .key-btn.fwd-btn  { grid-column: 2; grid-row: 1; }
  .key-btn.bwd-btn  { grid-column: 2; grid-row: 2; display: none; } /* hidden, stop covers */
  .key-btn.left-btn { grid-column: 1; grid-row: 1; }
  .key-btn.right-btn{ grid-column: 3; grid-row: 1; }

  .key-hint {
    font-size: 0.65rem;
    color: var(--dim);
    text-align: center;
    letter-spacing: 0.1em;
    margin-top: 6px;
  }

  /* ── Dirección actual ── */
  .direction-display {
    text-align: center;
    font-family: var(--font-head);
    font-size: 1.05rem;
    letter-spacing: 0.2em;
    padding: 6px;
    border: 1px solid var(--border);
    background: var(--surface);
    margin: 5px 0;
    color: var(--warn);
    text-shadow: 0 0 15px rgba(255,204,0,0.4);
    transition: all 0.2s;
  }

  .vision-test-btn {
    width: 100%; margin-top: 5px; padding: 8px;
    border: 1px solid var(--warn); background: transparent;
    color: var(--warn); font-family: var(--font-head);
    letter-spacing: 0.08em; cursor: pointer;
  }
  .vision-test-btn.active {
    border-color: var(--green); background: rgba(0,255,136,0.10);
    color: var(--green); box-shadow: 0 0 14px rgba(0,255,136,0.18);
  }
  .safety-note { margin-top:3px; color:var(--dim); font-size:0.56rem; line-height:1.15; }

  /* ── Sliders de visión ── */
  .slider-row {
    display: flex;
    align-items: center;
    gap: 6px;
    padding: 2px 0;
  }

  .slider-row label {
    font-size: 0.56rem;
    color: var(--dim);
    width: 98px;
    flex-shrink: 0;
    letter-spacing: 0.05em;
  }

  input[type=range] {
    flex: 1;
    -webkit-appearance: none;
    height: 4px;
    background: var(--border);
    border-radius: 2px;
    outline: none;
  }

  input[type=range]::-webkit-slider-thumb {
    -webkit-appearance: none;
    width: 14px; height: 14px;
    border-radius: 2px;
    background: var(--accent);
    cursor: pointer;
    box-shadow: 0 0 6px var(--accent);
  }

  input.position-input {
    flex: 1;
    min-width: 0;
    padding: 3px 6px;
    color: var(--accent);
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 3px;
    font-family: var(--font-head);
    outline: none;
  }
  input.position-input:focus { border-color: var(--accent); }
  select.controller-select {
    flex: 1;
    min-width: 0;
    padding: 3px 6px;
    color: var(--accent);
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: 3px;
    font-family: var(--font-head);
    outline: none;
  }
  select.controller-select:disabled { opacity: 0.5; }
  .position-value { width: 58px; }

  .slider-val {
    font-size: 0.75rem;
    color: var(--accent);
    width: 30px;
    text-align: right;
    font-family: var(--font-head);
  }

  /* ── Barra de ángulo ── */
  .angle-bar-wrap {
    position: relative;
    height: 14px;
    background: var(--surface);
    border: 1px solid var(--border);
    margin: 3px 0;
    overflow: hidden;
  }

  .angle-bar-center {
    position: absolute;
    left: 50%; top: 0; bottom: 0;
    width: 2px;
    background: var(--dim);
    transform: translateX(-50%);
  }

  .angle-bar-indicator {
    position: absolute;
    top: 4px; bottom: 4px;
    width: 6px;
    background: var(--accent2);
    border-radius: 2px;
    left: 50%;
    transform: translateX(-50%);
    transition: left 0.1s;
    box-shadow: 0 0 8px var(--accent2);
  }

  /* ── Log de comandos ── */
  .log-box {
    height: 52px;
    overflow-y: auto;
    background: var(--surface);
    border: 1px solid var(--border);
    padding: 4px;
    font-size: 0.65rem;
    color: var(--dim);
    scrollbar-width: thin;
    scrollbar-color: var(--border) transparent;
  }
  .diag-modal { position:fixed; inset:0; z-index:1000; display:none;
    align-items:center; justify-content:center; background:rgba(0,0,0,.78); }
  .diag-modal.open { display:flex; }
  .diag-window { width:min(1100px,94vw); height:min(760px,92vh);
    background:var(--panel); border:1px solid var(--accent); padding:12px;
    display:flex; flex-direction:column; gap:8px; box-shadow:0 0 28px rgba(0,212,255,.22); }
  .diag-actions { display:flex; gap:7px; flex-wrap:wrap; }
  .diag-text { flex:1; width:100%; resize:none; box-sizing:border-box;
    background:#03080d; color:var(--green); border:1px solid var(--border);
    font:0.72rem/1.35 Consolas,monospace; padding:8px; }
  .diag-status { color:var(--warn); font-size:.66rem; min-height:1.2em; }
  .live-window { width:min(1500px,97vw); height:min(900px,95vh);
    background:var(--panel); border:1px solid var(--accent); padding:10px;
    display:flex; flex-direction:column; gap:6px; box-shadow:0 0 28px rgba(0,212,255,.22); }
  .live-toolbar { display:flex; align-items:center; gap:8px; flex-wrap:wrap; }
  .live-status { color:var(--green); font-size:.68rem; margin-left:auto; }
  .live-grid { flex:1; min-height:0; display:grid; grid-template-rows:repeat(6,minmax(72px,1fr)); gap:5px; }
  .live-chart { min-height:0; position:relative; border:1px solid var(--border); background:#03080d; }
  .live-chart canvas { width:100%; height:100%; display:block; }
  .live-legend { position:absolute; left:7px; top:4px; z-index:2; padding:2px 5px;
    background:rgba(3,8,13,.82); font:0.61rem Consolas,monospace; color:#d7e4eb; pointer-events:none; }
  .live-legend span { margin-right:10px; white-space:nowrap; }

  .log-entry { line-height: 1.6; }

  .study-link {
    flex: 0 0 auto;
    padding: 4px 8px;
    margin-bottom: 6px;
    border: 1px solid var(--accent);
    font-size: 0.64rem;
    line-height: 1.2;
  }
  .study-link a { color: var(--accent); font-size: 0.75rem; }
  .log-entry.cmd   { color: var(--accent); }
  .log-entry.err   { color: var(--red); }
  .log-entry.info  { color: var(--green); }

  /* ── FPS badge ── */
  .fps-badge {
    position: absolute;
    bottom: 8px; right: 8px;
    background: rgba(0,0,0,0.75);
    border: 1px solid var(--border);
    color: var(--green);
    font-size: 0.65rem;
    padding: 2px 8px;
    letter-spacing: 0.1em;
  }

  /* ── Responsive ── */
  @media (max-width: 1100px) {
    body { overflow-y: auto; }
    .app { height: auto; min-height: 100vh; overflow: visible; }
    .main-grid {
      grid-template-columns: 1fr 1fr;
      grid-template-rows: auto;
    }
    .data-panel { grid-column: 1 / 3; grid-row: auto; }
    .keyboard-panel { grid-column: 1 / 3; }
  }

  @media (max-width: 650px) {
    .main-grid { grid-template-columns: 1fr; }
    .video-panel, .data-panel, .keyboard-panel { grid-column: 1; }
  }
</style>
</head>
)html"
R"html_body(
<body>
<div class="app">

  <!-- ── HEADER ── -->
  <header>
    <h1>⬡ ROBOT VISION  //  CONTROL CENTER</h1>
    <div class="status-bar">
      <div class="status-item">
        <div class="dot" id="dot-cam"></div>
        <span id="lbl-cam">CAM OFFLINE</span>
      </div>
      <div class="status-item">
        <div class="dot" id="dot-motor"></div>
        <span id="lbl-motor">MOTOR OFFLINE</span>
      </div>
      <div class="status-item">
        <div class="dot" id="dot-ws"></div>
        <span>WS</span>
      </div>
    </div>
  </header>

  <p class="study-link"><a href="/analisis">ABRIR ESTUDIO: ROI · HISTOGRAMAS · UMBRAL</a> ·
  Coordenadas en píxeles; calibración en centímetros desactivada.</p>
  <section id="offline-panel" class="panel" style="display:none;margin-bottom:14px">
    <div class="panel-title">VIDEO GUARDADO — SIN CONEXIÓN AL CARRO</div>
    <div class="safety-note">Misma visión en píxeles. Las RPM son propuestas, nunca enviadas.
      Sin encoders grabados no se evalúan los RST ni la recuperación ciega de curvas.</div>
    <p id="playback-status">Abriendo archivo...</p>
    <button onclick="playbackCommand('play')">Reproducir</button>
    <button onclick="playbackCommand('pause')">Pausa</button>
    <button onclick="playbackCommand('step')">Un fotograma</button>
    <button onclick="playbackCommand('restart')">Desde el inicio</button>
    <label><input type="checkbox" id="playback-loop"
      onchange="playbackCommand(this.checked ? 'loop_on' : 'loop_off')"> Repetir</label>
    <div class="safety-note">En pausa puedes ajustar los deslizadores y volver a analizar ese mismo cuadro.
      Los tiempos de lectura son del archivo, no de la cámara o el WiFi.</div>
  </section>

  <!-- ── GRID ── -->
  <div class="main-grid">

    <!-- VIDEO 1: Original con overlay -->
    <div class="panel video-panel">
      <div class="panel-title">// FEED ORIGINAL + LÍNEA AJUSTADA</div>
      <div class="video-wrapper" id="wrap-orig">
        <div class="no-signal" id="nosig-orig">▪ SIN SEÑAL ▪</div>
        <img id="img-orig" style="display:none" alt="original">
        <div class="scanline"></div>
        <span class="video-label">CAM·01 / ORIG</span>
        <span class="fps-badge" id="fps-badge">-- FPS</span>
      </div>
    </div>

    <!-- VIDEO 2: Frame procesado (binario + camino central) -->
    <div class="panel video-panel">
      <div class="panel-title">// FEED PROCESADO — UMBRAL + MORFOLOGÍA</div>
      <div class="video-wrapper" id="wrap-proc">
        <div class="no-signal" id="nosig-proc">▪ SIN SEÑAL ▪</div>
        <img id="img-proc" style="display:none" alt="procesado">
        <div class="scanline"></div>
        <span class="video-label">CAM·01 / PROC</span>
      </div>
    </div>

    <!-- PANEL DE DATOS -->
    <div class="panel data-panel">
      <div class="panel-title">// TELEMETRÍA  &amp;  ANÁLISIS</div>

      <!-- Ecuación -->
      <div class="equation-box" id="eq-box">x = ---y + ---</div>

      <!-- Barra de ángulo relativo -->
      <div style="font-size:0.65rem;color:var(--dim);letter-spacing:0.1em;margin-bottom:4px;">
        ERROR ANGULAR  (0° = ALINEADO)
      </div>
      <div class="angle-bar-wrap">
        <div class="angle-bar-center"></div>
        <div class="angle-bar-indicator" id="angle-indicator"></div>
      </div>

      <!-- Métricas -->
      <div class="metric">
            <span class="metric-label">ÁNGULO LÍNEA</span>
        <span class="metric-value" id="val-angle-abs">---</span>
      </div>
      <div class="metric">
            <span class="metric-label">ERROR ANG.</span>
        <span class="metric-value" id="val-angle-ref">---</span>
      </div>
      <div class="metric">
            <span class="metric-label">ERROR LAT.</span>
        <span class="metric-value" id="val-m">---</span>
      </div>
      <div class="metric">
            <span class="metric-label">ERROR NORM.</span>
        <span class="metric-value" id="val-b">---</span>
      </div>
      <div class="metric">
        <span class="metric-label">GROSOR DET.</span>
        <span class="metric-value" id="val-thickness">---</span>
      </div>
      <div class="metric">
        <span class="metric-label">FPS</span>
        <span class="metric-value ok" id="val-fps">--</span>
      </div>

      <div style="height:10px"></div>
      <div class="panel-title">// RENDIMIENTO PC (PROMEDIOS)</div>
      <div class="metric"><span class="metric-label">RECEPCIÓN + DEC.</span><span class="metric-value" id="perf-receive">---</span></div>
      <div class="metric"><span class="metric-label">PREPROCESO</span><span class="metric-value" id="perf-preprocess">---</span></div>
      <div class="metric"><span class="metric-label">DETECCIÓN</span><span class="metric-value" id="perf-detection">---</span></div>
      <div class="metric"><span class="metric-label">OVERLAY</span><span class="metric-value" id="perf-overlay">---</span></div>
      <div class="metric"><span class="metric-label">JPEG PÁGINA</span><span class="metric-value" id="perf-encode">---</span></div>
      <div class="metric"><span class="metric-label">CÁLCULO PC</span><span class="metric-value" id="perf-compute">---</span></div>
      <div class="metric"><span class="metric-label">CICLO / MÁX.</span><span class="metric-value" id="perf-cycle">---</span></div>
      <div class="metric"><span class="metric-label">PERIODO CUADRO</span><span class="metric-value" id="perf-period">---</span></div>
      <div class="metric"><span class="metric-label">JPEG UI</span><span class="metric-value" id="perf-payload">---</span></div>
      <div class="metric"><span class="metric-label">CUADROS / FALLOS</span><span class="metric-value" id="perf-counts">---</span></div>

      <div style="height:10px"></div>
      <div class="panel-title">// PARÁMETROS VISIÓN</div>

      <!-- Sliders -->
      <div class="slider-row">
        <label>UMBRAL BIN.</label>
        <input type="range" min="30" max="220" value="75" id="sl-thresh"
               oninput="sendParam('threshold', this.value); document.getElementById('sv-thresh').textContent=this.value">
        <span class="slider-val" id="sv-thresh">75</span>
      </div>
      <div class="slider-row">
        <label>GAMMA</label>
        <input type="range" min="20" max="300" step="5" value="100" id="sl-gamma"
               oninput="sendParam('gamma_x100',this.value); document.getElementById('sv-gamma').textContent=(this.value/100).toFixed(2)">
        <span class="slider-val" id="sv-gamma">1.00</span>
      </div>
      <div class="safety-note">Gamma 1.00 no cambia la imagen. Mayor que 1 oscurece los tonos medios; menor que 1 los aclara.</div>
      <div class="slider-row">
        <label>CONTRASTE</label>
        <input type="range" min="0" max="30" value="0" id="sl-contrast"
               oninput="sendParam('contrast', this.value); document.getElementById('sv-contrast').textContent=this.value">
        <span class="slider-val" id="sv-contrast">0</span>
      </div>
      <div class="slider-row">
        <label>CIERRE HUECOS</label>
        <input type="range" min="0" max="12" value="0" id="sl-closing"
               oninput="sendParam('closing', this.value); document.getElementById('sv-closing').textContent=this.value">
        <span class="slider-val" id="sv-closing">0</span>
      </div>
      <div class="slider-row">
        <label>LIMPIEZA</label>
        <input type="range" min="0" max="6" value="0" id="sl-opening"
               oninput="sendParam('opening', this.value); document.getElementById('sv-opening').textContent=this.value">
        <span class="slider-val" id="sv-opening">0</span>
      </div>
      <div class="slider-row">
        <label>ÁREA MÍN.</label>
        <input type="range" min="100" max="10000" step="100" value="500" id="sl-area"
               oninput="sendParam('min_area', this.value); document.getElementById('sv-area').textContent=this.value">
        <span class="slider-val" id="sv-area">500</span>
      </div>
      <div class="slider-row">
        <label>GROSOR MÍN.</label>
        <input type="range" min="2" max="50" step="1" value="10" id="sl-thickness"
               oninput="sendParam('min_thickness', this.value); document.getElementById('sv-thickness').textContent=this.value">
        <span class="slider-val" id="sv-thickness">10</span>
      </div>
      <div class="slider-row">
        <label>ANTICIP. PX</label>
        <input type="range" min="10" max="400" step="1" value="80" id="sl-lookahead"
               oninput="sendParam('lookahead_px', this.value); document.getElementById('sv-lookahead').textContent=this.value + ' px'">
        <span class="slider-val" id="sv-lookahead">80 px</span>
      </div>

      <div style="height:10px"></div>
      <div class="panel-title">// CONTROLADORES</div>
      <div class="slider-row">
        <label>POSICIÓN</label>
        <select class="controller-select" id="sel-position-law" onchange="selectControllers()">
          <option value="0">PID clásico</option>
          <option value="1">Difuso TS</option>
          <option value="2">Difuso Mamdani</option>
          <option value="3">LQR</option>
          <option value="4">LQR de pose (x, y, θ)</option>
        </select>
      </div>
      <div class="slider-row">
        <label>VELOCIDAD</label>
        <select class="controller-select" id="sel-velocity-loop" onchange="selectControllers()">
          <option value="0">RST en la ESP32</option>
          <option value="1">PI en el PC</option>
        </select>
      </div>
      <div class="safety-note" id="controller-status">PID clásico · RST en la ESP32</div>
      <div class="safety-note">La ley y el lazo se cambian con el seguidor detenido; las constantes, en vivo. El PI en el PC manda el PWM por WiFi (sin tocar el firmware); el mando manual siempre usa el RST.</div>

      <div style="height:10px"></div>
      <div class="panel-title">// CONSTANTES DE TS · MAMDANI · LQR · PI</div>
      <div class="slider-row">
        <label>EDITAR</label>
        <select class="controller-select" id="sel-param-group" onchange="renderParamGroup()">
          <option value="ff">Feedforward (todas las leyes)</option>
          <option value="ts">Difuso TS</option>
          <option value="mamdani">Difuso Mamdani</option>
          <option value="lqr">LQR</option>
          <option value="lqr_pose">LQR de pose</option>
          <option value="vector">Error: 1 punto / 2 vectores</option>
          <option value="pi">PI de velocidad (PC)</option>
        </select>
      </div>
      <div id="param-form"></div>
      <div class="safety-note" id="param-extra"></div>
      <button style="width:100%;margin:5px 0"
              onclick="applyParamGroup()">APLICAR Y GUARDAR</button>
      <div class="safety-note" id="param-status">Se aplican en vivo y se guardan en 1_ejecutar\robotvision_controladores.json; al abrir el programa se cargan los últimos valores.</div>

      <div style="height:10px"></div>
      <div class="panel-title">// POSICIÓN — CONSTANTES DEL PID</div>
      <div class="slider-row">
        <label>KP LATERAL</label>
        <input class="position-input" type="number" min="0" max="500" step="0.1" value="8" id="sl-pid-kp"
               oninput="stagePositionConstant(this.value,'sv-pid-kp',2)">
        <span class="slider-val position-value" id="sv-pid-kp">8.00</span>
      </div>
      <div class="slider-row">
        <label>KI LATERAL</label>
        <input class="position-input" type="number" min="0" max="200" step="0.01" value="0.5" id="sl-pid-ki"
               oninput="stagePositionConstant(this.value,'sv-pid-ki',2)">
        <span class="slider-val position-value" id="sv-pid-ki">0.50</span>
      </div>
      <div class="slider-row">
        <label>KD LATERAL</label>
        <input class="position-input" type="number" min="0" max="50" step="0.01" value="0.25" id="sl-pid-kd"
               oninput="stagePositionConstant(this.value,'sv-pid-kd',2)">
        <span class="slider-val position-value" id="sv-pid-kd">0.25</span>
      </div>
      <div class="slider-row">
        <label>K ÁNGULO</label>
        <input class="position-input" type="number" min="0" max="10" step="0.01" value="0.10" id="sl-pid-heading"
               oninput="stagePositionConstant(this.value,'sv-pid-heading',2)">
        <span class="slider-val position-value" id="sv-pid-heading">0.10</span>
      </div>
      <div class="slider-row">
        <label>CÁMARA→EJE</label>
        <input class="position-input" type="number" min="0" max="10" step="0.1" value="2" id="sl-axle-offset"
               oninput="stagePositionConstant(this.value,'sv-axle-offset',1)">
        <span class="slider-val position-value" id="sv-axle-offset">2.0 cm</span>
      </div>
      <div class="slider-row">
        <label>DELTA MÁX. RPM</label>
        <input class="position-input" type="number" min="0" max="120" step="0.5" value="6" id="sl-max-delta"
               oninput="sendPositionParam('max_delta_rpm',this.value,'sv-max-delta',1)">
        <span class="slider-val position-value" id="sv-max-delta">6.0</span>
      </div>
      <div class="slider-row">
        <label>VMAX VISIÓN</label>
        <input class="position-input" type="range" min="80" max="300" step="5" value="80" id="sl-speed-limit"
               oninput="sendPositionParam('speed_limit_rpm',this.value,'sv-speed-limit',0)">
        <span class="slider-val position-value" id="sv-speed-limit">80 RPM</span>
      </div>
      <button id="apply-position" style="width:100%;margin:5px 0"
              onclick="applyPositionConstants()">APLICAR NUEVAS CONSTANTES</button>
      <div class="safety-note" id="position-apply-status">CONSTANTES APLICADAS</div>
      <div class="safety-note">PID sobre la posición lateral del eje del carro. K ÁNGULO anticipa curvas y CÁMARA→EJE compensa los 2 cm físicos. DELTA MÁX. y VMAX valen para todas las leyes.</div>

      <div style="height:10px"></div>
      <button onclick="exportSettings()">Guardar ajustes</button>
      <button onclick="document.getElementById('settings-file').click()">Cargar ajustes</button>
      <button onclick="openDiagnostics()">DATOS / AUTOTUNE PID</button>
      <button onclick="openLivePlots()">GRÁFICAS EN VIVO</button>
      <input type="file" id="settings-file" accept=".json" style="display:none" onchange="importSettings(this)">
      <div class="safety-note">Puedes cargar los mismos ajustes en el carro y en el video.</div>
      <div class="panel-title">// LOG DE EVENTOS</div>
      <div class="log-box" id="log-box"></div>
    </div>

    <!-- PANEL DE CONTROL TECLADO -->
    <div class="panel keyboard-panel">
      <div class="panel-title">// CONTROL MANUAL — FLECHAS DE TECLADO</div>

      <div class="slider-row">
        <label>VMAX FLECHAS</label>
        <input class="position-input" type="range" min="180" max="600" step="10" value="180" id="sl-manual-speed"
               oninput="sendPositionParam('manual_speed_rpm',this.value,'sv-manual-speed',0)">
        <span class="slider-val position-value" id="sv-manual-speed">180 RPM</span>
      </div>
      <div class="safety-note">180 RPM conserva el mando actual. En los giros, la rueda interior mantiene la misma proporción 100/180.</div>

      <button class="vision-test-btn" id="btn-vision-test"
              onclick="toggleVisionTest()">ACTIVAR SEGUIDOR DE LÍNEA</button>
      <div class="safety-note" id="real-safety-note">Pruebe con ruedas levantadas. Si pierde la línea realiza un barrido suave hacia ambos lados, empezando por el último lado visto. STOP siempre detiene.</div>

      <div style="display:flex; align-items:flex-start; gap:30px; flex-wrap:wrap;">

        <!-- Botonera visual -->
        <div>
          <div class="key-grid">
            <button class="key-btn left-btn" id="btn-left"
                    onpointerdown="startManualCmd('left')"
                    onpointerup="stopManualCmd()" onpointercancel="stopManualCmd()"
                    onpointerleave="stopManualCmd()">◄</button>
            <button class="key-btn fwd-btn" id="btn-fwd"
                    onpointerdown="startManualCmd('forward')"
                    onpointerup="stopManualCmd()" onpointercancel="stopManualCmd()"
                    onpointerleave="stopManualCmd()">▲</button>
            <button class="key-btn right-btn" id="btn-right"
                    onpointerdown="startManualCmd('right')"
                    onpointerup="stopManualCmd()" onpointercancel="stopManualCmd()"
                    onpointerleave="stopManualCmd()">►</button>
            <button class="key-btn stop-btn" id="btn-stop"
                    onpointerdown="stopManualCmd()">■</button>
          </div>
          <div class="key-hint">MANTENER PULSADO · ← ↑ → ↓ / ESPACIO = STOP · CONTROL RST</div>
        </div>

        <!-- Dirección actual -->
        <div style="flex:1; min-width:200px;">
          <div style="font-size:0.65rem;color:var(--dim);letter-spacing:0.1em;margin-bottom:6px;">
            COMANDO ACTIVO
          </div>
          <div class="direction-display" id="dir-display">DETENIDO</div>
          <div class="metric">
            <span class="metric-label">ÚLTIMO CMD</span>
            <span class="metric-value" id="last-cmd">—</span>
          </div>
          <div class="metric">
            <span class="metric-label">REF. M1 IZQ.</span>
            <span class="metric-value" id="ref-m1">0 RPM</span>
          </div>
          <div class="metric">
            <span class="metric-label">REF. M2 DER.</span>
            <span class="metric-value" id="ref-m2">0 RPM</span>
          </div>
          <div class="metric">
            <span class="metric-label">DELTA V</span>
            <span class="metric-value" id="delta-v">0 RPM</span>
          </div>
          <div class="panel-title">// SEGUIMIENTO LATERAL / ANGULAR</div>
          <div class="safety-note">Vmax ajustable desde 80 RPM solo para rectas. En curvas reduce la velocidad y habilita el delta amplio. Si pierde la línea busca hacia el último lado visto.</div>
        </div>

      </div>
    </div>

  </div><!-- /main-grid -->
</div><!-- /app -->
)html_body"
R"html_body(

<div class="diag-modal" id="diag-modal">
  <div class="diag-window">
    <div class="panel-title">// REGISTRO DE CONTROL Y AUTOTUNE OPCIONAL</div>
    <div class="diag-actions">
      <button id="diag-record-btn" onclick="toggleDiagnosticRecording()">INICIAR REGISTRO</button>
      <button onclick="clearDiagnosticData()">BORRAR DATOS</button>
      <button onclick="exportDiagnosticCsv()">EXPORTAR CSV + AJUSTE</button>
      <button onclick="calculatePidAutotune()">CALCULAR AUTOTUNE</button>
      <button id="diag-apply-btn" onclick="applyAutotuneProposal()" disabled>APLICAR PROPUESTA</button>
      <button onclick="closeDiagnostics()">CERRAR</button>
    </div>
    <div class="diag-status" id="diag-status">Sin registro. El autotune nunca inicia movimiento automáticamente.</div>
    <textarea class="diag-text" id="diag-text" readonly></textarea>
    <div class="safety-note">El CSV guarda error, ángulo, delta RPM, referencias, RPM medidas y PWM reales publicados por la ESP32. CALCULAR AUTOTUNE solo propone constantes; APLICAR PROPUESTA pide confirmación.</div>
  </div>
</div>

<div class="diag-modal" id="live-modal">
  <div class="live-window">
    <div class="live-toolbar">
      <div class="panel-title" style="margin:0">// DATOS DE CONTROL EN TIEMPO REAL</div>
      <label>VENTANA
        <select id="live-window-seconds" onchange="drawLivePlots(true)">
          <option value="10">10 s</option><option value="30" selected>30 s</option>
          <option value="60">60 s</option><option value="120">120 s</option>
        </select>
      </label>
      <button onclick="clearLivePlots()">LIMPIAR</button>
      <button onclick="saveLivePlots()">GUARDAR</button>
      <button onclick="loadLivePlots()">RECUPERAR</button>
      <button onclick="exportLivePlots()">EXPORTAR</button>
      <button onclick="document.getElementById('live-file').click()">IMPORTAR</button>
      <input type="file" id="live-file" accept=".json" style="display:none" onchange="importLivePlots(this)">
      <button id="live-capture-btn" onclick="toggleLiveCapture()">PAUSAR</button>
      <button onclick="closeLivePlots()">CERRAR</button>
      <span class="live-status" id="live-status">Esperando telemetría...</span>
    </div>
    <div class="live-grid">
      <div class="live-chart"><div class="live-legend"><span style="color:#00d4ff">ERROR PX</span><span style="color:#ffcc00">ÁNGULO °</span></div><canvas id="plot-error"></canvas></div>
      <div class="live-chart"><div class="live-legend"><span style="color:#00d4ff">REF M1</span><span style="color:#ffcc00">RPM M1</span><span style="color:#ff4d8d">REF M2</span><span style="color:#8cff66">RPM M2</span></div><canvas id="plot-rpm"></canvas></div>
      <div class="live-chart"><div class="live-legend"><span style="color:#00d4ff">PWM M1</span><span style="color:#ffcc00">PWM M2</span><span style="color:#ff4d8d">DELTA RPM</span></div><canvas id="plot-pwm"></canvas></div>
      <div class="live-chart"><div class="live-legend"><span style="color:#00d4ff">ENCODER M1</span><span style="color:#ffcc00">ENCODER M2</span></div><canvas id="plot-encoder"></canvas></div>
      <div class="live-chart"><div class="live-legend"><span style="color:#00d4ff">ERROR VISUAL</span><span style="color:#ff4d8d">ERROR PID</span><span style="color:#ffcc00">LÍNEA</span><span style="color:#8cff66">VOLANTAZO</span></div><canvas id="plot-state"></canvas></div>
      <div class="live-chart"><div class="live-legend"><span style="color:#00d4ff">TX COMANDO</span><span style="color:#ffcc00">RX MOTOR</span><span style="color:#ff4d8d">RX CÁMARA</span><span style="color:#8cff66">RED OK</span><span style="color:#ff8c42">AUTO ACTIVO</span><span style="color:#ffffff">FALLA MOTOR</span></div><canvas id="plot-network"></canvas></div>
    </div>
  </div>
</div>

<script>
// ════════════════════════════════════════════════════════════
// WebSocket al servidor C++ (Crow)
// ════════════════════════════════════════════════════════════
const WS_URL = `ws://${location.hostname}:)html_body"
// --- Continuamos el HTML con el puerto embebido ---
R"html2(__WEB_SERVER_PORT__/ws`;

let ws = null;
let reconnectTimer = null;
let wsGeneration = 0;
const OFFLINE = __OFFLINE_MODE__;
const pressedKeys = new Set();
if (OFFLINE) {
  document.getElementById('offline-panel').style.display = 'block';
  document.title = 'RobotVision — Video guardado (sin motores)';
  document.querySelector('h1').textContent = 'ROBOT VISION // VIDEO GUARDADO';
  document.querySelector('.key-grid').parentElement.style.display = 'none';
  document.querySelector('.keyboard-panel .panel-title').textContent = '// RPM PREVISTAS — SIN SALIDA A MOTORES';
  document.getElementById('dir-display').textContent = 'SOLO PREVISUALIZACIÓN';
  document.getElementById('real-safety-note').style.display = 'none';
}
function playbackCommand(action) {
  if (OFFLINE && ws && ws.readyState === WebSocket.OPEN)
    ws.send(JSON.stringify({type:'playback', action}));
}
const settingsFields = {
  threshold:'sl-thresh', gamma_x100:'sl-gamma', contrast:'sl-contrast', closing:'sl-closing',
  opening:'sl-opening', min_area:'sl-area', min_thickness:'sl-thickness',
  lookahead_px:'sl-lookahead', pid_kp:'sl-pid-kp', pid_ki:'sl-pid-ki',
  pid_kd:'sl-pid-kd', heading_gain:'sl-pid-heading',
  camera_axle_offset_cm:'sl-axle-offset', max_delta_rpm:'sl-max-delta',
  speed_limit_rpm:'sl-speed-limit', manual_speed_rpm:'sl-manual-speed'
};
function exportSettings() {
  const values={};
  for (const [key,id] of Object.entries(settingsFields)) values[key]=Number(document.getElementById(id).value);
  const url=URL.createObjectURL(new Blob([JSON.stringify({version:1,values},null,2)],{type:'application/json'}));
  const a=document.createElement('a'); a.href=url; a.download='robotvision-ajustes.json'; a.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
}
async function importSettings(input) {
  try {
    if (!input.files.length) return;
    if (!ws || ws.readyState !== WebSocket.OPEN) throw new Error('Sin conexión al programa');
    const file=input.files[0];
    if (file.size>16384) throw new Error('Archivo demasiado grande');
    const saved=JSON.parse(await file.text());
    if (saved.version!==1 || !saved.values) throw new Error('Formato no compatible');
    for (const [key,id] of Object.entries(settingsFields)) {
      const el=document.getElementById(id), v=saved.values[key];
      if (v===undefined) continue;
      if (!Number.isFinite(v) || v<Number(el.min) || v>Number(el.max))
        throw new Error('Valor no válido: '+key);
    }
    for (const [key,id] of Object.entries(settingsFields)) {
      const el=document.getElementById(id),v=saved.values[key];
      if (v===undefined) continue;
      el.value=v;
      el.dispatchEvent(new Event('input'));
    }
    applyPositionConstants();
    log('Ajustes cargados y constantes PID aplicadas; no se ha activado movimiento.');
  } catch(e) { log('No se cargaron los ajustes: '+e.message,'err'); }
  input.value='';
}

let visionTestEnabled = false;

function log(msg, type='info') {
  const box = document.getElementById('log-box');
  const d = new Date();
  const ts = `${d.getHours().toString().padStart(2,'0')}:${d.getMinutes().toString().padStart(2,'0')}:${d.getSeconds().toString().padStart(2,'0')}`;
  const div = document.createElement('div');
  div.className = `log-entry ${type}`;
  div.textContent = `[${ts}] ${msg}`;
  box.appendChild(div);
  box.scrollTop = box.scrollHeight;
  // Mantener solo últimas 80 líneas
  while (box.children.length > 80) box.removeChild(box.firstChild);
}

function setDot(id, state) {
  const d = document.getElementById(id);
  d.className = 'dot' + (state === 'on' ? ' on' : state === 'warn' ? ' warn' : '');
}

function connect() {
  // Mantener exactamente una conexion. Un evento onclose atrasado de una
  // conexion anterior no puede crear otro WebSocket en paralelo.
  if (ws && (ws.readyState === WebSocket.OPEN ||
             ws.readyState === WebSocket.CONNECTING)) return;
  if (reconnectTimer) {
    clearTimeout(reconnectTimer);
    reconnectTimer = null;
  }
  const generation = ++wsGeneration;
  const socket = new WebSocket(WS_URL);
  ws = socket;

  // URL del stream inyectada desde C++ en tiempo de arranque
  socket.onopen = () => {
    if (ws !== socket || generation !== wsGeneration) {
      socket.close();
      return;
    }
    setDot('dot-ws', 'on');
    log('WebSocket conectado', 'info');
    socket.send(JSON.stringify({type:'get_params'}));
  };

  socket.onclose = () => {
    if (ws !== socket || generation !== wsGeneration) return;
    ws = null;
    if (manualRepeatTimer) clearInterval(manualRepeatTimer);
    manualRepeatTimer = null;
    currentCmd = 'stop';
    setDot('dot-ws', '');
    log('WebSocket desconectado — reintentando...', 'err');
    if (!reconnectTimer) {
      reconnectTimer = setTimeout(() => {
        reconnectTimer = null;
        connect();
      }, 2000);
    }
  };

  socket.onerror = () => {
    if (ws === socket) log('Error WebSocket', 'err');
  };

  socket.onmessage = (e) => {
    if (ws !== socket || generation !== wsGeneration) return;
    try {
      const data = JSON.parse(e.data);
      if (data.type === 'position_settings_applied') {
        positionConstantsDirty = false;
        positionEditingUntil = Date.now() + 1200;
        const status = document.getElementById('position-apply-status');
        status.textContent = 'CONSTANTES APLICADAS';
        status.style.color = 'var(--green)';
        log(`PID aplicado: Kp=${data.kp}, Ki=${data.ki}, Kd=${data.kd}, Káng=${data.heading}, offset=${data.offset} cm`,'cmd');
        return;
      }
      if (data.type === 'param_schema') {
        paramSchema = data;
        renderParamGroup();
        return;
      }
      if (data.type === 'controller_params_applied') {
        if (paramSchema) {
          for (const g of paramSchema.groups) for (const p of g.params)
            if (data.values[p.key] !== undefined) p.value = data.values[p.key];
          if (data.lqr_k) paramSchema.lqr_k = data.lqr_k;
          if (data.lqr_pose_k) paramSchema.lqr_pose_k = data.lqr_pose_k;
        }
        paramDirty = false;
        renderParamGroup();
        const st = document.getElementById('param-status');
        st.textContent = data.saved ? 'APLICADAS Y GUARDADAS' : 'APLICADAS (NO SE PUDO GUARDAR: ' + data.error + ')';
        st.style.color = data.saved ? 'var(--green)' : 'var(--warn)';
        log(`${data.group_name}: constantes aplicadas` + (data.saved ? ' y guardadas' : ''),'cmd');
        return;
      }
      if (data.type === 'controller_params_rejected') {
        const st = document.getElementById('param-status');
        st.textContent = 'NO APLICADAS — ' + data.text;
        st.style.color = 'var(--red)';
        log('Constantes rechazadas: ' + data.text,'err');
        return;
      }
      if (data.type === 'controller_selected') {
        controllerSelectPending = false;
        log(`Controladores: posición = ${data.position_name}, velocidad = ${data.velocity_name}`,'cmd');
        return;
      }
      if (data.type === 'controller_message') {
        controllerSelectPending = false;
        log(data.text, data.ok ? 'cmd' : 'err');
        return;
      }
      if (data.type === 'position_settings_rejected') {
        const status = document.getElementById('position-apply-status');
        status.textContent = 'NO APLICADAS — REVISA LOS VALORES';
        status.style.color = 'var(--red)';
        log('El programa rechazó las constantes; no se cambió el controlador.','err');
        return;
      }
      if (data.type === 'motor_sample') {
        captureLivePlotSample(data);
        captureDiagnosticSample(data);
        return;
      }
      updateUI(data);
    } catch(err) {
      console.error('JSON parse error:', err);
    }
  };
}

// ════════════════════════════════════════════════════════════
// Actualizar interfaz con datos recibidos
// ════════════════════════════════════════════════════════════
)html2"
R"html2(
function updateUI(d) {
  captureDiagnosticSample(d);
  if (OFFLINE && d.source) {
    const s=d.source;
    document.getElementById('playback-status').textContent =
      `${s.status} · ${(s.position_ms/1000).toFixed(2)} / ${(s.duration_ms/1000).toFixed(2)} s` +
      ` · cuadro ${s.frame_index} · ${s.width}×${s.height} · ${s.source_fps.toFixed(2)} FPS del archivo` +
      (s.fps_estimated ? ' (estimados)' : '');
    document.getElementById('playback-loop').checked=s.loop;
  }
  // Imágenes
  if (d.frame_orig) {
    const img = document.getElementById('img-orig');
    img.src = 'data:image/jpeg;base64,' + d.frame_orig;
    img.style.display = 'block';
    document.getElementById('nosig-orig').style.display = 'none';
  }
  if (d.frame_proc) {
    const img = document.getElementById('img-proc');
    img.src = 'data:image/jpeg;base64,' + d.frame_proc;
    img.style.display = 'block';
    document.getElementById('nosig-proc').style.display = 'none';
  }

  // FPS
  if (d.fps !== undefined) {
    document.getElementById('val-fps').textContent = d.fps.toFixed(1);
    document.getElementById('fps-badge').textContent = d.fps.toFixed(1) + ' FPS';
  }
  if (d.receive_decode_ms !== undefined) {
    const ms = value => Number(value || 0).toFixed(1) + ' ms';
    document.getElementById('perf-receive').textContent = ms(d.receive_decode_ms);
    document.getElementById('perf-preprocess').textContent = ms(d.preprocess_ms);
    document.getElementById('perf-detection').textContent = ms(d.detection_ms);
    document.getElementById('perf-overlay').textContent = ms(d.overlay_ms);
    document.getElementById('perf-encode').textContent = ms(d.web_encode_ms);
    document.getElementById('perf-compute').textContent = ms(d.compute_ms);
    document.getElementById('perf-cycle').textContent =
      ms(d.cycle_ms) + ' / ' + ms(d.cycle_max_ms);
    document.getElementById('perf-period').textContent = ms(d.frame_period_ms);
    document.getElementById('perf-payload').textContent =
      Number(d.web_payload_kb || 0).toFixed(1) + ' kB';
    document.getElementById('perf-counts').textContent =
      `${d.frames_total || 0} / ${d.read_failures || 0} (R:${d.reconnects || 0})`;
  }

  // Conexiones
  if (d.cam_connected !== undefined) {
    setDot('dot-cam', d.cam_connected ? 'on' : '');
    document.getElementById('lbl-cam').textContent = OFFLINE ? 'ARCHIVO LOCAL' : (d.cam_connected ? 'CAM ONLINE' : 'CAM OFFLINE');
  }
  if (d.motor_connected !== undefined) {
    setDot('dot-motor', d.motor_connected ? 'on' : 'warn');
    document.getElementById('lbl-motor').textContent = OFFLINE ? 'ENVÍO BLOQUEADO' : (d.motor_connected ? 'MOTOR ONLINE' : 'MOTOR OFFLINE');
  }

  if (d.position_law !== undefined) {
    runInfo.law = d.position_law; runInfo.ff_on = d.ff_on ? 1 : 0;
    runInfo.ff_gain = d.ff_gain; runInfo.ff_source = d.ff_source;
    const selPos = document.getElementById('sel-position-law');
    const selVel = document.getElementById('sel-velocity-loop');
    if (!controllerSelectPending && document.activeElement !== selPos)
      selPos.value = String(d.position_law);
    if (!controllerSelectPending && document.activeElement !== selVel)
      selVel.value = String(d.velocity_loop);
    selPos.disabled = !!d.vision_test_enabled;
    selVel.disabled = !!d.vision_test_enabled || OFFLINE;
    document.getElementById('controller-status').textContent =
      `${POSITION_LAW_NAMES[d.position_law] || '?'} · ${d.ff_on ? 'CON FF' : 'SIN FF'} · ${VELOCITY_LOOP_NAMES[d.velocity_loop] || '?'}` +
      ` · hub: ${d.speed_loop_status || ''}`;
  }
  if (d.vision_test_enabled !== undefined) {
    visionTestEnabled = d.vision_test_enabled;
    const btn = document.getElementById('btn-vision-test');
    btn.classList.toggle('active', visionTestEnabled);
    btn.textContent = OFFLINE
      ? (visionTestEnabled ? 'PAUSAR CÁLCULO DE RPM PREVISTAS' : 'CALCULAR RPM PREVISTAS')
      : (visionTestEnabled ? 'DETENER SEGUIDOR DE LÍNEA' : 'ACTIVAR SEGUIDOR DE LÍNEA');
    document.getElementById('ref-m1').textContent =
      (d.speed_ref_m1_rpm || 0).toFixed(0) + ' RPM';
    document.getElementById('ref-m2').textContent =
      (d.speed_ref_m2_rpm || 0).toFixed(0) + ' RPM';
    const dv = d.vision_delta_rpm || 0;
    document.getElementById('delta-v').textContent =
      (dv >= 0 ? '+' : '') + dv.toFixed(0) + ' RPM';
    if (d.lookahead_setting_px !== undefined) {
      document.getElementById('sl-lookahead').value = d.lookahead_setting_px;
      document.getElementById('sv-lookahead').textContent =
        Number(d.lookahead_setting_px).toFixed(0) + ' px';
    }
    const editingPosition = document.activeElement &&
      document.activeElement.classList.contains('position-input');
    if (!editingPosition && !positionConstantsDirty &&
        Date.now() > positionEditingUntil &&
        d.position_pid_kp !== undefined) {
      const sync=(id,label,value,digits)=>{
        document.getElementById(id).value=value;
        document.getElementById(label).textContent=Number(value).toFixed(digits);
      };
      sync('sl-pid-kp','sv-pid-kp',d.position_pid_kp,2);
      sync('sl-pid-ki','sv-pid-ki',d.position_pid_ki,2);
      sync('sl-pid-kd','sv-pid-kd',d.position_pid_kd,2);
      sync('sl-pid-heading','sv-pid-heading',d.position_heading_gain,2);
      sync('sl-axle-offset','sv-axle-offset',d.position_camera_axle_offset_cm,1);
      document.getElementById('sv-axle-offset').textContent=
        Number(d.position_camera_axle_offset_cm).toFixed(1)+' cm';
      sync('sl-max-delta','sv-max-delta',d.position_max_delta_rpm,1);
      sync('sl-speed-limit','sv-speed-limit',d.position_speed_limit_rpm,0);
      document.getElementById('sv-speed-limit').textContent=
        Number(d.position_speed_limit_rpm).toFixed(0)+' RPM';
      sync('sl-manual-speed','sv-manual-speed',d.manual_speed_rpm,0);
      document.getElementById('sv-manual-speed').textContent=
        Number(d.manual_speed_rpm).toFixed(0)+' RPM';
    }
  }

  // Datos de línea
  if (d.line_detected !== undefined) {
    if (d.line_detected) {
      // Estado geométrico: avisar cuando el camino central contiene un giro.
      if (d.corner_detected) {
        const side = d.turn_angle_deg >= 0 ? 'DERECHA' : 'IZQUIERDA';
        document.getElementById('eq-box').textContent =
          `GIRO ${side}  ${d.turn_angle_deg >= 0 ? '+' : ''}${d.turn_angle_deg.toFixed(0)}°`;
      } else {
        document.getElementById('eq-box').textContent =
          `x = ${d.line_a.toFixed(4)}y  +  ${d.line_c.toFixed(2)}`;
      }

      // Métricas
      document.getElementById('val-angle-abs').textContent = d.angle_deg.toFixed(2) + '°';
      document.getElementById('val-angle-ref').textContent =
        (d.angle_ref >= 0 ? '+' : '') + d.angle_ref.toFixed(2) + '°';
      document.getElementById('val-m').textContent =
        (d.lateral_error_px >= 0 ? '+' : '') + d.lateral_error_px.toFixed(1) + ' px';
      document.getElementById('val-b').textContent =
        (d.lateral_error_norm >= 0 ? '+' : '') + d.lateral_error_norm.toFixed(3);
      document.getElementById('val-thickness').textContent =
        d.line_thickness_px.toFixed(1) + ' px';

      // Clases de color por desviación
      const refEl = document.getElementById('val-angle-ref');
      const absRef = Math.abs(d.angle_ref);
      refEl.className = 'metric-value ' + (absRef < 5 ? 'ok' : absRef < 20 ? 'warn' : 'danger');

      // Barra de ángulo: mapear ±45° a 5%-95% de la barra
      const clamp = Math.max(-45, Math.min(45, d.angle_ref));
      const pct   = 50 + (clamp / 45) * 45;  // 5% a 95%
      document.getElementById('angle-indicator').style.left = pct + '%';

    } else {
      document.getElementById('eq-box').textContent = 'x = ---y + ---  [SIN LÍNEA]';
      document.getElementById('val-angle-abs').textContent = '---';
      document.getElementById('val-angle-ref').textContent = '---';
      document.getElementById('val-m').textContent = '---';
      document.getElementById('val-b').textContent = '---';
      document.getElementById('val-thickness').textContent = '---';
      document.getElementById('angle-indicator').style.left = '50%';
    }
  }
}

// ════════════════════════════════════════════════════════════
// Enviar comandos
// ════════════════════════════════════════════════════════════
let currentCmd = 'stop';
let manualRepeatTimer = null;
const MANUAL_REPEAT_MS = 100;

function sendCmd(cmd, quiet=false) {
  if (OFFLINE) return;
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    if (!quiet) log('WS no conectado', 'err');
    return;
  }
  // Un comando manual siempre toma el control y cancela la prueba automática.
  if (visionTestEnabled) {
    ws.send(JSON.stringify({ type: 'vision_test', enabled: 0 }));
    visionTestEnabled = false;
  }
  ws.send(JSON.stringify({ type: 'cmd', cmd: cmd }));
  currentCmd = cmd;

  if (quiet) return;

  // Actualizar display
  const labels = {
    forward:'ADELANTE', backward:'ATRÁS',
    left:'IZQUIERDA', right:'DERECHA', stop:'DETENIDO'
  };
  document.getElementById('dir-display').textContent = labels[cmd] || cmd.toUpperCase();
  document.getElementById('last-cmd').textContent = cmd.toUpperCase();
  log('CMD → ' + cmd.toUpperCase(), 'cmd');

  // Highlight botones
  ['fwd','left','right','stop'].forEach(k => {
    const map = {fwd:'forward',left:'left',right:'right',stop:'stop'};
    const btn = document.getElementById('btn-' + k);
    if (btn) btn.classList.toggle('active', map[k] === cmd);
  });
}

function startManualCmd(cmd) {
  if (OFFLINE) return;
  if (manualRepeatTimer) clearInterval(manualRepeatTimer);
  sendCmd(cmd);
  manualRepeatTimer = setInterval(() => sendCmd(cmd, true), MANUAL_REPEAT_MS);
}

function stopManualCmd() {
  if (manualRepeatTimer) clearInterval(manualRepeatTimer);
  manualRepeatTimer = null;
  sendCmd('stop');
}

function toggleVisionTest() {
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    log('WS no conectado', 'err');
    return;
  }
  const next = !visionTestEnabled;
  if (next && !OFFLINE && !window.confirm('Levanta las ruedas antes de iniciar. El seguidor permanecerá activo hasta que pulses detener. ¿Comenzar?')) return;
  if (next && currentCmd !== 'stop') stopManualCmd();
  ws.send(JSON.stringify({ type: 'vision_test', enabled: next ? 1 : 0 }));
  visionTestEnabled = next;
  log(OFFLINE ? (next ? 'CÁLCULO DE RPM ACTIVADO (SIN ENVÍO)' : 'CÁLCULO DE RPM PAUSADO') :
    (next ? 'PRUEBA VISIÓN ACTIVADA' : 'PRUEBA VISIÓN DETENIDA'), next ? 'cmd' : 'info');
}

function sendParam(param, value) {
  if (!ws || ws.readyState !== WebSocket.OPEN) return;
  ws.send(JSON.stringify({ type: 'param', param: param, value: parseInt(value) }));
}

let positionEditingUntil = 0;
let positionConstantsDirty = false;
function stagePositionConstant(value,label,digits) {
  positionEditingUntil=Number.MAX_SAFE_INTEGER;
  if (String(value).trim()==='') return;
  const numeric=Number(value);
  if (!Number.isFinite(numeric)) return;
  document.getElementById(label).textContent=numeric.toFixed(digits);
  positionConstantsDirty=true;
  const status=document.getElementById('position-apply-status');
  status.textContent='CAMBIOS PENDIENTES — PULSA APLICAR';
  status.style.color='var(--warn)';
}
function applyPositionConstants() {
  const ids=['sl-pid-kp','sl-pid-ki','sl-pid-kd','sl-pid-heading','sl-axle-offset'];
  const values=ids.map(id=>Number(document.getElementById(id).value));
  for(let i=0;i<ids.length;i++) {
    const el=document.getElementById(ids[i]);
    if(!Number.isFinite(values[i]) || values[i]<Number(el.min) || values[i]>Number(el.max)) {
      log('No se aplicaron las constantes: revisa los límites.','err'); return;
    }
  }
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    log('No se aplicaron las constantes: sin conexión al programa.','err'); return;
  }
  ws.send(JSON.stringify({type:'position_settings',kp:values[0],ki:values[1],
                          kd:values[2],heading:values[3],offset:values[4]}));
  const status=document.getElementById('position-apply-status');
  status.textContent='APLICANDO...'; status.style.color='var(--cyan)';
}
let paramSchema = null;
let paramDirty = false;
function renderParamGroup() {
  const form = document.getElementById('param-form');
  if (!paramSchema) { form.textContent = 'Esperando al programa...'; return; }
  const gid = document.getElementById('sel-param-group').value;
  const group = paramSchema.groups.find(g => g.id === gid);
  if (!group) return;
  form.innerHTML = '';
  for (const p of group.params) {
    const row = document.createElement('div');
    row.className = 'slider-row';
    const lab = document.createElement('label');
    lab.textContent = p.label + (p.unit ? ' [' + p.unit + ']' : '');
    lab.title = p.key + ' · rango ' + p.min + ' a ' + p.max;
    const inp = document.createElement('input');
    inp.className = 'position-input';
    inp.type = 'number';
    inp.min = p.min; inp.max = p.max; inp.step = p.step;
    inp.value = p.value;
    inp.id = 'prm-' + p.key;
    inp.oninput = () => {
      paramDirty = true;
      const st = document.getElementById('param-status');
      st.textContent = 'CAMBIOS PENDIENTES — PULSA APLICAR';
      st.style.color = 'var(--warn)';
    };
    row.appendChild(lab);
    row.appendChild(inp);
    form.appendChild(row);
  }
  document.getElementById('param-extra').textContent =
    gid === 'lqr' ? (paramSchema.lqr_k || '') :
    gid === 'lqr_pose' ? (paramSchema.lqr_pose_k || '') + '. Cámara + encoders, sin Kalman. Calibrar CPR y D antes de rodar.' :
    gid === 'vector' ? 'Fuente 1 = dos vectores: v1 al inicio de la línea, v2 al final, v3 = v2 - v1. Ángulo = el de v3; error = cruce de v3 a la distancia indicada. Aplica a PID, TS, Mamdani y LQR (leyes 0-3).' :
    gid === 'pi' ? 'Solo actúa con VELOCIDAD = PI en el PC. Diseño provisional: izq. Kp 2.396 / Ki 8.902, der. Kp 2.545 / Ki 8.154.' :
    gid === 'mamdani' ? 'FIS: ' + (paramSchema.fis || '') + '. Se lee de 1_ejecutar\\espcar_mamdani.fis al abrir el programa.' :
    'TS-0 de 15 reglas; las entradas usan la zona muerta del PID.';
}
function applyParamGroup() {
  if (!paramSchema) return;
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    log('No se aplicaron las constantes: sin conexión al programa.','err'); return;
  }
  const gid = document.getElementById('sel-param-group').value;
  const group = paramSchema.groups.find(g => g.id === gid);
  const msg = {type:'controller_params', group: gid};
  for (const p of group.params) {
    const el = document.getElementById('prm-' + p.key);
    const v = Number(el.value);
    if (String(el.value).trim() === '' || !Number.isFinite(v) || v < p.min || v > p.max) {
      log(`${p.label}: fuera de rango (${p.min} a ${p.max}).`,'err'); el.focus(); return;
    }
    msg[p.key] = v;
  }
  ws.send(JSON.stringify(msg));
  const st = document.getElementById('param-status');
  st.textContent = 'APLICANDO...'; st.style.color = 'var(--cyan)';
}
let controllerSelectPending = false;
const POSITION_LAW_NAMES = ['PID clásico','Difuso TS','Difuso Mamdani','LQR','LQR de pose'];
const POSITION_LAW_FILE = ['PID','TS','MAMDANI','LQR','LQRPOSE'];
// Ultima ley y estado del FF recibidos: se usan para nombrar los CSV de las pruebas
const runInfo = {law:0, ff_on:0, ff_gain:1, ff_source:0};
const runTag = () => (POSITION_LAW_FILE[runInfo.law] || 'LEY') + '_' + (runInfo.ff_on ? 'conFF' : 'sinFF');
const runHeader = () => '# ley=' + (POSITION_LAW_NAMES[runInfo.law] || '?') + ' ff_on=' + runInfo.ff_on +
  ' ff_gain=' + runInfo.ff_gain + ' ff_fuente=' + runInfo.ff_source + '\r\n';
const VELOCITY_LOOP_NAMES = ['RST en la ESP32','PI en el PC'];
function selectControllers() {
  const position = Number(document.getElementById('sel-position-law').value);
  const velocity = Number(document.getElementById('sel-velocity-loop').value);
  if (visionTestEnabled) {
    log('Detén el seguidor antes de cambiar de controlador.','err');
    return;
  }
  if (!ws || ws.readyState !== WebSocket.OPEN) {
    log('No se cambió el controlador: sin conexión al programa.','err'); return;
  }
  controllerSelectPending = true;
  ws.send(JSON.stringify({type:'controller_select',position:position,velocity:velocity}));
}
function sendPositionParam(param,value,label,digits) {
  positionEditingUntil=Date.now()+800;
  if (String(value).trim()==='') return;
  const numeric=Number(value);
  if (!Number.isFinite(numeric)) return;
  document.getElementById(label).textContent=numeric.toFixed(digits);
  if (!ws || ws.readyState !== WebSocket.OPEN) return;
  ws.send(JSON.stringify({type:'position_param',param:param,value:numeric}));
}
)html2"
R"html2(

// Registro de control y autotune opcional basado en datos.
let diagnosticRecording=false;
let diagnosticSamples=[];
let diagnosticStartMs=0;
let diagnosticLastSample=-1;
let autotuneProposal=null;
let diagnosticPreviewLines=[];
const DIAGNOSTIC_PREVIEW_HEADER='t_ms,motor_sample_ms,telemetria_valida,secuencia_motor,detectada,error_px,error_norm,error_control_norm,r_pid_norm,y_pid_norm,ff_rpm,volantazo,angulo_deg,delta_rpm,encoder_m1,encoder_m2,ref_m1,ref_m2,rpm_m1,rpm_m2,pwm_m1,pwm_m2,esquina,angulo_giro,severidad_curva,mirada_config_px,mirada_usada_px,puntaje_contorno,direccion_recuperacion,fase_recuperacion,yaw_recuperacion_deg';

// Gráficas de la página principal. Se conserva un máximo acotado para que la
// visualización no aumente el uso de memoria durante recorridos largos.
let livePlotSamples=[];
let liveLastDrawMs=0;
let liveCapturePaused=false;
const LIVE_PLOT_MAX_SAMPLES=6500;
const LIVE_PLOT_STORAGE_KEY='robotvision_live_plots_v1';
const liveNumber=v=>Number.isFinite(Number(v))?Number(v):0;

function openLivePlots(){
  document.getElementById('live-modal').classList.add('open');
  drawLivePlots(true);
}
function closeLivePlots(){ document.getElementById('live-modal').classList.remove('open'); }
function clearLivePlots(){ livePlotSamples=[]; drawLivePlots(true); }
function toggleLiveCapture(){
  liveCapturePaused=!liveCapturePaused;
  document.getElementById('live-capture-btn').textContent=liveCapturePaused?'VOLVER EN VIVO':'PAUSAR';
  drawLivePlots(true);
}
function saveLivePlots(){
  try{
    localStorage.setItem(LIVE_PLOT_STORAGE_KEY,JSON.stringify({version:1,saved_at:new Date().toISOString(),samples:livePlotSamples}));
    document.getElementById('live-status').textContent=`GUARDADAS ${livePlotSamples.length} MUESTRAS`;
  }catch(e){document.getElementById('live-status').textContent='NO SE PUDO GUARDAR: '+e.message;}
}
function loadLivePlots(){
  try{
    const saved=JSON.parse(localStorage.getItem(LIVE_PLOT_STORAGE_KEY)||'null');
    if(!saved||!Array.isArray(saved.samples)) throw new Error('no hay una sesión guardada');
    livePlotSamples=saved.samples.slice(-LIVE_PLOT_MAX_SAMPLES);liveCapturePaused=true;
    document.getElementById('live-capture-btn').textContent='VOLVER EN VIVO';drawLivePlots(true);
  }catch(e){document.getElementById('live-status').textContent='NO SE PUDO RECUPERAR: '+e.message;}
}
function exportLivePlots(){
  if(!livePlotSamples.length){
    document.getElementById('live-status').textContent='NO HAY MUESTRAS PARA EXPORTAR';return;
  }
  const savedAt=new Date().toISOString(),stamp=savedAt.replace(/[:.]/g,'-');
  const baseName='robotvision_graficas_'+runTag()+'_'+stamp;
  const download=(content,type,extension)=>{
    const blob=new Blob([content],{type:type}),url=URL.createObjectURL(blob),a=document.createElement('a');
    a.href=url;a.download=baseName+extension;document.body.appendChild(a);a.click();a.remove();
    setTimeout(()=>URL.revokeObjectURL(url),1500);
  };
  const data={version:1,saved_at:savedAt,ley:POSITION_LAW_NAMES[runInfo.law],ff_on:runInfo.ff_on,ff_gain:runInfo.ff_gain,ff_fuente:runInfo.ff_source,samples:livePlotSamples};
  download(JSON.stringify(data),'application/json','.json');

  const columns=[
    'tiempo_s','secuencia_motor','telemetria_valida','linea_detectada',
    'error_px','error_norm','error_pid_norm','r_pid_norm','y_pid_norm','ff_rpm','volantazo','angulo_deg','delta_rpm',
    'encoder_m1','encoder_m2','ref_m1_rpm','ref_m2_rpm','rpm_m1','rpm_m2','pwm_m1','pwm_m2',
    'tx_total','rx_motor_total','rx_camara_total','tx_eventos','rx_motor_eventos','rx_camara_eventos',
    'red_ok','camara_fresca','motor_fresco','auto_activo','falla_motor','manual_esp',
    'edad_camara_ms','edad_motor_ms','edad_comando_ms','paquetes_perdidos',
    'paquetes_invalidos','fallos_tx','esquina_detectada','angulo_giro_deg',
    'severidad_curva','mirada_config_px','mirada_usada_px','puntaje_contorno',
    'direccion_recuperacion','fase_recuperacion','yaw_recuperacion_deg'
  ];
  const t0=livePlotSamples[0].t;
  const rows=livePlotSamples.map(s=>[
    (s.t-t0).toFixed(3),s.seq,s.valid,s.detected,s.errorPx,s.errorNorm,s.controlError,s.pidR,s.pidY,s.pidFF,s.boost,
    s.angle,s.delta,s.enc1,s.enc2,s.ref1,s.ref2,s.rpm1,s.rpm2,s.pwm1,s.pwm2,
    s.tx,s.rx,s.cam,s.txEvent,s.rxEvent,s.camEvent,s.netOk,s.camFresh,s.motorFresh,
    s.enabled,s.fault,s.manualEsp,s.cameraAge,s.motorAge,s.commandAge,s.lost,s.invalid,s.fail,
    s.corner,s.turnAngle,s.curveSeverity,s.lookaheadSetting,s.lookaheadUsed,s.contourScore,
    s.recoveryDirection,s.recoveryPhase,s.recoveryYaw
  ].join(','));
  const csv='\uFEFF'+columns.join(',')+'\r\n'+rows.join('\r\n')+'\r\n';
  download(csv,'text/csv;charset=utf-8','.csv');
  document.getElementById('live-status').textContent=`EXPORTADOS JSON + CSV · ${livePlotSamples.length} MUESTRAS`;
}
function importLivePlots(input){
  const file=input.files&&input.files[0];if(!file)return;
  const reader=new FileReader();reader.onload=()=>{try{const saved=JSON.parse(reader.result);
    if(!Array.isArray(saved.samples))throw new Error('archivo inválido');
    livePlotSamples=saved.samples.slice(-LIVE_PLOT_MAX_SAMPLES);liveCapturePaused=true;
    document.getElementById('live-capture-btn').textContent='VOLVER EN VIVO';drawLivePlots(true);
  }catch(e){document.getElementById('live-status').textContent='NO SE PUDO IMPORTAR: '+e.message;}input.value='';};reader.readAsText(file);
}
function captureLivePlotSample(d){
  if(d.type!=='motor_sample') return;
  if(liveCapturePaused) return;
  const previous=livePlotSamples.at(-1);
  const tx=liveNumber(d.network_command_tx),rx=liveNumber(d.network_telemetry_rx),cam=liveNumber(d.network_camera_frames);
  const s={t:liveNumber(d.network_sample_ms)/1000,seq:liveNumber(d.motor_telemetry_sequence),
    valid:d.motor_telemetry_valid?1:0,detected:d.line_detected?1:0,
    errorPx:liveNumber(d.lateral_error_px),errorNorm:liveNumber(d.lateral_error_norm),
    controlError:liveNumber(d.vision_control_error_norm),pidR:liveNumber(d.pid_r_norm),pidY:liveNumber(d.pid_y_norm),pidFF:liveNumber(d.pid_ff_rpm),boost:d.vision_lost_turn_boost?1:0,
    angle:liveNumber(d.angle_ref),delta:liveNumber(d.vision_delta_rpm),
    enc1:liveNumber(d.motor_encoder_m1),enc2:liveNumber(d.motor_encoder_m2),
    ref1:liveNumber(d.speed_ref_m1_rpm),ref2:liveNumber(d.speed_ref_m2_rpm),
    rpm1:liveNumber(d.motor_rpm_m1),rpm2:liveNumber(d.motor_rpm_m2),
    pwm1:liveNumber(d.motor_pwm_m1),pwm2:liveNumber(d.motor_pwm_m2),
    tx:tx,rx:rx,cam:cam,txEvent:previous&&tx>previous.tx?tx-previous.tx:0,
    rxEvent:previous&&rx>previous.rx?rx-previous.rx:0,camEvent:previous&&cam>previous.cam?cam-previous.cam:0,
    netOk:d.network_ok?1:0,camFresh:d.network_camera_fresh?1:0,motorFresh:d.network_motor_fresh?1:0,
    enabled:d.vision_test_enabled?1:0,fault:d.motor_fault?1:0,manualEsp:d.motor_manual_active?1:0,
    cameraAge:liveNumber(d.network_camera_age_ms),motorAge:liveNumber(d.network_motor_age_ms),
    commandAge:liveNumber(d.network_command_age_ms),lost:liveNumber(d.network_telemetry_lost),
    invalid:liveNumber(d.network_telemetry_invalid),fail:liveNumber(d.network_command_failures),
    corner:d.corner_detected?1:0,turnAngle:liveNumber(d.turn_angle_deg),
    curveSeverity:liveNumber(d.curve_severity),lookaheadSetting:liveNumber(d.lookahead_setting_px),
    lookaheadUsed:liveNumber(d.lookahead_used_px),contourScore:liveNumber(d.contour_score),
    recoveryDirection:liveNumber(d.vision_recovery_direction),
    recoveryPhase:liveNumber(d.vision_recovery_phase),recoveryYaw:liveNumber(d.vision_recovery_yaw_deg)};
  if(previous && s.t+1<previous.t) livePlotSamples=[]; // reinicio de la ESP
  livePlotSamples.push(s);
  if(livePlotSamples.length>LIVE_PLOT_MAX_SAMPLES)
    livePlotSamples.splice(0,livePlotSamples.length-LIVE_PLOT_MAX_SAMPLES);
  const now=performance.now();
  if(document.getElementById('live-modal').classList.contains('open') && now-liveLastDrawMs>=80)
    drawLivePlots(false);
}
function drawOneLivePlot(canvasId,samples,series,includeZero=true){
  const canvas=document.getElementById(canvasId),rect=canvas.getBoundingClientRect();
  if(rect.width<20||rect.height<20) return;
  const dpr=Math.min(window.devicePixelRatio||1,2);
  const width=Math.round(rect.width),height=Math.round(rect.height);
  if(canvas.width!==Math.round(width*dpr)||canvas.height!==Math.round(height*dpr)){
    canvas.width=Math.round(width*dpr);canvas.height=Math.round(height*dpr);
  }
  const ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);
  ctx.clearRect(0,0,width,height);
  const left=48,right=8,top=22,bottom=18,plotW=width-left-right,plotH=height-top-bottom;
  ctx.strokeStyle='#153343';ctx.lineWidth=1;
  for(let i=0;i<=4;i++){const y=top+plotH*i/4;ctx.beginPath();ctx.moveTo(left,y);ctx.lineTo(width-right,y);ctx.stroke();}
  if(samples.length<2){ctx.fillStyle='#64808f';ctx.font='11px Consolas';ctx.fillText('Esperando muestras...',left,top+20);return;}
  let min=includeZero?0:Infinity,max=includeZero?0:-Infinity;
  for(const s of samples)for(const item of series){const v=s[item.key];if(Number.isFinite(v)){min=Math.min(min,v);max=Math.max(max,v);}}
  if(!Number.isFinite(min)||!Number.isFinite(max)){min=-1;max=1;}
  if(max-min<1e-6){max+=1;min-=1;} else {const pad=(max-min)*.08;max+=pad;min-=pad;}
  const t0=samples[0].t,t1=samples.at(-1).t,span=Math.max(.001,t1-t0);
  const x=t=>left+(t-t0)*plotW/span,y=v=>top+(max-v)*plotH/(max-min);
  ctx.fillStyle='#6f8793';ctx.font='10px Consolas';
  ctx.fillText(max.toFixed(Math.abs(max)<10?2:0),2,top+4);
  ctx.fillText(min.toFixed(Math.abs(min)<10?2:0),2,top+plotH);
  ctx.fillText((-span).toFixed(1)+' s',left,height-4);ctx.fillText('0 s',width-30,height-4);
  for(const item of series){
    ctx.strokeStyle=item.color;ctx.lineWidth=1.35;ctx.beginPath();let started=false;
    for(const s of samples){const v=s[item.key];if(!Number.isFinite(v)){started=false;continue;}const px=x(s.t),py=y(v);if(!started){ctx.moveTo(px,py);started=true;}else ctx.lineTo(px,py);}
    ctx.stroke();
  }
}
function drawLivePlots(force=false){
  if(!force&&!document.getElementById('live-modal').classList.contains('open')) return;
  liveLastDrawMs=performance.now();
  const windowSeconds=Number(document.getElementById('live-window-seconds').value)||30;
  const last=livePlotSamples.at(-1),samples=last?livePlotSamples.filter(s=>s.t>=last.t-windowSeconds):[];
  drawOneLivePlot('plot-error',samples,[{key:'errorPx',color:'#00d4ff'},{key:'angle',color:'#ffcc00'}]);
  drawOneLivePlot('plot-rpm',samples,[{key:'ref1',color:'#00d4ff'},{key:'rpm1',color:'#ffcc00'},{key:'ref2',color:'#ff4d8d'},{key:'rpm2',color:'#8cff66'}]);
  drawOneLivePlot('plot-pwm',samples,[{key:'pwm1',color:'#00d4ff'},{key:'pwm2',color:'#ffcc00'},{key:'delta',color:'#ff4d8d'}]);
  drawOneLivePlot('plot-encoder',samples,[{key:'enc1',color:'#00d4ff'},{key:'enc2',color:'#ffcc00'}],false);
  drawOneLivePlot('plot-state',samples,[{key:'errorNorm',color:'#00d4ff'},{key:'controlError',color:'#ff4d8d'},{key:'detected',color:'#ffcc00'},{key:'boost',color:'#8cff66'}]);
  drawOneLivePlot('plot-network',samples,[{key:'txEvent',color:'#00d4ff'},{key:'rxEvent',color:'#ffcc00'},{key:'camEvent',color:'#ff4d8d'},{key:'netOk',color:'#8cff66'},{key:'enabled',color:'#ff8c42'},{key:'fault',color:'#ffffff'}]);
  const status=document.getElementById('live-status');
  if(!last) status.textContent='Esperando telemetría...';
  else {const n=Math.min(samples.length,100),dt=n>1?samples.at(-1).t-samples.at(-n).t:0,freq=dt>0?(n-1)/dt:0;
    status.textContent=`${liveCapturePaused?'REVISIÓN GUARDADA · ':''}CAM ${last.cameraAge} ms · MOTOR ${last.motorAge} ms · TX ${last.tx} / RX ${last.rx} · PERDIDOS ${last.lost} · AUTO ${last.enabled?'ON':'OFF'}${last.manualEsp?' · MANUAL ESP':''}${last.fault?' · FALLA MOTOR':''} · ${freq.toFixed(1)} Hz`;}
}
window.addEventListener('resize',()=>drawLivePlots(true));
)html2"
R"html2(

function openDiagnostics(){ document.getElementById('diag-modal').classList.add('open'); }
function closeDiagnostics(){ document.getElementById('diag-modal').classList.remove('open'); }
function diagnosticStatus(text,color='var(--warn)'){
  const el=document.getElementById('diag-status'); el.textContent=text; el.style.color=color;
}
function toggleDiagnosticRecording(){
  if(!diagnosticRecording){
    diagnosticSamples=[]; diagnosticPreviewLines=[]; autotuneProposal=null; diagnosticLastSample=-1;
    diagnosticStartMs=Date.now(); diagnosticRecording=true;
    document.getElementById('diag-text').value=DIAGNOSTIC_PREVIEW_HEADER+'\n';
    document.getElementById('diag-record-btn').textContent='DETENER REGISTRO';
    document.getElementById('diag-apply-btn').disabled=true;
    diagnosticStatus('Grabando. Haz una prueba representativa con rectas y curvas.','var(--green)');
  }else{
    diagnosticRecording=false;
    document.getElementById('diag-record-btn').textContent='INICIAR REGISTRO';
    diagnosticStatus(`Registro detenido: ${diagnosticSamples.length} muestras. Ya puedes exportar o calcular autotune.`);
  }
}
function clearDiagnosticData(){
  diagnosticRecording=false; diagnosticSamples=[]; diagnosticPreviewLines=[]; autotuneProposal=null; diagnosticLastSample=-1;
  document.getElementById('diag-record-btn').textContent='INICIAR REGISTRO';
  document.getElementById('diag-apply-btn').disabled=true;
  document.getElementById('diag-text').value='';
  diagnosticStatus('Datos borrados.');
}
function captureDiagnosticSample(d){
  if(!diagnosticRecording) return;
  // En el carro real cada fila nace de una muestra de encoder de la ESP32,
  // no de un cuadro de cámara. En video guardado se conserva el muestreo por frame.
  if(!OFFLINE && d.type!=='motor_sample') return;
  const sampleId=OFFLINE?d.frame_sequence:d.motor_telemetry_sequence;
  if(sampleId===undefined || sampleId===diagnosticLastSample) return;
  diagnosticLastSample=sampleId;
  if(diagnosticSamples.length>=60000){
    toggleDiagnosticRecording(); diagnosticStatus('Registro detenido al alcanzar 60000 muestras.','var(--red)'); return;
  }
  const n=v=>Number.isFinite(Number(v))?Number(v):0;
  const s={t_ms:Date.now()-diagnosticStartMs,
    motor_sample_ms:n(d.motor_sample_ms),telemetry_valid:OFFLINE?0:(d.motor_telemetry_valid?1:0),
    motor_sequence:n(d.motor_telemetry_sequence),detected:d.line_detected?1:0,
    error_px:n(d.lateral_error_px),error_norm:n(d.lateral_error_norm),
    control_error_norm:n(d.vision_control_error_norm),pid_r:n(d.pid_r_norm),pid_y:n(d.pid_y_norm),pid_ff:n(d.pid_ff_rpm),boost:d.vision_lost_turn_boost?1:0,
    angle:n(d.angle_ref),
    delta:n(d.vision_delta_rpm),ref1:n(d.speed_ref_m1_rpm),ref2:n(d.speed_ref_m2_rpm),
    enc1:n(d.motor_encoder_m1),enc2:n(d.motor_encoder_m2),
    rpm1:n(d.motor_rpm_m1),rpm2:n(d.motor_rpm_m2),pwm1:n(d.motor_pwm_m1),pwm2:n(d.motor_pwm_m2),
    corner:d.corner_detected?1:0,turn_angle:n(d.turn_angle_deg),curve_severity:n(d.curve_severity),
    lookahead_setting:n(d.lookahead_setting_px),lookahead_used:n(d.lookahead_used_px),
    contour_score:n(d.contour_score),recovery_direction:n(d.vision_recovery_direction),
    recovery_phase:n(d.vision_recovery_phase),recovery_yaw:n(d.vision_recovery_yaw_deg),
    vec_valid:d.vec_valid?1:0,vec_angle:n(d.vec_angle_deg),vec_axle:n(d.vec_axle_error_cm),
    vec_nx:n(d.vec_near_x_cm),vec_ny:n(d.vec_near_y_cm),vec_fx:n(d.vec_far_x_cm),vec_fy:n(d.vec_far_y_cm)};
  diagnosticSamples.push(s);
  const line=[s.t_ms,s.motor_sample_ms,s.telemetry_valid,s.motor_sequence,s.detected,
    s.error_px.toFixed(3),s.error_norm.toFixed(5),s.control_error_norm.toFixed(5),s.pid_r.toFixed(5),s.pid_y.toFixed(5),s.pid_ff.toFixed(3),s.boost,s.angle.toFixed(3),
    s.delta.toFixed(3),s.enc1,s.enc2,s.ref1.toFixed(2),s.ref2.toFixed(2),s.rpm1.toFixed(2),s.rpm2.toFixed(2),
    s.pwm1.toFixed(1),s.pwm2.toFixed(1),s.corner,s.turn_angle.toFixed(2),
    s.curve_severity.toFixed(3),s.lookahead_setting.toFixed(1),s.lookahead_used.toFixed(1),
    s.contour_score.toFixed(3),s.recovery_direction,s.recovery_phase,
    s.recovery_yaw.toFixed(2)].join(',')+'\n';
  // Todas las muestras quedan en memoria para el CSV. La vista previa se
  // actualiza solo cada 10 cuadros y conserva 120 lineas para no bloquear
  // el navegador ni retrasar los comandos del seguidor.
  if(diagnosticSamples.length%10===0){
    diagnosticPreviewLines.push(line.trimEnd());
    if(diagnosticPreviewLines.length>120) diagnosticPreviewLines.shift();
    const box=document.getElementById('diag-text');
    box.value=DIAGNOSTIC_PREVIEW_HEADER+'\n'+diagnosticPreviewLines.join('\n');
    box.scrollTop=box.scrollHeight;
  }
  if(diagnosticSamples.length%25===0)
    diagnosticStatus(`Grabando: ${diagnosticSamples.length} muestras · ${s.t_ms} ms`,'var(--green)');
}
function percentile(values,p){
  if(!values.length) return 0;
  const sorted=[...values].sort((a,b)=>a-b);
  return sorted[Math.min(sorted.length-1,Math.floor((sorted.length-1)*p))];
}
function calculatePidAutotune(){
  if(diagnosticRecording){ diagnosticStatus('Detén el registro antes de calcular.','var(--red)'); return; }
  const valid=diagnosticSamples.filter(s=>s.detected);
  if(valid.length<80 || (valid.at(-1)?.t_ms-valid[0]?.t_ms)<3000){
    diagnosticStatus('Se necesitan al menos 80 muestras válidas y 3 segundos de recorrido.','var(--red)'); return;
  }
  const absError=valid.map(s=>Math.abs(s.error_norm));
  const absAngle=valid.map(s=>Math.abs(s.angle));
  const p90Error=Math.max(percentile(absError,0.90),0.04);
  const p90Angle=Math.max(percentile(absAngle,0.90),2.0);
  const meanError=valid.reduce((a,s)=>a+s.error_norm,0)/valid.length;
  let derivativeSquares=0,derivativeCount=0;
  for(let i=1;i<valid.length;i++){
    const dt=(valid[i].t_ms-valid[i-1].t_ms)/1000;
    if(dt>0.005&&dt<0.5){const de=(valid[i].error_norm-valid[i-1].error_norm)/dt;derivativeSquares+=de*de;derivativeCount++;}
  }
  const derivativeRms=Math.sqrt(derivativeSquares/Math.max(1,derivativeCount));
  const maxDelta=Math.max(1,Number(document.getElementById('sl-max-delta').value));
  const clamp=(v,a,b)=>Math.max(a,Math.min(b,v));
  // Propuesta conservadora: no genera oscilaciones intencionales ni mueve el carro.
  const kp=clamp(0.12*maxDelta/p90Error,2.0,60.0);
  const ki=clamp(kp*0.08*Math.abs(meanError)/p90Error,0.05,5.0);
  const kd=clamp(kp*Math.min(0.05,0.025/Math.max(derivativeRms,0.25)),0.03,3.0);
  const heading=clamp(0.12*maxDelta/p90Angle,0.03,1.0);
  const offset=Number(document.getElementById('sl-axle-offset').value);
  autotuneProposal={kp,ki,kd,heading,offset,p90Error,p90Angle,meanError,derivativeRms,
    samples:valid.length,created:new Date().toISOString()};
  document.getElementById('diag-apply-btn').disabled=false;
  const report=`\n--- AUTOTUNE PROPUESTO (NO APLICADO) ---\n`+
    `muestras=${valid.length}, error_medio=${meanError.toFixed(5)}, error_p90=${p90Error.toFixed(5)}, `+
    `angulo_p90=${p90Angle.toFixed(3)}, derivada_rms=${derivativeRms.toFixed(4)}\n`+
    `Kp=${kp.toFixed(3)}, Ki=${ki.toFixed(3)}, Kd=${kd.toFixed(3)}, K_angulo=${heading.toFixed(3)}, offset_cm=${offset.toFixed(2)}\n`;
  document.getElementById('diag-text').value+=report;
  diagnosticStatus('Propuesta calculada. No está aplicada; revisa los valores y pulsa APLICAR PROPUESTA.','var(--cyan)');
}
function applyAutotuneProposal(){
  if(!autotuneProposal) return;
  if(!window.confirm('¿Aplicar la propuesta PID? El autotune no inicia el seguidor; prueba primero a velocidad mínima.')) return;
  const fields=[['sl-pid-kp','sv-pid-kp',autotuneProposal.kp,2],
    ['sl-pid-ki','sv-pid-ki',autotuneProposal.ki,2],['sl-pid-kd','sv-pid-kd',autotuneProposal.kd,2],
    ['sl-pid-heading','sv-pid-heading',autotuneProposal.heading,2],
    ['sl-axle-offset','sv-axle-offset',autotuneProposal.offset,1]];
  for(const [id,label,value,digits] of fields){document.getElementById(id).value=value;stagePositionConstant(value,label,digits);}
  applyPositionConstants();
  diagnosticStatus('Propuesta enviada. Espera la confirmación CONSTANTES APLICADAS.','var(--cyan)');
}
function exportDiagnosticCsv(){
  if(!diagnosticSamples.length){ diagnosticStatus('No hay datos para exportar.','var(--red)'); return; }
  const settings={kp:Number(document.getElementById('sl-pid-kp').value),ki:Number(document.getElementById('sl-pid-ki').value),
    kd:Number(document.getElementById('sl-pid-kd').value),heading:Number(document.getElementById('sl-pid-heading').value),
    offset_cm:Number(document.getElementById('sl-axle-offset').value),max_delta_rpm:Number(document.getElementById('sl-max-delta').value),
    vmax_rpm:Number(document.getElementById('sl-speed-limit').value)};
  let csv='# RobotVision registro de control\r\n'+runHeader()+'# ajustes='+JSON.stringify(settings)+'\r\n';
  csv+='# autotune='+JSON.stringify(autotuneProposal)+'\r\n';
  csv+='t_ms,motor_sample_ms,telemetria_valida,secuencia_motor,linea_detectada,error_px,error_norm,error_control_norm,r_pid_norm,y_pid_norm,ff_rpm,volantazo,angulo_deg,delta_rpm,encoder_m1,encoder_m2,ref_m1_rpm,ref_m2_rpm,rpm_m1_medida,rpm_m2_medida,pwm_m1,pwm_m2,esquina_detectada,angulo_giro_deg,severidad_curva,mirada_config_px,mirada_usada_px,puntaje_contorno,direccion_recuperacion,fase_recuperacion,yaw_recuperacion_deg,vec_valido,vec_angulo_deg,vec_error_eje_cm,vec_cerca_x_cm,vec_cerca_y_cm,vec_lejos_x_cm,vec_lejos_y_cm\r\n';
  for(const s of diagnosticSamples) csv+=[s.t_ms,s.motor_sample_ms,s.telemetry_valid,s.motor_sequence,s.detected,s.error_px,s.error_norm,s.control_error_norm,s.pid_r,s.pid_y,s.pid_ff,s.boost,s.angle,s.delta,s.enc1,s.enc2,s.ref1,s.ref2,s.rpm1,s.rpm2,s.pwm1,s.pwm2,s.corner,s.turn_angle,s.curve_severity,s.lookahead_setting,s.lookahead_used,s.contour_score,s.recovery_direction,s.recovery_phase,s.recovery_yaw,s.vec_valid,s.vec_angle,s.vec_axle,s.vec_nx,s.vec_ny,s.vec_fx,s.vec_fy].join(',')+'\r\n';
  const blob=new Blob([csv],{type:'text/csv;charset=utf-8'}),url=URL.createObjectURL(blob),a=document.createElement('a');
  a.href=url;a.download='robotvision_control_'+runTag()+'_'+new Date().toISOString().replace(/[:.]/g,'-')+'.csv';a.click();
  setTimeout(()=>URL.revokeObjectURL(url),1000);
  diagnosticStatus('CSV exportado con datos, constantes y resultado del autotune.','var(--green)');
}

// ════════════════════════════════════════════════════════════
// Captura de teclado
// ════════════════════════════════════════════════════════════
const KEY_MAP = {
  'ArrowUp':    'forward',
  'ArrowDown':  'backward',
  'ArrowLeft':  'left',
  'ArrowRight': 'right',
  ' ':          'stop',
};

document.addEventListener('keydown', (e) => {
  if (!KEY_MAP[e.key]) return;
  // Bloquear TODOS los eventos, incluidos los repetidos al mantener la tecla.
  // De lo contrario ArrowUp/ArrowDown vuelven a desplazar la pagina.
  e.preventDefault();
  if (e.repeat || pressedKeys.has(e.key)) return;
  pressedKeys.add(e.key);
  if (e.key === ' ') stopManualCmd();
  else startManualCmd(KEY_MAP[e.key]);
}, {passive:false});

document.addEventListener('keyup', (e) => {
  if (KEY_MAP[e.key]) {
    e.preventDefault();
    pressedKeys.delete(e.key);
    // Si se sueltan todas las teclas de movimiento, enviar stop
    const movKeys = ['ArrowUp','ArrowDown','ArrowLeft','ArrowRight'];
    const anyMov  = movKeys.some(k => pressedKeys.has(k));
    if (!anyMov && e.key !== ' ') stopManualCmd();
  }
}, {passive:false});

// ════════════════════════════════════════════════════════════
// Iniciar
// ════════════════════════════════════════════════════════════
log('Iniciando sistema...', 'info');
connect();
</script>
</body>
</html>
)html2";

// =============================================================================
// HILO DE BROADCAST — Sincronizado con los 33-34 FPS reales de la cámara
// =============================================================================

// ── Set de conexiones WebSocket activas (para broadcast manual) ───────────────
std::set<crow::websocket::connection*> ws_connections;
std::mutex ws_connections_mutex;

void broadcast_loop(crow::SimpleApp& /*app*/, SharedState& state,
                    std::atomic<bool>& running) {
    uint64_t last_broadcast_frame=std::numeric_limits<uint64_t>::max();
    while (running) {
        std::this_thread::sleep_for(
            std::chrono::milliseconds(UI_BROADCAST_PERIOD_MS));

        // Sin navegador no se construye ni copia el JSON de imágenes.
        if(state.ui_client_count.load(std::memory_order_relaxed)==0) continue;

        // Leer estado — swap para evitar copiar strings grandes dos veces
        std::string b64_orig, b64_proc;
        LineResult   line;
        VisionTiming timing;
        float        fps;
        uint64_t     frame_sequence;
        bool         cam_ok, motor_ok;
        bool         vision_test_enabled;
        float        vision_base_rpm, vision_delta_rpm, vision_control_error_norm;
        float        pid_r_norm = 0.0f, pid_y_norm = 0.0f, pid_ff_rpm = 0.0f;
        float        vision_recovery_yaw_deg;
        int          vision_recovery_direction, vision_recovery_phase;
        bool         vision_lost_turn_boost;
        float        speed_ref_m1_rpm, speed_ref_m2_rpm, manual_speed_rpm;
        PositionControlSettings position_control;
        int velocity_loop = 0;
        bool hub_in_pi = false;
        std::string speed_loop_status;
        MotorTelemetry motor_telemetry;
        bool curve_memory_enabled, odometry_ready;
        std::string curve_memory_status;
        float curve_memory_elapsed_s, curve_memory_yaw_deg;
        SharedState::PlaybackStatus playback;

        {
            std::lock_guard<std::mutex> lk(state.mtx);
            frame_sequence = state.frame_sequence;
            // La cámara y el broadcast no tienen por qué despertar exactamente
            // al mismo tiempo. No copiar ni reenviar dos veces el mismo cuadro.
            if(frame_sequence==last_broadcast_frame) continue;
            b64_orig  = state.frame_original_b64;   // copia necesaria (WS la consume)
            b64_proc  = state.frame_processed_b64;
            playback  = state.playback;
            line      = state.line;
            timing    = state.timing;
            fps       = state.fps;
            cam_ok    = state.cam_connected;
            motor_ok  = state.motor_connected;
            vision_test_enabled = state.vision_test_enabled;
            vision_base_rpm = state.vision_base_rpm;
            vision_delta_rpm = state.vision_delta_rpm;
            vision_control_error_norm = state.vision_control_error_norm;
            pid_r_norm = state.pid_r_norm; pid_y_norm = state.pid_y_norm; pid_ff_rpm = state.pid_ff_rpm;
            vision_lost_turn_boost = state.vision_lost_turn_boost;
            vision_recovery_direction = state.vision_recovery_direction;
            vision_recovery_phase = state.vision_recovery_phase;
            vision_recovery_yaw_deg = state.vision_recovery_yaw_deg;
            speed_ref_m1_rpm = state.speed_ref_m1_rpm;
            speed_ref_m2_rpm = state.speed_ref_m2_rpm;
            manual_speed_rpm = state.manual_speed_rpm;
            position_control = state.position_control;
            velocity_loop = state.velocity_loop;
            hub_in_pi = state.hub_in_pi;
            speed_loop_status = state.speed_loop_status;
            motor_telemetry = state.motor_telemetry;
            curve_memory_enabled = state.curve_memory_enabled;
            curve_memory_status = state.curve_memory_status;
            curve_memory_elapsed_s = state.curve_memory_elapsed_s;
            curve_memory_yaw_deg = state.curve_memory_yaw_deg;
            const uint64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            const auto& motor = motor_telemetry;
            odometry_ready = motor.valid && now_ms >= motor.received_ms &&
                now_ms - motor.received_ms <= MOTOR_TELEMETRY_FRESH_MS &&
                motor.driver_enabled && !motor.fault && !motor.manual_active;
        }

        if (!state.offline && (b64_orig.empty() || b64_proc.empty())) continue;

        // Barrera adicional: ningun inf/nan del detector debe romper el JSON.
        if (!line_values_finite(line)) line = LineResult{};

        // Limitar tamaño máximo del JSON — si los frames son muy grandes, skip
        // QVGA 320x240 @ q55 ≈ 4-6KB orig + 2-4KB proc → total JSON ≈ 15-25KB
        // Si supera 60KB, hay acumulación de frames viejos — descartar
        if (b64_orig.size() > 40000) b64_orig.resize(40000); // truncar en emergencia

        // Construir JSON manualmente (sin dependencias adicionales)
        std::ostringstream json;
        json << std::fixed;
        json.precision(4);

        crow::json::wvalue source;
        source["offline"] = state.offline;
        source["status"] = playback.status;
        source["paused"] = playback.paused;
        source["ended"] = playback.ended;
        source["loop"] = playback.loop;
        source["position_ms"] = playback.position_ms;
        source["duration_ms"] = playback.duration_ms;
        source["source_fps"] = playback.source_fps;
        source["fps_estimated"] = playback.fps_estimated;
        source["frame_index"] = playback.frame_index;
        source["width"] = playback.width; source["height"] = playback.height;
        json << "{" << "\"source\":" << source.dump() << ","
     << "\"frame_orig\":\"" << b64_orig << "\","
             << "\"frame_proc\":\""  << b64_proc << "\","
             << "\"fps\":"           << fps       << ","
             << "\"frame_sequence\":" << frame_sequence << ","
             << "\"receive_decode_ms\":" << timing.receive_decode_ms << ","
             << "\"preprocess_ms\":"     << timing.preprocess_ms << ","
             << "\"detection_ms\":"      << timing.detection_ms << ","
             << "\"overlay_ms\":"        << timing.overlay_ms << ","
             << "\"web_encode_ms\":"     << timing.web_encode_ms << ","
             << "\"compute_ms\":"        << timing.compute_ms << ","
             << "\"cycle_ms\":"          << timing.cycle_ms << ","
             << "\"cycle_max_ms\":"      << timing.cycle_max_ms << ","
             << "\"frame_period_ms\":"   << timing.frame_period_ms << ","
             << "\"web_payload_kb\":"    << timing.web_payload_kb << ","
             << "\"frames_total\":"      << timing.frames_total << ","
             << "\"read_failures\":"     << timing.read_failures << ","
             << "\"reconnects\":"        << timing.reconnects << ","
             << "\"cam_connected\":" << (cam_ok    ? "true" : "false") << ","
             << "\"motor_connected\":"<< (motor_ok ? "true" : "false") << ","
             << "\"line_detected\":" << (line.detected ? "true" : "false") << ",";

        if (line.detected) {
            json << "\"line_a\":"     << line.line_a    << ","
                 << "\"line_c\":"     << line.line_c    << ","
                 << "\"angle_deg\":"  << line.angle_deg  << ","
                 << "\"angle_ref\":"  << line.angle_ref  << ","
                 << "\"lateral_error_px\":"   << line.lateral_error_px   << ","
                 << "\"lateral_error_norm\":" << line.lateral_error_norm << ","
                 << "\"line_thickness_px\":" << line.line_thickness_px << ","
                 << "\"lookahead_x\":" << line.lookahead_x << ","
                 << "\"lookahead_y\":" << line.lookahead_y << ","
                 << "\"path_length_px\":" << line.path_length_px << ","
                 << "\"corner_detected\":"
                 << (line.corner_detected ? "true" : "false") << ","
                 << "\"turn_angle_deg\":" << line.turn_angle_deg << ","
                 << "\"corner_distance_px\":" << line.corner_distance_px;
            json << ",\"curve_severity\":" << line.curve_severity
                 << ",\"lookahead_used_px\":" << line.lookahead_used_px
                 << ",\"contour_score\":" << line.contour_score;
            json << ",\"hough_two_part\":"
                 << (line.hough_two_part ? "true" : "false")
                 << ",\"hough_join_x\":" << line.hough_join_x
                 << ",\"hough_join_y\":" << line.hough_join_y
                 << ",\"vec_valid\":" << (line.vec_valid ? "true" : "false")
                 << ",\"vec_angle_deg\":" << line.vec_angle_deg
                 << ",\"vec_axle_error_cm\":" << line.vec_axle_error_cm
                 << ",\"vec_near_x_cm\":" << line.vec_near_x_cm
                 << ",\"vec_near_y_cm\":" << line.vec_near_y_cm
                 << ",\"vec_far_x_cm\":" << line.vec_far_x_cm
                 << ",\"vec_far_y_cm\":" << line.vec_far_y_cm;
        } else {
            // Cuando el detector pierde la cinta, publicar el error virtual
            // que realmente recibe el PID. El equivalente en pixeles usa la
            // misma normalizacion del detector: error_norm = error_px/(W/2).
            const float displayed_error_norm = vision_control_error_norm;
            const float displayed_error_px = displayed_error_norm *
                (static_cast<float>(PROC_WIDTH) * 0.5f);
            json << "\"line_a\":0,\"line_c\":0,\"angle_deg\":0,\"angle_ref\":0,"
                 << "\"lateral_error_px\":" << displayed_error_px
                 << ",\"lateral_error_norm\":" << displayed_error_norm << ","
                 << "\"line_thickness_px\":0,"
                 << "\"lookahead_x\":0,\"lookahead_y\":0,\"path_length_px\":0,"
                 << "\"corner_detected\":false,\"turn_angle_deg\":0,"
                 << "\"corner_distance_px\":0,\"curve_severity\":0,"
                 << "\"lookahead_used_px\":" << line.lookahead_used_px
                 << ",\"contour_score\":0,\"hough_two_part\":false,"
                 << "\"hough_join_x\":0,\"hough_join_y\":0";
        }

        json << ",\"vision_test_enabled\":"
             << (vision_test_enabled ? "true" : "false")
             << ",\"controller_mode\":\""
             << position_laws::law_key(static_cast<position_laws::Law>(
                    std::clamp(position_control.position_law, 0, 4)))
             << "_posicion_" << velocity_loop_key(static_cast<VelocityLoop>(velocity_loop))
             << "_velocidad\",\"geometry_mode\":\"perspectiva_pixels_compensada\""
             << ",\"position_law\":" << position_control.position_law
             << ",\"ff_on\":" << (position_control.ff_on >= 0.5f ? 1 : 0)
             << ",\"ff_gain\":" << position_control.ff_gain
             << ",\"ff_source\":" << position_control.ff_source
             << ",\"velocity_loop\":" << velocity_loop
             << ",\"hub_in_pi\":" << (hub_in_pi ? "true" : "false")
             << ",\"speed_loop_status\":\"" << speed_loop_status << "\""
             << ",\"vision_base_rpm\":" << vision_base_rpm
             << ",\"vision_delta_rpm\":" << vision_delta_rpm
             << ",\"vision_control_error_norm\":" << vision_control_error_norm
             << ",\"pid_r_norm\":" << pid_r_norm << ",\"pid_y_norm\":" << pid_y_norm
             << ",\"pid_ff_rpm\":" << pid_ff_rpm
             << ",\"vision_lost_turn_boost\":"
             << (vision_lost_turn_boost ? "true" : "false")
             << ",\"vision_recovery_direction\":" << vision_recovery_direction
             << ",\"vision_recovery_phase\":" << vision_recovery_phase
             << ",\"vision_recovery_yaw_deg\":" << vision_recovery_yaw_deg
             << ",\"speed_ref_m1_rpm\":" << speed_ref_m1_rpm
             << ",\"speed_ref_m2_rpm\":" << speed_ref_m2_rpm
              << ",\"position_pid_kp\":" << position_control.pid_kp
              << ",\"position_pid_ki\":" << position_control.pid_ki
              << ",\"position_pid_kd\":" << position_control.pid_kd
              << ",\"position_heading_gain\":" << position_control.heading_gain
              << ",\"position_camera_axle_offset_cm\":" << position_control.camera_axle_offset_cm
              << ",\"position_max_delta_rpm\":" << position_control.max_delta_rpm
              << ",\"position_speed_limit_rpm\":" << position_control.speed_limit_rpm
               << ",\"manual_speed_rpm\":" << manual_speed_rpm
             << ",\"motor_telemetry_valid\":" << (motor_telemetry.valid ? "true" : "false")
             << ",\"motor_rpm_m1\":" << motor_telemetry.left_measured_rpm
             << ",\"motor_rpm_m2\":" << motor_telemetry.right_measured_rpm
             << ",\"motor_pwm_m1\":" << motor_telemetry.left_pwm
             << ",\"motor_pwm_m2\":" << motor_telemetry.right_pwm
             << ",\"wheel_track_cm\":" << WHEEL_TRACK_CM
             << ",\"wheel_diameter_cm\":" << WHEEL_DIAMETER_CM
             << ",\"lookahead_setting_px\":" << line.lookahead_setting_px
             << ",\"target_lateral_cm\":null"
             << ",\"target_forward_cm\":null"
             << ",\"path_length_cm\":" << (line.detected ? line.path_length_cm : 0.0f)
             << ",\"corner_distance_cm\":null"
             << ",\"reference_speed_cm_s\":" << vision_base_rpm *
                    (3.14159265358979323846f * WHEEL_DIAMETER_CM / 60.0f)
             << ",\"curve_memory_enabled\":" << (curve_memory_enabled ? "true" : "false")
             << ",\"odometry_ready\":" << (odometry_ready ? "true" : "false")
             << ",\"curve_memory_status\":\"" << curve_memory_status << "\""
             << ",\"curve_memory_elapsed_s\":" << curve_memory_elapsed_s
             << ",\"curve_memory_yaw_deg\":" << curve_memory_yaw_deg
             << "}";

        std::string msg = json.str();

        // Broadcast a todos los WebSocket clients conectados
        // Broadcast manual a todas las conexiones activas
        std::lock_guard<std::mutex> lk(ws_connections_mutex);
        bool sent=false;
        for (auto* conn : ws_connections) {
            try { conn->send_text(msg); sent=true; }
            catch (...) {}
        }
        if(sent) last_broadcast_frame=frame_sequence;
    }
}

// Canal liviano para diagnóstico y red. Emite a periodo fijo aunque se pierda
// la cámara o la telemetría; de otro modo la propia caída congelaría la gráfica
// y ocultaría precisamente el problema que se quiere diagnosticar.
void motor_sample_broadcast_loop(SharedState& state,
                                 std::atomic<bool>& running) {
    while (running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (state.ui_client_count.load(std::memory_order_relaxed) == 0) continue;

        MotorTelemetry motor;
        NetworkTelemetry network;
        LineResult line;
        uint64_t frame_sequence = 0, frame_received_ms = 0;
        bool cam_connected = false;
        float delta = 0.0f, ref1 = 0.0f, ref2 = 0.0f;
        float control_error = 0.0f, recovery_yaw = 0.0f;
        float pid_r = 0.0f, pid_y = 0.0f, pid_ff = 0.0f;
        int recovery_direction = 0, recovery_phase = 0;
        bool lost_turn_boost = false, vision_enabled = false;
        {
            std::lock_guard<std::mutex> lk(state.mtx);
            motor = state.motor_telemetry;
            network = state.network;
            line = state.line;
            frame_sequence = state.frame_sequence;
            frame_received_ms = state.frame_received_ms;
            cam_connected = state.cam_connected;
            delta = state.vision_delta_rpm;
            ref1 = state.speed_ref_m1_rpm;
            ref2 = state.speed_ref_m2_rpm;
            control_error = state.vision_control_error_norm;
            pid_r = state.pid_r_norm; pid_y = state.pid_y_norm; pid_ff = state.pid_ff_rpm;
            lost_turn_boost = state.vision_lost_turn_boost;
            recovery_direction = state.vision_recovery_direction;
            recovery_phase = state.vision_recovery_phase;
            recovery_yaw = state.vision_recovery_yaw_deg;
            vision_enabled = state.vision_test_enabled;
        }

        const float displayed_error_norm = line.detected
            ? line.lateral_error_norm : control_error;
        const float displayed_error_px = line.detected
            ? line.lateral_error_px
            : displayed_error_norm * (static_cast<float>(PROC_WIDTH) * 0.5f);
        const uint64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const uint64_t camera_age_ms = frame_received_ms > 0 && now_ms >= frame_received_ms
            ? now_ms-frame_received_ms : 999999;
        const uint64_t motor_age_ms = network.telemetry_last_rx_ms > 0 &&
            now_ms >= network.telemetry_last_rx_ms
            ? now_ms-network.telemetry_last_rx_ms : 999999;
        const uint64_t command_age_ms = network.command_last_tx_ms > 0 &&
            now_ms >= network.command_last_tx_ms
            ? now_ms-network.command_last_tx_ms : 999999;
        const bool camera_fresh = cam_connected && camera_age_ms <= 500;
        const bool motor_fresh = motor.valid && motor_age_ms <= MOTOR_TELEMETRY_FRESH_MS;
        const bool network_ok = camera_fresh && motor_fresh &&
            network.command_last_ok && command_age_ms <= 500;

        std::ostringstream json;
        json << std::fixed << std::setprecision(5)
             << "{\"type\":\"motor_sample\""
             << ",\"network_sample_ms\":" << now_ms
             << ",\"motor_telemetry_valid\":" << (motor_fresh ? "true" : "false")
             << ",\"motor_telemetry_sequence\":" << motor.sequence
             << ",\"motor_sample_ms\":" << motor.sample_ms
             << ",\"motor_encoder_m1\":" << motor.left_count
             << ",\"motor_encoder_m2\":" << motor.right_count
             << ",\"motor_rpm_m1\":" << motor.left_measured_rpm
             << ",\"motor_rpm_m2\":" << motor.right_measured_rpm
             << ",\"motor_pwm_m1\":" << motor.left_pwm
             << ",\"motor_pwm_m2\":" << motor.right_pwm
             << ",\"speed_ref_m1_rpm\":" << ref1
             << ",\"speed_ref_m2_rpm\":" << ref2
             << ",\"vision_delta_rpm\":" << delta
             << ",\"vision_control_error_norm\":" << control_error
             << ",\"pid_r_norm\":" << pid_r << ",\"pid_y_norm\":" << pid_y
             << ",\"pid_ff_rpm\":" << pid_ff
             << ",\"vision_lost_turn_boost\":"
             << (lost_turn_boost ? "true" : "false")
             << ",\"line_detected\":" << (line.detected ? "true" : "false")
             << ",\"lateral_error_px\":" << displayed_error_px
             << ",\"lateral_error_norm\":" << displayed_error_norm
             << ",\"angle_ref\":"
             << (line.detected ? line.angle_ref : 0.0f)
             << ",\"corner_detected\":" << (line.corner_detected ? "true" : "false")
             << ",\"turn_angle_deg\":" << line.turn_angle_deg
             << ",\"curve_severity\":" << line.curve_severity
             << ",\"lookahead_setting_px\":" << line.lookahead_setting_px
             << ",\"lookahead_used_px\":" << line.lookahead_used_px
             << ",\"contour_score\":" << line.contour_score
             << ",\"vec_valid\":" << (line.detected && line.vec_valid ? "true" : "false")
             << ",\"vec_angle_deg\":" << (line.detected ? line.vec_angle_deg : 0.0f)
             << ",\"vec_axle_error_cm\":" << (line.detected ? line.vec_axle_error_cm : 0.0f)
             << ",\"vec_near_x_cm\":" << line.vec_near_x_cm
             << ",\"vec_near_y_cm\":" << line.vec_near_y_cm
             << ",\"vec_far_x_cm\":" << line.vec_far_x_cm
             << ",\"vec_far_y_cm\":" << line.vec_far_y_cm
             << ",\"vision_recovery_direction\":" << recovery_direction
             << ",\"vision_recovery_phase\":" << recovery_phase
             << ",\"vision_recovery_yaw_deg\":" << recovery_yaw
             << ",\"network_camera_frames\":" << frame_sequence
             << ",\"network_command_tx\":" << network.command_tx_packets
             << ",\"network_command_failures\":" << network.command_tx_failures
             << ",\"network_telemetry_rx\":" << network.telemetry_rx_packets
             << ",\"network_telemetry_lost\":" << network.telemetry_rx_lost
             << ",\"network_telemetry_invalid\":" << network.telemetry_rx_invalid
             << ",\"network_subscription_tx\":" << network.telemetry_subscription_tx
             << ",\"network_camera_age_ms\":" << camera_age_ms
             << ",\"network_motor_age_ms\":" << motor_age_ms
             << ",\"network_command_age_ms\":" << command_age_ms
             << ",\"network_camera_fresh\":" << (camera_fresh ? "true" : "false")
             << ",\"network_motor_fresh\":" << (motor_fresh ? "true" : "false")
             << ",\"network_command_ok\":" << (network.command_last_ok ? "true" : "false")
             << ",\"vision_test_enabled\":" << (vision_enabled ? "true" : "false")
             << ",\"motor_driver_enabled\":" << (motor.driver_enabled ? "true" : "false")
             << ",\"motor_fault\":" << (motor.fault ? "true" : "false")
             << ",\"motor_manual_active\":" << (motor.manual_active ? "true" : "false")
             << ",\"network_ok\":" << (network_ok ? "true" : "false") << "}";

        const std::string msg = json.str();
        {
            std::lock_guard<std::mutex> lk(ws_connections_mutex);
            for (auto* conn : ws_connections) {
                try { conn->send_text(msg); }
                catch (...) {}
            }
        }
    }
}

// =============================================================================
// CONTROL DE SEGUIMIENTO POR ERROR LATERAL Y ANGULAR (SIN PURE PURSUIT)
// La salida sigue siendo Vbase +/- deltaV; los RST viven en la ESP.
// =============================================================================
void vision_control_loop(UdpController& udp, SpeedOutput& speed,
                         SharedState& state, std::atomic<bool>& running) {
    using clock = std::chrono::steady_clock;
    bool was_enabled = false;
    uint64_t last_controlled_frame = 0, playback_epoch = 0;
    CoordinadorPosicion controller;   // leyes 0-3 (controladores/)
    pose_lqr::Controller pose;          // LQR de pose (ley 4): camara + encoders
    auto last_controller_step = clock::now();
    while (running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(VISION_TEST_PERIOD_MS));
        // Conserva la proteccion contra una orden automatica despues de STOP.
        std::lock_guard<std::mutex> command_lock(state.command_mtx);
        const auto now = clock::now();
        const uint64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch()).count();
        LineResult line;
        MotorTelemetry motor;
        SharedState::PlaybackStatus playback;
        bool enabled = false, camera_ok = false;
        uint64_t frame_sequence = 0, frame_received_ms = 0;
        PositionControlSettings position_control;
        {
            std::lock_guard<std::mutex> lk(state.mtx);
            enabled = state.vision_test_enabled;
            camera_ok = state.cam_connected;
            line = state.line;
            motor = state.motor_telemetry;
            playback = state.playback;
            frame_sequence = state.frame_sequence;
            frame_received_ms = state.frame_received_ms;
            position_control = state.position_control;
            state.curve_memory_enabled = false;
            state.curve_memory_status = "BUSCANDO HACIA EL ULTIMO LADO VISTO";
            state.curve_memory_elapsed_s = state.curve_memory_yaw_deg = 0.0f;
        }
        if (state.offline && playback.epoch != playback_epoch) {
            playback_epoch = playback.epoch;
            controller.reset(); pose.reset();
            last_controller_step = now;
        }
        if (!enabled) {
            // STOP ya se envio desde el mando; no pisar una orden manual posterior.
            // Con el PI del PC, el PWM de las ruedas lo pone el PC: llevarlo a cero.
            if (was_enabled && speed.hub_in_pi_mode()) speed.stop_motors();
            was_enabled = false;
            controller.reset(); pose.reset();
            {
                std::lock_guard<std::mutex> lk(state.mtx);
                state.vision_recovery_direction = 0;
                state.vision_recovery_phase = 0;
                state.vision_recovery_yaw_deg = 0.0f;
            }
            last_controller_step = now;
            last_controlled_frame = frame_sequence;
            continue;
        }
        if (!was_enabled) {
            controller.reset(); pose.reset();
            was_enabled = true;
            std::cout << "[ControlVision] "
                      << position_laws::law_name(static_cast<position_laws::Law>(
                             std::clamp(position_control.position_law, 0, 4)))
                      << " + " << velocity_loop_name(speed.selected())
                      << ": Vbase=" << position_control.speed_limit_rpm
                      << " RPM, activo hasta STOP\n";
        }
        // En modo PI el hub esta en "identificacion" y por eso reporta
        // manual_active = true; no es un mando manual.
        const bool manual_esp = !state.offline && motor.valid &&
            motor.manual_active && !speed.hub_in_pi_mode();
        if (manual_esp) {
            {
                std::lock_guard<std::mutex> lk(state.mtx);
                state.vision_test_enabled = false;
                state.vision_base_rpm = state.vision_delta_rpm = 0.0f;
                state.vision_control_error_norm = 0.0f;
                state.vision_lost_turn_boost = false;
                state.vision_recovery_direction = 0;
                state.vision_recovery_phase = 0;
                state.vision_recovery_yaw_deg = 0.0f;
                state.speed_ref_m1_rpm = state.speed_ref_m2_rpm = 0.0f;
            }
            controller.reset(); pose.reset();
            was_enabled = false;
            speed.set_references(0.0f,0.0f);
            std::cout << "[ControlVision] Mando manual ESP\n";
            continue;
        }
        camera_ok = state.offline
            ? (playback.frame_index > 0 && !playback.ended)
            : camera_ok;
        const bool new_frame = frame_sequence != last_controlled_frame;
        const bool frame_fresh = state.offline ||
            (frame_received_ms > 0 && now_ms >= frame_received_ms &&
             now_ms-frame_received_ms <= VISION_FRESH_MS);

        // Mientras un cuadro todavía es reciente no se reutiliza. Si el flujo
        // queda congelado, ya no se ordena STOP: se trata como pérdida de línea
        // y se reenvía periódicamente la búsqueda hacia el último lado visto.
        const bool pose_law = position_control.position_law ==
            static_cast<int>(position_laws::Law::LqrPose);
        // El LQR de pose corre en CADA periodo (la odometria avanza con cada muestra
        // del hub aunque no llegue un cuadro nuevo).
        if (camera_ok && frame_fresh && !new_frame && !pose_law) continue;
        if (new_frame) last_controlled_frame = frame_sequence;
        LineResult control_line = line;
        if (camera_ok && !frame_fresh) {
            control_line.detected = false;
            control_line.scene_obscured = false;
        }
        const float controller_dt = std::chrono::duration<float>(
            now-last_controller_step).count();
        last_controller_step=now;
        const bool motor_fresh = motor.valid && motor.cpr > 0 &&
            motor.received_ms > 0 && now_ms >= motor.received_ms &&
            now_ms-motor.received_ms <= MOTOR_TELEMETRY_FRESH_MS;
        if (pose_law) {
            // ── LQR de pose (x, y, theta): cámara + encoders, sin Kalman (pose_lqr.h)
            const double v_ref = position_laws::rpm_to_mps(std::clamp(
                position_control.speed_limit_rpm, VISION_SPEED_MIN_RPM, VISION_SPEED_MAX_RPM));
            const bool use_frame = new_frame && camera_ok && frame_fresh;
            // Ley 4: su feedforward es omega_r = v*kappa (kappa de la memoria de
            // camino). El interruptor comun "FF ACTIVO" lo apaga (kappa_ff = 0).
            pose_lqr::Params pose_params = position_control.lqr_pose;
            if (position_control.ff_on < 0.5f) pose_params.kappa_ff = 0.0;
            const auto out = pose.step(now_ms, motor_fresh ? &motor : nullptr,
                                       use_frame ? &control_line : nullptr, frame_received_ms,
                                       v_ref, VISION_TEST_PERIOD_MS / 1000.0,
                                       std::clamp<double>(controller_dt, 0.005, 0.2),
                                       pose_params);
            {
                std::lock_guard<std::mutex> lk(state.mtx);
                state.vision_base_rpm = 0.5f * (out.left_rpm + out.right_rpm);
                state.vision_delta_rpm = 0.5f * (out.left_rpm - out.right_rpm);
                state.vision_control_error_norm = out.ey / 0.024f;
                state.vision_lost_turn_boost = false;
                state.vision_recovery_direction = out.searching ? 1 : 0;
                state.vision_recovery_phase = out.phase;
                state.vision_recovery_yaw_deg = out.eth * 57.29578f;
                state.speed_ref_m1_rpm = out.left_rpm;
                state.speed_ref_m2_rpm = out.right_rpm;
                state.curve_memory_status = out.status;
            }
            // >>> SALIDA A MOTORES (ley 4, LQR de pose): out.left_rpm / out.right_rpm
            speed.set_references(out.left_rpm, out.right_rpm);
            continue;
        }
        if (position_control.error_source >= 0.5f && control_line.detected && control_line.vec_valid) {
            // ── Error con DOS vectores (two_vector.h): angulo = el de v3 = v2 - v1 y
            // error lateral = cruce de la recta de v3 a vec_point_cm delante del eje,
            // con la misma normalizacion de la imagen (1 = medio ancho del suelo, 4 cm).
            TwoVector tv;
            tv.valid = true;
            tv.near_x = control_line.vec_near_x_cm; tv.near_y = control_line.vec_near_y_cm;
            tv.phi_deg = control_line.vec_angle_deg;
            const double x_cm = two_vector_lateral_at(tv, position_control.vec_point_cm);
            control_line.lateral_error_norm = std::clamp(
                static_cast<float>(x_cm / (PERSPECTIVE_GROUND_WIDTH_CM * 0.5)), -1.5f, 1.5f);
            control_line.angle_ref = control_line.vec_angle_deg;
        }
        const auto command = controller.step(
            control_line,camera_ok,controller_dt,position_control,
            motor_fresh ? &motor : nullptr);
        {
            std::lock_guard<std::mutex> lk(state.mtx);
            state.vision_base_rpm = command.base_rpm;
            state.vision_delta_rpm = command.delta_rpm;
            state.vision_control_error_norm = command.control_error_norm;
            state.pid_r_norm = controller.pid_r_;
            state.pid_y_norm = controller.pid_y_;
            state.pid_ff_rpm = controller.pid_ff_rpm_;
            state.vision_lost_turn_boost = command.lost_turn_boost;
            state.vision_recovery_direction = command.recovery_direction;
            state.vision_recovery_phase = command.recovery_phase;
            state.vision_recovery_yaw_deg = command.recovery_yaw_deg;
            state.speed_ref_m1_rpm = command.left_rpm;
            state.speed_ref_m2_rpm = command.right_rpm;
        }
        // >>> SALIDA A MOTORES (leyes 0-3: PID, TS, Mamdani, LQR): RPM de cada rueda
        speed.set_references(command.left_rpm,command.right_rpm);
    }
    speed.stop_motors();
    udp.send_speed_references(0.0f,0.0f,state);
}


// =============================================================================
// DETECCIÓN AUTOMÁTICA DE IP DE LA CÁMARA
// Consulta /camIP al ESP32 Motor, prueba cada IP con :81/stream
// =============================================================================
std::string detectCamIP() {
    std::cout << "[CamDetect] Buscando cámara en la red...\n";

    // Construir URL para consultar lista de clientes del AP
    std::string url = std::string("http://") + MOTOR_ESP_IP + "/camIP";

    // Usar socket simple para hacer GET HTTP
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2,2), &wsa) != 0) {
        std::cout << "[CamDetect] No se pudo inicializar Winsock\n";
        return std::string(CAM_STREAM_URL);
    }

    struct addrinfo hints{}, *res = nullptr;
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(MOTOR_ESP_IP, "80", &hints, &res) != 0) {
        std::cout << "[CamDetect] No se pudo contactar ESP32 Motor\n";
        WSACleanup();
        return std::string(CAM_STREAM_URL);
    }

    SOCKET s = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (s == INVALID_SOCKET) {
        freeaddrinfo(res);
        WSACleanup();
        std::cout << "[CamDetect] No se pudo crear el socket de consulta\n";
        return std::string(CAM_STREAM_URL);
    }

    DWORD http_timeout_ms = 1000;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, (char*)&http_timeout_ms, sizeof(http_timeout_ms));
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, (char*)&http_timeout_ms, sizeof(http_timeout_ms));

    if (connect(s, res->ai_addr, (int)res->ai_addrlen) != 0) {
        closesocket(s); freeaddrinfo(res);
        std::cout << "[CamDetect] Sin conexión al Motor, usando IP por defecto\n";
        WSACleanup();
        return std::string(CAM_STREAM_URL);
    }

    std::string req = "GET /camIP HTTP/1.0\r\nHost: " + std::string(MOTOR_ESP_IP) + "\r\n\r\n";
    send(s, req.c_str(), (int)req.size(), 0);

    char buf[1024] = {};
    int total = 0, r = 0;
    while ((r = recv(s, buf + total, sizeof(buf)-total-1, 0)) > 0) total += r;
    closesocket(s); freeaddrinfo(res);

    std::string resp(buf);
    // Extraer body JSON (después del doble \r\n)
    auto pos = resp.find("\r\n\r\n");
    if (pos == std::string::npos) {
        WSACleanup();
        return std::string(CAM_STREAM_URL);
    }
    std::string body = resp.substr(pos + 4);

    // Parsear IPs del array JSON ["192.168.4.2","192.168.4.3"]
    std::vector<std::string> ips;
    size_t i = 0;
    while ((i = body.find('"', i)) != std::string::npos) {
        size_t j = body.find('"', i+1);
        if (j == std::string::npos) break;
        std::string ip = body.substr(i+1, j-i-1);
        if (ip.find("192.168.4.") != std::string::npos && ip != "192.168.4.1")
            ips.push_back(ip);
        i = j+1;
    }

    // Probar cada IP en puerto 81
    for (auto& ip : ips) {
        struct addrinfo *res2 = nullptr;
        if (getaddrinfo(ip.c_str(), "81", &hints, &res2) != 0) continue;
        SOCKET s2 = socket(res2->ai_family, res2->ai_socktype, res2->ai_protocol);
        // Timeout 1 segundo
        DWORD tv = 1000;
        setsockopt(s2, SOL_SOCKET, SO_RCVTIMEO, (char*)&tv, sizeof(tv));
        setsockopt(s2, SOL_SOCKET, SO_SNDTIMEO, (char*)&tv, sizeof(tv));
        bool ok = (connect(s2, res2->ai_addr, (int)res2->ai_addrlen) == 0);
        closesocket(s2); freeaddrinfo(res2);
        if (ok) {
            std::string found = "http://" + ip + ":81/stream";
            std::cout << "[CamDetect] Cámara encontrada en: " << found << "\n";
            WSACleanup();
            return found;
        }
    }

    WSACleanup();
    std::cout << "[CamDetect] No se detectó cámara; se usará la IP por defecto y se reintentará\n";
    return std::string(CAM_STREAM_URL);
}

// =============================================================================
// MAIN
// =============================================================================

#ifdef _WIN32
int wmain(int argc, wchar_t** wide_argv) {
    // OpenCV/FFmpeg y u8path reciben UTF-8, tambien en rutas con tildes.
    std::wstring_convert<std::codecvt_utf8_utf16<wchar_t>> converter;
    std::vector<std::string> arguments;
    std::vector<char*> pointers;
    for (int i=0;i<argc;++i) arguments.push_back(converter.to_bytes(wide_argv[i]));
    for (auto& arg:arguments) pointers.push_back(arg.data());
    char** argv=pointers.data();
#else
int main(int argc, char** argv) {
#endif
    RunOptions options;
    try { options=parse_run_options(argc,argv); }
    catch (const std::exception& ex) {
        std::cerr << "[Inicio] " << ex.what() << "\n"; return 2;
    }
#ifdef ROBOTVISION_OFFLINE_ONLY
    if (!options.offline && !options.help) {
        std::cerr << "VideoGuardado requiere --video \"archivo.mp4\". Hardware bloqueado.\n";
        return 2;
    }
#endif
    if (options.help) {
        std::cout << "RobotVision [--video \"archivo.mp4\"] [--port 8082]\n"
                     "Sin argumentos: carro en 8081. Con --video: SOLO prueba local, sin motores.\n";
        return 0;
    }
    std::cout << "=============================================================\n"
              << "  ROBOT VISION — Control Center\n"
              << "  Servidor: http://localhost:" << options.port << "\n"
              << "  Fuente: " << (options.offline ? options.video : CAM_STREAM_URL) << "\n"
              << "  Modo: " << (options.offline ? "VIDEO GUARDADO - MOTORES BLOQUEADOS" : "CARRO REAL") << "\n"
              << "=============================================================\n";

    // ── Estado compartido ──────────────────────────────────────────────────────
    SharedState state(options.offline);
    state.vision_test_enabled = false; // Estudio primero: tampoco calcular movimiento al abrir el AVI.
    state.curve_memory_enabled = false;

    // ── Módulo UDP ─────────────────────────────────────────────────────────────
    UdpController udp(options.offline);
    if (!udp.init()) {
        std::cerr << "[WARN] UDP no disponible. Los comandos de motor no funcionarán.\n";
    }
    // Últimas constantes y selección guardadas (robotvision_controladores.json)
    {
        std::string report;
        load_controller_settings(state, &report);
        std::cout << "[Ajustes] " << report << "\n";
        load_mamdani_fis(&report);
        std::cout << "[Mamdani] " << report << "\n";
    }
    // Lazo de velocidad elegible (RST del hub o PI en el PC)
    SpeedOutput speed(udp, state);
    speed.select(static_cast<VelocityLoop>(state.velocity_loop));
    speed.start();

    // ── Detección automática de IP de la cámara ────────────────────────────────
    std::string cam_url = options.offline ? options.video : detectCamIP();
    std::cout << "[CamDetect] URL stream: " << cam_url << "\n";

    // ── Módulo de visión ───────────────────────────────────────────────────────
    VisionModule vision(state, cam_url, options.offline ? CameraUrlProvider{} :
        CameraUrlProvider{[]() { return detectCamIP(); }});
    vision.start();

    // ── Servidor Crow ──────────────────────────────────────────────────────────
    crow::SimpleApp app;
    std::atomic<bool> running{true};


    // Estudio: los mismos pixeles/parametros que consume el detector. Sin mandos.
    const auto study_response=[]() {
        crow::response response(200,image_study_page());
        response.add_header("Content-Type","text/html; charset=utf-8");
        response.add_header("Cache-Control","no-store");
        return response;
    };
    const auto video_response=[]() {
        crow::response response(200,video_analysis_page());
        response.add_header("Content-Type","text/html; charset=utf-8");
        response.add_header("Cache-Control","no-store");
        return response;
    };
    CROW_ROUTE(app,"/analisis")(study_response);
    CROW_ROUTE(app,"/api/analysis")([&]() {
        const uint64_t now=std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const uint64_t previous=state.analysis_requested_until_ms.exchange(now+1500);
        std::string study; bool refresh_study=false;
        crow::json::wvalue meta;
        { std::lock_guard<std::mutex> lock(state.mtx);
          study=state.analysis_json;
          refresh_study=state.offline && (state.playback.paused || state.playback.ended) &&
              state.analysis_frame_sequence!=state.frame_sequence;
          meta["offline"]=state.offline; meta["status"]=state.playback.status;
          meta["paused"]=state.playback.paused; meta["ended"]=state.playback.ended;
          meta["loop"]=state.playback.loop; meta["position_ms"]=state.playback.position_ms;
          meta["duration_ms"]=state.playback.duration_ms; meta["source_fps"]=state.playback.source_fps;
          meta["cam_connected"]=state.cam_connected;
          meta["preprocess_ms"]=state.timing.preprocess_ms;
          meta["compute_ms"]=state.timing.compute_ms;
        }
        if(previous<=now || refresh_study) vision.request_reprocess(); // Incluye el primer cuadro pausado.
        crow::response response(200,"{\"source\":"+meta.dump()+",\"study\":"+
                                (study.empty() ? "null":study)+"}");
        response.add_header("Content-Type","application/json");
        response.add_header("Cache-Control","no-store");
        return response;
    });
    CROW_ROUTE(app,"/api/analysis/settings").methods(crow::HTTPMethod::Post)(
        [&](const crow::request& req) {
        auto doc=crow::json::load(req.body);
        if(!doc || !doc.has("name") || !doc.has("value"))
            return crow::response(400,"Parametro incompleto");
        try {
            const std::string name=doc["name"].s();
            const double value=doc["value"].d();
            static const std::set<std::string> allowed={
                "roi_top","roi_bottom","threshold","threshold_mode","gamma_x100","equalization",
                "contrast","blur","closing","opening","study_reset"};
            if(!allowed.count(name) || !std::isfinite(value) || std::floor(value)!=value ||
               value<0 || value>1000) return crow::response(400,"Parametro no valido");
            std::lock_guard<std::mutex> command_lock(state.command_mtx);
            { std::lock_guard<std::mutex> lock(state.mtx);
              if(!state.offline && state.vision_test_enabled)
                  return crow::response(409,"Deten la prueba de seguimiento antes de ajustar la vision");
            }
            vision.set_image_setting(name,static_cast<int>(value)); vision.request_reprocess();
            return crow::response(200,"OK");
        } catch(...) {return crow::response(400,"Parametro no valido");}
    });
    CROW_ROUTE(app,"/api/analysis/playback").methods(crow::HTTPMethod::Post)(
        [&](const crow::request& req) {
        if(!state.offline) return crow::response(409,"Solo disponible con video guardado");
        auto doc=crow::json::load(req.body);
        if(!doc || !doc.has("action")) return crow::response(400,"Falta accion");
        try {
            const std::string action=doc["action"].s();
            static const std::set<std::string> allowed={"play","pause","step","restart","loop_on","loop_off"};
            if(!allowed.count(action)) return crow::response(400,"Accion no valida");
            vision.playback_command(action); return crow::response(200,"OK");
        } catch(...) {return crow::response(400,"Accion no valida");}
    });


    // Ruta: página principal
    CROW_ROUTE(app, "/")([&]() {
        if(options.offline) return video_response();
        std::string full_html = HTML_PAGE;
        size_t port_pos = full_html.find("__WEB_SERVER_PORT__");
        if (port_pos != std::string::npos)
            full_html.replace(port_pos, 19, std::to_string(options.port));
        // Reemplazar placeholder de URL de cámara con la URL detectada dinámicamente
        size_t pos = full_html.find("__CAM_STREAM_URL__");
        if (pos != std::string::npos)
            full_html.replace(pos, 18, options.offline ? "" : cam_url);
        // Modo visible desde el primer render, antes de recibir un fotograma.
        const auto mode_pos=full_html.find("__OFFLINE_MODE__");
        if (mode_pos!=std::string::npos)
            full_html.replace(mode_pos,16,options.offline ? "true" : "false");
        crow::response response(200, full_html);
        response.add_header("Cache-Control",
                            "no-store, no-cache, must-revalidate, max-age=0");
        response.add_header("Pragma", "no-cache");
        response.add_header("Expires", "0");
        return response;
    });

    // Ruta: WebSocket
    CROW_WEBSOCKET_ROUTE(app, "/ws")
        .onopen([&state](crow::websocket::connection& conn) {
            std::cout << "[WS] Cliente conectado: " << &conn << "\n";
            std::lock_guard<std::mutex> lk(ws_connections_mutex);
            ws_connections.insert(&conn);
            state.ui_client_count.store(
                static_cast<uint32_t>(ws_connections.size()),
                std::memory_order_relaxed);
        })
        .onclose([&state](crow::websocket::connection& conn, const std::string&, uint16_t /*code*/) {
            std::cout << "[WS] Cliente desconectado: " << &conn << "\n";
            std::lock_guard<std::mutex> lk(ws_connections_mutex);
            ws_connections.erase(&conn);
            state.ui_client_count.store(
                static_cast<uint32_t>(ws_connections.size()),
                std::memory_order_relaxed);
        })
        .onmessage([&](crow::websocket::connection& conn,
                       const std::string& data, bool /*is_binary*/) {
            std::lock_guard<std::mutex> command_lock(state.command_mtx);
            // Parsear JSON simple del cliente
            // Esperamos: {"type":"cmd","cmd":"forward"}
            //         o: {"type":"param","param":"threshold","value":75}

            // Buscar "type"
            auto find_str = [&](const std::string& key) -> std::string {
                std::string search = "\"" + key + "\":\"";
                auto pos = data.find(search);
                if (pos == std::string::npos) return "";
                pos += search.size();
                auto end = data.find('"', pos);
                return data.substr(pos, end - pos);
            };
            auto find_int = [&](const std::string& key) -> int {
                std::string search = "\"" + key + "\":";
                auto pos = data.find(search);
                if (pos == std::string::npos) return -1;
                pos += search.size();
                return std::stoi(data.substr(pos));
            };
            auto find_float = [&](const std::string& key) -> float {
                std::string search = "\"" + key + "\":";
                auto pos = data.find(search);
                if (pos == std::string::npos)
                    return std::numeric_limits<float>::quiet_NaN();
                pos += search.size();
                return std::stof(data.substr(pos));
            };

            std::string type = find_str("type");

            // Guarda en disco el estado actual (se llama tras cada cambio).
            auto save_settings = [&](std::string* error) {
                std::string json;
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    json = serialize_controller_settings(state);
                }
                return write_controller_settings(json, error);
            };
            // Algunas ramas preparan el JSON con el bloqueo tomado; se escribe
            // al final, ya sin bloqueo.
            std::string json_to_save;

            if (type == "playback") {
                if (state.offline) vision.playback_command(find_str("action"));
            } else if (type == "cmd") {
                if (state.offline) return; // Ni botones, ni teclado, ni WS manual.
                std::string cmd = find_str("cmd");
                if (!cmd.empty()) {
                    {
                        std::lock_guard<std::mutex> lk(state.mtx);
                        state.vision_test_enabled = false;
                        state.vision_base_rpm = 0.0f;
                        state.vision_control_error_norm = 0.0f;
                        state.vision_lost_turn_boost = false;
                        if (cmd == "stop") {
                            state.vision_delta_rpm = 0.0f;
                            state.speed_ref_m1_rpm = 0.0f;
                            state.speed_ref_m2_rpm = 0.0f;
                        }
                    }
                    if (cmd == "stop") {
                        speed.stop_motors();
                    } else {
                        // El mando manual usa siempre el RST del hub.
                        std::string message;
                        if (!speed.prepare_for_manual(message)) {
                            conn.send_text("{\"type\":\"controller_message\",\"ok\":false,\"text\":\"" +
                                           message + "\"}");
                            return;
                        }
                    }
                    udp.send_command(cmd, state);
                }
            } else if (type == "controller_select") {
                const int position = find_int("position");
                const int velocity = find_int("velocity");
                bool running_now = false;
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    running_now = state.vision_test_enabled;
                }
                if (running_now) {
                    conn.send_text("{\"type\":\"controller_message\",\"ok\":false,"
                                   "\"text\":\"Deten el seguidor antes de cambiar de controlador.\"}");
                    return;
                }
                if (position < 0 || position > 4 || velocity < 0 || velocity > 1 ||
                    (state.offline && velocity != 0)) {
                    conn.send_text("{\"type\":\"controller_message\",\"ok\":false,"
                                   "\"text\":\"Seleccion de controlador no valida.\"}");
                    return;
                }
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    state.position_control.position_law = position;
                    state.velocity_loop = velocity;
                }
                speed.select(static_cast<VelocityLoop>(velocity));
                if (velocity == 0 && speed.hub_in_pi_mode()) {
                    // Volver al RST de inmediato (el PI solo entra al activar
                    // el seguidor, para que el mando manual siga disponible).
                    std::string message;
                    speed.prepare_for_vision(message);
                }
                std::ostringstream reply;
                reply << "{\"type\":\"controller_selected\",\"position\":" << position
                      << ",\"velocity\":" << velocity
                      << ",\"position_name\":\""
                      << position_laws::law_name(static_cast<position_laws::Law>(position))
                      << "\",\"velocity_name\":\""
                      << velocity_loop_name(static_cast<VelocityLoop>(velocity)) << "\"}";
                conn.send_text(reply.str());
                save_settings(nullptr);
            } else if (type == "vision_test") {
                const bool enable = find_int("enabled") == 1;
                if (enable && !state.offline) {
                    // Poner el hub en el modo del lazo de velocidad elegido
                    // ANTES de habilitar el seguidor.
                    std::string message;
                    if (!speed.prepare_for_vision(message)) {
                        conn.send_text("{\"type\":\"controller_message\",\"ok\":false,\"text\":\"" +
                                       message + "\"}");
                        return;
                    }
                    if (!message.empty())
                        conn.send_text("{\"type\":\"controller_message\",\"ok\":true,\"text\":\"" +
                                       message + "\"}");
                }
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    state.vision_test_enabled = enable;
                    if (!enable) {
                        state.vision_base_rpm = 0.0f;
                        state.vision_delta_rpm = 0.0f;
                        state.vision_control_error_norm = 0.0f;
                        state.vision_lost_turn_boost = false;
                        state.speed_ref_m1_rpm = 0.0f;
                        state.speed_ref_m2_rpm = 0.0f;
                    }
                }
                if (!enable) {
                    speed.stop_motors();
                    udp.send_speed_references(0.0f, 0.0f, state);
                }
            } else if (type == "param") {
                std::string param = find_str("param");
                int val = find_int("value");
                if (val >= 0) {
                    if      (param == "threshold") vision.set_threshold(val);
                    else if (param == "contrast")  vision.set_local_contrast(val);
                    else if (param == "closing")   vision.set_closing(val);
                    else if (param == "opening")   vision.set_opening(val);
                    else if (param == "min_area")  vision.set_min_line_area(val);
                    else if (param == "min_thickness") vision.set_min_line_thickness(val);
                    else if (param == "lookahead_px") vision.set_lookahead(val);
                    else if (param == "roi_top" || param == "roi_bottom" ||
                             param == "blur" || param == "gamma_x100" ||
                             param == "equalization" || param == "threshold_mode")
                        vision.set_image_setting(param,val);
                    else if (param == "curve_memory") {
                        std::lock_guard<std::mutex> lk(state.mtx);
                        state.curve_memory_enabled = false; // No se habilita memoria con este controlador.
                    }

                    vision.request_reprocess();
                }
            } else if (type == "position_settings") {
                const float kp = find_float("kp");
                const float ki = find_float("ki");
                const float kd = find_float("kd");
                const float heading = find_float("heading");
                const float offset = find_float("offset");
                const bool valid =
                    std::isfinite(kp) && kp >= 0.0f && kp <= 500.0f &&
                    std::isfinite(ki) && ki >= 0.0f && ki <= 200.0f &&
                    std::isfinite(kd) && kd >= 0.0f && kd <= 50.0f &&
                    std::isfinite(heading) && heading >= 0.0f && heading <= 10.0f &&
                    std::isfinite(offset) && offset >= 0.0f && offset <= 10.0f;
                if (!valid) {
                    conn.send_text("{\"type\":\"position_settings_rejected\"}");
                    return;
                }
                {
                    // Todas las constantes cambian juntas bajo el mismo bloqueo.
                    std::lock_guard<std::mutex> lk(state.mtx);
                    state.position_control.pid_kp = kp;
                    state.position_control.pid_ki = ki;
                    state.position_control.pid_kd = kd;
                    state.position_control.heading_gain = heading;
                    state.position_control.camera_axle_offset_cm = offset;
                }
                std::ostringstream confirmation;
                confirmation << "{\"type\":\"position_settings_applied\","
                             << "\"kp\":" << kp << ','
                             << "\"ki\":" << ki << ','
                             << "\"kd\":" << kd << ','
                             << "\"heading\":" << heading << ','
                             << "\"offset\":" << offset << '}';
                conn.send_text(confirmation.str());
                save_settings(nullptr);
            } else if (type == "position_param") {
                const std::string param = find_str("param");
                const float value = find_float("value");
                if (!std::isfinite(value)) return;
                std::lock_guard<std::mutex> lk(state.mtx);
                if (param == "max_delta_rpm" && value >= 0.0f && value <= VISION_TEST_MAX_RPM)
                    state.position_control.max_delta_rpm = value;
                else if (param == "speed_limit_rpm" &&
                         value >= VISION_SPEED_MIN_RPM &&
                         value <= VISION_SPEED_MAX_RPM)
                    state.position_control.speed_limit_rpm = value;
                else if (param == "manual_speed_rpm" &&
                         value >= MANUAL_SPEED_MIN_RPM &&
                         value <= MANUAL_SPEED_MAX_RPM)
                    state.manual_speed_rpm = value;
                else
                    return;
                json_to_save = serialize_controller_settings(state);
            } else if (type == "get_params") {
                std::string schema;
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    schema = params_schema_json(state);
                }
                conn.send_text(schema);
            } else if (type == "controller_params") {
                // Constantes de TS, Mamdani, LQR o PI: se validan TODAS antes
                // de tocar el estado y se aplican juntas (en vivo).
                const std::string group = find_str("group");
                std::vector<std::pair<const TunableParam*, float>> updates;
                for (const auto& p : tunable_params()) {
                    if (group != p.group) continue;
                    const float v = json_number(data, p.key);
                    if (std::isnan(v)) continue;
                    if (!std::isfinite(v) || v < p.min || v > p.max) {
                        conn.send_text(std::string("{\"type\":\"controller_params_rejected\",\"text\":\"") +
                                       p.key + " fuera de rango\"}");
                        return;
                    }
                    updates.emplace_back(&p, v);
                }
                if (updates.empty()) {
                    conn.send_text("{\"type\":\"controller_params_rejected\",\"text\":\"grupo sin valores\"}");
                    return;
                }
                std::string values, lqr_k, lqr_pose_k;
                {
                    std::lock_guard<std::mutex> lk(state.mtx);
                    for (const auto& [p, v] : updates) p->ref(state) = v;
                    values = group_values_json(state, group);
                    lqr_k = lqr_gain_text(state);
                    lqr_pose_k = lqr_pose_gain_text(state);
                }
                std::string error;
                const bool saved = save_settings(&error);
                std::cout << "[Ajustes] " << tunable_group_name(group) << ": " << values
                          << (saved ? " (guardado)" : " (sin guardar: " + error + ")") << "\n";
                conn.send_text(std::string("{\"type\":\"controller_params_applied\",\"group\":\"") +
                               group + "\",\"group_name\":\"" + tunable_group_name(group) +
                               "\",\"values\":" + values + ",\"lqr_k\":\"" + lqr_k +
                               "\",\"lqr_pose_k\":\"" + lqr_pose_k +
                               "\",\"saved\":" + (saved ? "true" : "false") +
                               ",\"error\":\"" + error + "\"}");
            }
            if (!json_to_save.empty()) {
                write_controller_settings(json_to_save);
            }
        });

    // ── Hilo de broadcast ──────────────────────────────────────────────────────
    std::thread broadcast_thread([&]() {
        broadcast_loop(app, state, running);
    });
    std::thread vision_control_thread([&]() {
        vision_control_loop(udp, speed, state, running);
    });
    std::thread motor_telemetry_thread;
    std::thread motor_sample_broadcast_thread;
    if (!options.offline) motor_telemetry_thread=std::thread([&]() {
        motor_telemetry_loop(state, running);
    });
    if (!options.offline) motor_sample_broadcast_thread=std::thread([&]() {
        motor_sample_broadcast_loop(state, running);
    });

    // ── Iniciar servidor (bloqueante) ──────────────────────────────────────────
    if (options.offline) app.bindaddr("127.0.0.1");
    app.port(options.port)
       .multithreaded()
       .run();

    // Limpieza
    running = false;
    vision.stop();
    broadcast_thread.join();
    vision_control_thread.join();
    if (motor_telemetry_thread.joinable()) motor_telemetry_thread.join();
    if (motor_sample_broadcast_thread.joinable())
        motor_sample_broadcast_thread.join();
    speed.shutdown();   // deja el hub en su RST de siempre
    udp.close();

    return 0;
}
