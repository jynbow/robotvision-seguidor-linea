#pragma once

#include <string>

inline std::string video_analysis_page() {
    return std::string(R"video(<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Vision - Analizar video</title>
<style>
:root{color-scheme:dark;--bg:#081016;--panel:#111e28;--line:#294353;--text:#edf5f8;--muted:#a9bdc8;--accent:#42d6ce;--warn:#ffc46b}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.4 "Segoe UI",sans-serif}
header{padding:18px 26px;border-bottom:1px solid var(--line);display:flex;justify-content:space-between;align-items:center;gap:16px}
h1{font-size:23px;margin:0 0 4px}.muted{color:var(--muted)}#status{padding:8px 12px;border-radius:6px;background:#15322f;color:var(--accent)}
main{max-width:1500px;margin:auto;padding:18px 26px}.toolbar,.card{background:var(--panel);border:1px solid var(--line);border-radius:10px}
.toolbar{padding:14px 16px;margin-bottom:16px;display:flex;gap:16px;align-items:end;flex-wrap:wrap}.group{min-width:180px}label{display:block;color:var(--muted);font-size:13px;margin-bottom:5px}
select,input,button{font:inherit}select,input[type=number]{width:100%;padding:8px;background:#08131b;color:var(--text);border:1px solid #496372;border-radius:5px}
input[type=range]{width:260px;accent-color:var(--accent)}button{padding:8px 12px;border:1px solid #456b77;border-radius:5px;background:#183743;color:var(--text);cursor:pointer}button:hover{background:#24505e}button:disabled,input:disabled{opacity:.45}
.views{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:15px}.card{padding:13px;min-width:0}.card h2{font-size:16px;margin:0 0 5px}.card p{font-size:13px;color:var(--muted);min-height:38px;margin:0 0 10px}.frame{display:block;width:100%;aspect-ratio:4/3;object-fit:contain;background:#020507}
.stats{margin-top:16px;display:grid;grid-template-columns:repeat(5,1fr);gap:9px}.stat{background:#0d1a23;border:1px solid var(--line);border-radius:7px;padding:10px}.stat small{display:block;color:var(--muted)}.stat b{font-size:19px;color:var(--accent)}
#error{color:var(--warn);margin-top:10px;white-space:pre-wrap}.help{margin-top:12px;color:var(--muted)}a{color:var(--accent)}
@media(max-width:950px){.views{grid-template-columns:1fr}.stats{grid-template-columns:repeat(2,1fr)}}
</style>
</head>
<body>
<header><div><h1>ANALISIS DE VIDEO GUARDADO</h1><div class="muted">Mismo detector de contorno y camino usado por el carro. Motores bloqueados.</div></div><div id="status">Conectando...</div></header>
<main>
<section class="toolbar">
  <div class="group"><label>Reproduccion</label><button data-action="play">Reproducir</button> <button data-action="pause">Pausar</button> <button data-action="step">Un cuadro</button> <button data-action="restart">Inicio</button></div>
  <div class="group"><label for="mode">Umbralizacion</label><select id="mode"><option value="0">Manual</option><option value="1">Otsu automatico</option></select></div>
  <div class="group"><label for="manual">Valor manual (0 a 255)</label><div style="display:flex;gap:7px"><input id="manual" type="number" min="0" max="255" value="75"><button id="apply">Aplicar</button></div></div>
  <div class="group"><label for="slider">Ajuste rapido</label><input id="slider" type="range" min="0" max="255" value="75"></div>
</section>

<section class="views">
  <article class="card"><h2>1. Video original</h2><p>Cuadro recibido del archivo, antes de segmentarlo.</p><img id="original" class="frame" alt="Video original"></article>
  <article class="card"><h2>2. Video umbralizado</h2><p>La cinta oscura aparece blanca mediante umbralizacion inversa.</p><img id="thresholded" class="frame" alt="Video umbralizado"></article>
  <article class="card"><h2>3. Linea construida</h2><p>Trayectoria obtenida del contorno principal, su centro y el camino de costo minimo.</p><img id="line" class="frame" alt="Linea construida por el detector"></article>
</section>

<section class="stats">
  <div class="stat"><small>Cuadro</small><b id="frame">-</b></div>
  <div class="stat"><small>Umbral aplicado</small><b id="used">-</b></div>
  <div class="stat"><small>Otsu calculado</small><b id="otsu">-</b></div>
  <div class="stat"><small>Linea</small><b id="detected">-</b></div>
  <div class="stat"><small>Puntos dibujados</small><b id="points">-</b></div>
</section>
<div id="source" class="help">Preparando el primer cuadro...</div>
<div class="help">La linea roja es el centro calculado de la cinta. El punto magenta es el objetivo de seguimiento. <a href="/analisis">Abrir estudio detallado de ROI e histogramas</a>.</div>
<div id="error"></div>
</main>
<script>
const $=id=>document.getElementById(id);
let last=-1,timer=null,editing=false;
async function post(path,body){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});if(!r.ok)throw Error(await r.text());}
function thresholdControls(){const manual=$('mode').value==='0';$('manual').disabled=!manual;$('slider').disabled=!manual;$('apply').disabled=!manual;}
function value(){const v=Math.max(0,Math.min(255,Math.round(Number($('manual').value)||0)));$('manual').value=v;$('slider').value=v;return v;}
async function applyManual(){try{editing=true;$('mode').value='0';thresholdControls();await post('/api/analysis/settings',{name:'threshold_mode',value:0});await post('/api/analysis/settings',{name:'threshold',value:value()});}catch(e){$('error').textContent=e.message;}finally{setTimeout(()=>editing=false,400);}}
$('apply').onclick=applyManual;$('manual').onkeydown=e=>{if(e.key==='Enter')applyManual();};
$('slider').oninput=()=>{$('manual').value=$('slider').value;clearTimeout(timer);timer=setTimeout(applyManual,100);};
$('mode').onchange=async()=>{thresholdControls();try{editing=true;await post('/api/analysis/settings',{name:'threshold_mode',value:Number($('mode').value)});}catch(e){$('error').textContent=e.message;}finally{setTimeout(()=>editing=false,400);}};
for(const b of document.querySelectorAll('[data-action]'))b.onclick=()=>post('/api/analysis/playback',{action:b.dataset.action}).catch(e=>$('error').textContent=e.message);
async function poll(){
 try{
  const r=await fetch('/api/analysis',{cache:'no-store'});if(!r.ok)throw Error('El programa no responde');const data=await r.json(),src=data.source,s=data.study;
  $('status').textContent='Conectado - '+(src.paused?'Pausado':src.ended?'Fin del video':'Reproduciendo');
  $('source').textContent=(src.position_ms/1000).toFixed(2)+' / '+(src.duration_ms/1000).toFixed(2)+' s - '+src.source_fps.toFixed(1)+' FPS';
  if(s&&s.sequence!==last){last=s.sequence;$('original').src='data:image/png;base64,'+s.original;$('thresholded').src='data:image/png;base64,'+s.thresholded;$('line').src='data:image/png;base64,'+s.line_overlay;
   $('frame').textContent=s.frame_index;$('used').textContent=s.threshold_used.toFixed(0);$('otsu').textContent=s.otsu.toFixed(0);$('detected').textContent=s.line_detected?'DETECTADA':'SIN LINEA';$('points').textContent=s.path_point_count;
   if(!editing){$('mode').value=s.settings.threshold_mode;$('manual').value=s.settings.threshold;$('slider').value=s.settings.threshold;thresholdControls();}
  }
  $('error').textContent='';
 }catch(e){$('status').textContent='Sin conexion';$('error').textContent=e.message;}
 setTimeout(poll,100);
}
thresholdControls();poll();
</script>
</body></html>)video");
}
