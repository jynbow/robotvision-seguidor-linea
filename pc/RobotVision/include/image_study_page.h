#pragma once
#include <string>
inline std::string image_study_page() {
    return std::string(R"study(<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Vision · Estudio de imagen</title>
<style>
:root{color-scheme:dark;--bg:#091117;--panel:#111e28;--line:#28404f;--text:#e7f0f5;--muted:#aec0cc;--accent:#4ed7ce}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.45 "Segoe UI",sans-serif}
header{padding:22px 28px;border-bottom:1px solid var(--line);display:flex;justify-content:space-between;gap:15px;align-items:center}
h1{font-size:24px;margin:3px 0}h2{font-size:17px;margin:0 0 8px}h3{font-size:15px;margin:18px 0 8px}p{margin:6px 0 12px}a{color:var(--accent)}
small,.muted{color:var(--muted);font-size:13px}.tag{font-size:12px;color:var(--accent);letter-spacing:1.5px;text-transform:uppercase}
main{display:grid;grid-template-columns:minmax(0,1fr) 320px;gap:18px;padding:20px 28px;max-width:1760px;margin:auto}
.steps{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px;align-content:start}.card,aside{border:1px solid var(--line);border-radius:12px;background:var(--panel);padding:16px;min-width:0}
.card p{color:var(--muted);font-size:13px}.frame{width:100%;display:block;object-fit:contain;max-height:290px;background:#05090c;image-rendering:auto}
canvas.frame{height:auto;max-height:none}.hist{width:100%;height:auto;background:#0a131c;margin-top:12px;display:block}
aside{align-self:start;position:sticky;top:12px}label.control{display:block;margin:12px 0}.row{display:flex;justify-content:space-between;gap:10px}output{color:var(--accent);font-variant-numeric:tabular-nums}
input[type=range]{width:100%;accent-color:var(--accent);cursor:pointer}select{width:100%;background:#071119;color:var(--text);border:1px solid #4b6475;border-radius:5px;padding:7px;margin-top:4px}
button,.button{background:#183441;border:1px solid #426774;color:var(--text);padding:9px 12px;border-radius:6px;cursor:pointer;font:inherit}
button:hover{background:#244858}button:disabled,input:disabled{opacity:.45;cursor:not-allowed}.buttons{display:flex;gap:8px;flex-wrap:wrap;margin:10px 0}
.note{padding:12px;border-left:3px solid var(--accent);background:#122c30;margin-top:12px;font-size:13px}.warn{border-color:#ffc46b;background:#392d19}
.bar{grid-column:1/-1}.stats{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}.stats div{background:#09151e;padding:10px;border-radius:6px}.stats b{display:block;color:var(--accent);font-size:19px}
#network{padding:8px 12px;background:#163633;border-radius:5px}#error{color:#ffc46b;white-space:pre-wrap}
details{margin-top:12px}summary{cursor:pointer;color:var(--accent)}li{margin-bottom:8px}.hidden{display:none!important}
@media(max-width:1000px){main{grid-template-columns:1fr}aside{position:static;grid-row:2}.steps{grid-row:3}}
@media(max-width:640px){header{display:block;padding:16px}main{padding:12px}.steps{grid-template-columns:1fr}.stats{grid-template-columns:1fr}h1{font-size:21px}}
</style></head><body>
<header><div><div class="tag">Laboratorio de visión · sin calibración métrica</div><h1>ROI, histogramas y umbral</h1>
<div class="muted">Una etapa a la vez. Mismo procesamiento para el archivo y la cámara.</div></div><div id="network">Conectando…</div></header>
<main>
<section class="card bar"><div id="source-info">Esperando la imagen…</div>
<div id="playback" class="buttons hidden"><button data-action="play">Reproducir</button><button data-action="pause">Pausar</button>
<button data-action="step">Un cuadro</button><button data-action="restart">Desde el inicio</button>
<label><input id="loop" type="checkbox"> Repetir</label></div>
<small id="safety">Esta página no envía órdenes a los motores.</small><div id="error" role="alert"></div></section>
<div class="steps">
<section class="card"><h2>1 · Original y región de interés</h2><p>El rectángulo turquesa se analiza. Lo sombreado queda excluido. Sin estirar ni cambiar la perspectiva.</p>
<canvas id="original" class="frame" width="320" height="240" aria-label="Imagen original con limites de la ROI"></canvas>
<p id="roi-info">ROI: —</p></section>
<section class="card"><h2>2 · Grises originales de la ROI</h2><p>Sin suavizado ni ecualización. El negro exterior es relleno y <strong>no cuenta</strong> en el histograma.</p>
<img id="gray" class="frame" alt="Grises originales, antes de los ajustes">
<canvas id="hist-before" class="hist" width="640" height="210" aria-label="Histograma original: intensidades 0 a 255 y porcentaje por nivel"></canvas></section>
<section class="card"><h2>3 · Grises que recibe el umbral</h2><p>Después del suavizado y la ecualización, si los activas. Histograma calculado en OpenCV, antes de mostrar la imagen.</p>
<img id="adjusted" class="frame" alt="Grises despues de suavizado y ecualizacion">
<canvas id="hist-after" class="hist" width="640" height="210" aria-label="Histograma procesado con umbral manual y propuesta Otsu"></canvas>
<small>Turquesa: umbral aplicado. Naranja discontinuo: Otsu. Puedes pulsar el gráfico para elegir un umbral manual.</small></section>
<section class="card"><h2>4 · Máscara solo con umbral</h2><p>Intensidad ≤ umbral → blanco (candidato a cinta). Intensidad mayor → negro. Sin limpieza.</p>
<img id="thresholded" class="frame" alt="Mascara binaria antes de morfologia">
<div class="stats"><div><small>Umbral aplicado</small><b id="used">—</b></div><div><small>Propuesta Otsu</small><b id="otsu">—</b></div><div><small>Blanco dentro de ROI</small><b id="fraction">—</b></div></div></section>
<section class="card"><h2>5 · Máscara después de limpiar</h2><p>Cierre: rellena huecos. Apertura: elimina detalles pequeños. Esta es la máscara que recibe el detector compartido.</p>
<img id="cleaned" class="frame" alt="Mascara final usada por el detector">
<small>Las vistas de estudio se envían como PNG, sin nuevas pérdidas JPEG ni textos encima. No recupera lo perdido en el video original.</small></section>
<section class="card"><h2>Cómo empezar</h2><ol>
<li>Pausa un cuadro donde el borde de la pista distraiga al detector.</li>
<li>Aumenta el inicio de la ROI hasta excluir ese borde, conservando suficiente curva.</li>
<li>Deja suavizado, ecualización y limpieza desactivados. Mueve solo el umbral.</li>
<li>Compara con Otsu. No siempre separa cinta y sombras correctamente.</li>
<li>Prueba otros cuadros antes de activar un ajuste adicional.</li></ol>
<div class="note">El histograma cuenta intensidades, no sabe dónde está la cinta. Una sombra y la cinta pueden tener el mismo gris. Buscamos continuidad y separación, no un porcentaje blanco específico.</div>
<p id="performance">—</p><button id="save">Guardar ajustes</button> <button id="load">Cargar ajustes</button><input class="hidden" id="settings-file" type="file" accept=".json,application/json">
<p id="saved-status"></p></section>
</div>
<aside><h2>Ajustes de la imagen</h2><small>Cambian el cuadro pausado. Se aplican al procesamiento compartido, no a la exposición de la cámara.</small>
<h3>Región de interés</h3>
<label class="control"><span class="row"><span>Inicio desde arriba</span><output id="v-roi_top">30 %</output></span><input id="roi_top" type="range" min="0" max="90" value="30" data-unit=" %"></label>
<label class="control"><span class="row"><span>Final desde arriba</span><output id="v-roi_bottom">100 %</output></span><input id="roi_bottom" type="range" min="10" max="100" value="100" data-unit=" %"></label>
<h3>Umbral invertido</h3><label>Selección<select id="threshold_mode"><option value="0">Manual</option><option value="1">Automático: Otsu</option></select></label>
<label class="control"><span class="row"><span>Umbral manual</span><output id="v-threshold">75</output></span><input id="threshold" type="range" min="0" max="255" value="75"></label>
<h3>Tratamiento de los grises</h3><label>Ecualización<select id="equalization"><option value="0">Desactivada</option><option value="1">Global: equalizeHist</option><option value="2">Local: CLAHE</option></select></label>
<label class="control"><span class="row"><span>Intensidad CLAHE</span><output id="v-contrast">0</output></span><input id="contrast" type="range" min="0" max="30" value="0"></label>
<label class="control"><span class="row"><span>Suavizado gaussiano</span><output id="v-blur">Desactivado</output></span><input id="blur" type="range" min="0" max="5" value="0" data-kernel="1"></label>
<h3>Limpieza de la máscara</h3>
<label class="control"><span class="row"><span>Cierre de huecos</span><output id="v-closing">Desactivado</output></span><input id="closing" type="range" min="0" max="12" value="0" data-kernel="1"></label>
<label class="control"><span class="row"><span>Apertura / ruido</span><output id="v-opening">Desactivado</output></span><input id="opening" type="range" min="0" max="6" value="0" data-kernel="1"></label>
<button id="reset">Restablecer estudio</button>
<div class="note warn">Para empezar: ROI 30–100 %, umbral 75, sin ecualización, suavizado ni limpieza. Son valores iniciales; no están ajustados a tu AVI.</div>
<details><summary>Qué significa el histograma</summary><p>Horizontal: intensidad, desde 0 (negro) hasta 255 (blanco). Vertical: porcentaje de píxeles de la ROI en cada nivel. Ambos gráficos usan la misma escala vertical.</p>
<p>Un valle entre zonas oscuras y claras puede orientar el umbral, pero no tiene por qué existir un valle limpio.</p></details>
</aside>
</main>
<script>
const keys=['roi_top','roi_bottom','threshold','threshold_mode','equalization','contrast','blur','closing','opening'];
const $=id=>document.getElementById(id);let state=null,lastSequence=-1,queue=Promise.resolve(),pending=0,changingUntil=0,online=false;
const timers={};const rangeLimits={roi_top:[0,90],roi_bottom:[10,100],threshold:[0,255],threshold_mode:[0,1],equalization:[0,2],contrast:[0,30],blur:[0,5],closing:[0,12],opening:[0,6]};
function labels(){for(const k of keys){const el=$(k),out=$('v-'+k);if(out)out.textContent=el.dataset.kernel?(+el.value?((2*el.value+1)+' × '+(2*el.value+1)):'Desactiva)study")
        + R"study(do'):el.value+(el.dataset.unit||'');}
$('threshold').disabled=!online||$('threshold_mode').value==='1';$('contrast').disabled=!online||$('equalization').value!=='2';}
async function post(path,body){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});if(!r.ok)throw Error(await r.text());}
function update(name,value){pending++;changingUntil=Date.now()+700;
queue=queue.then(()=>post('/api/analysis/settings',{name,value})).catch(e=>{$('error').textContent=e.message;}).finally(()=>{pending--;changingUntil=Date.now()+350;});return queue;}
for(const k of keys){$(k).addEventListener('input',()=>{
 if(k==='roi_top' && +$('roi_top').value>+$('roi_bottom').value-10)$('roi_top').value=+$('roi_bottom').value-10;
 if(k==='roi_bottom' && +$('roi_bottom').value<+$('roi_top').value+10)$('roi_bottom').value=+$('roi_top').value+10;
 labels();changingUntil=Date.now()+700;clearTimeout(timers[k]);timers[k]=setTimeout(()=>{delete timers[k];update(k,+$(k).value);},100);
});}
function histogram(id,values,maxCount,threshold,otsu){
 const c=$(id),ctx=c.getContext('2d'),L=44,T=16,W=c.width-60,H=c.height-53;
 ctx.clearRect(0,0,c.width,c.height);ctx.fillStyle='#0a131c';ctx.fillRect(0,0,c.width,c.height);
 if(threshold!==null){ctx.fillStyle='#14383b';ctx.fillRect(L,T,W*(threshold+1)/256,H);}
 ctx.strokeStyle='#354752';ctx.beginPath();ctx.moveTo(L,T);ctx.lineTo(L,T+H);ctx.lineTo(L+W,T+H);ctx.stroke();
 ctx.fillStyle='#aac5d6';for(let i=0;i<256;i++){const h=H*values[i]/maxCount;ctx.fillRect(L+i*W/256,T+H-h,Math.max(1,W/256),h);}
 ctx.font='13px Segoe UI';ctx.fillStyle='#d6e4eb';ctx.fillText('0 · negro',L,T+H+24);ctx.fillText('255 · blanco',L+W-84,T+H+24);
 ctx.fillText((100*maxCount/state.pixels).toFixed(1)+' %',2,12);
 function marker(v,color,dash){ctx.strokeStyle=color;ctx.setLineDash(dash);const x=L+(v+0.5)*W/256;ctx.beginPath();ctx.moveTo(x,T);ctx.lineTo(x,T+H);ctx.stroke();ctx.setLineDash([]);}
 if(otsu!==null)marker(otsu,'#ffc46b',[5,4]);if(threshold!==null)marker(threshold,'#4ed7ce',[]);
}
function original(data){const img=new Image();img.onload=()=>{if(state.sequence!==data.sequence)return;const c=$('original');c.width=data.width;c.height=data.height;
 const ctx=c.getContext('2d');ctx.drawImage(img,0,0);ctx.fillStyle='rgba(3,12,19,.65)';ctx.fillRect(0,0,c.width,data.roi_y);ctx.fillRect(0,data.roi_y+data.roi_height,c.width,c.height-data.roi_y-data.roi_height);
 ctx.strokeStyle='#4ed7ce';ctx.lineWidth=2;ctx.strokeRect(1,data.roi_y+1,c.width-2,data.roi_height-2);};img.src='data:image/png;base64,'+data.original;}
async function poll(){
 try{const r=await fetch('/api/analysis',{cache:'no-store'});if(!r.ok)throw Error('No responde el programa');const data=await r.json(),src=data.source;
 online=true;$('network').textContent='Conectado · '+(src.offline?'archivo local':'cámara');
 $('playback').classList.toggle('hidden',!src.offline);$('loop').checked=src.loop;
 $('safety').textContent=src.offline?'Video guardado: hardware bloqueado. Ningún ajuste activa los motores.':'Cámara real: esta página no envía órdenes de motor. Mantén el seguimiento detenido mientras ajustas.';
 $('source-info').textContent=src.offline?((src.ended?'Fin del archivo':src.paused?'Pausado':'Reproduciendo')+' · '+(src.position_ms/1000).toFixed(2)+' / '+(src.duration_ms/1000).toFixed(2)+' s · '+src.source_fps.toFixed(1)+' FPS del archivo'):
 (src.cam_connected?'Cámara conectada':'Sin imagen reciente de la cámara');
 $('performance').textContent='Promedios del programa: preproceso '+src.preprocess_ms.toFixed(2)+' ms · cálculo total '+src.compute_ms.toFixed(2)+' ms. Vista de estudio limitada a ~5 actualizaciones/s; no es el FPS de captura.';
 if(!data.study){$('network').textContent='Preparando el primer cuadro…';return;}
 state=data.study;
 if(!pending && !Object.keys(timers).length && Date.now()>changingUntil)
   for(const k of keys)if(document.activeElement!==$(k))$(k).value=state.settings[k];
 for(const k of keys)$(k).disabled=false;labels();
 if(state.sequence!==lastSequence){
 lastSequence=state.sequence;original(state);
 for(const id of ['gray','adjusted','thresholded','cleaned'])$(id).src='data:image/png;base64,'+state[id];
 const max=Math.max(1,...state.histogram,...state.adjusted_histogram);
 histogram('hist-before',state.histogram,max,null,null);
 histogram('hist-after',state.adjusted_histogram,max,state.threshold_used,state.otsu);
 $('roi-info').textContent='Cuadro '+state.frame_index+' · imagen '+state.width+' × '+state.height+' px · filas '+state.roi_y+'–'+(state.roi_y+state.roi_height-1)+' · '+state.pixels.toLocaleString()+' píxeles analizados';
 $('used').textContent=state.threshold_used.toFixed(0);$('otsu').textContent=state.otsu.toFixed(0);$('fraction').textContent=state.foreground_percent.toFixed(1)+' %';
 }
 }catch(e){online=false;$('network').textContent='Sin conexión · reintentando';$('error').textContent=e.message;for(const k of keys)$(k).disabled=true;}
 finally{setTimeout(poll,0);}
}
for(const el of document.querySelectorAll('[data-action]'))el.onclick=()=>post('/api/analysis/playback',{action:el.dataset.action}).catch(e=>$('error').textContent=e.message);
$('loop').onchange=()=>post('/api/analysis/playback',{action:$('loop').checked?'loop_on':'loop_off'}).catch(e=>$('error').textContent=e.message);
$('hist-after').onclick=e=>{if(!state||!online)return;const r=e.currentTarget.getBoundingClientRect(),x=(e.clientX-r.left)*640/r.width;
 const t=Math.max(0,Math.min(255,Math.floor((x-44)*256/580)));$('threshold_mode').value='0';$('threshold').value=t;labels();update('threshold_mode',0);update('threshold',t);};
$('reset').onclick=()=>{for(const t of Object.values(timers))clearTimeout(t);for(const k in timers)delete timers[k];update('study_reset',0);$('saved-status').textContent='Restableciendo valores iniciales…';};
$('save').onclick=()=>{if(!state||pending||Object.keys(timers).length){$('saved-status').textContent='Espera a que se apliquen los ajustes.';return;}
 const blob=new Blob([JSON.stringify({version:2,kind:'roi-study-pixels',values:state.settings},null,2)],{type:'application/json'}),url=URL.createObjectURL(blob);
 const a=document.createElement('a');a.href=url;a.download='vision-roi-ajustes.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);$('saved-status').textContent='Ajustes exportados. Cárgalos también al abrir otro video o el carro.';};
$('load').onclick=()=>$('settings-file').click();
$('settings-file').onchange=async e=>{try{const f=e.target.files[0];if(!f)return;if(f.size>16384)throw Error('Archivo demasiado grande');
 const d=JSON.parse(await f.text());if(d.version!==2||d.kind!=='roi-study-pixels'||!d.values)throw Error('Este archivo no es de ajustes ROI en píxeles');
 for(const k of keys){const v=d.values[k],lim=rangeLimits[k];if(!Number.isInteger(v)||v<lim[0]||v>lim[1])throw Error('Valor inválido: '+k);}
 if(d.values.roi_bottom-d.values.roi_top<10)throw Error('La ROI debe tener al menos 10 % de alto');
 await update('roi_top',0);await update('roi_bottom',100);for(const k of keys)await update(k,d.values[k]);$('saved-status').textContent='Ajustes enviados al procesamiento compartido.';
 }catch(ex){$('saved-status').textContent=ex.message;}finally{e.target.value='';}};
for(const k of keys)$(k).disabled=true;labels();poll();
</script></body></html>)study";
}
