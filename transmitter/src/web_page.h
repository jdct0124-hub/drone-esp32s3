// Pagina del mando web (servida por el ESP32 en http://192.168.4.1).
// Autocontenida: el celular conectado a la red del mando no tiene internet.
#pragma once

static const char kWebPage[] = R"HTML(<!doctype html>
<html lang="es"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Mando del dron</title>
<style>
:root{--bg:#0e1116;--p:#161b22;--l:#2a3340;--t:#d8dee6;--m:#8a96a6;--a:#4fa3ff;--ok:#3fb950;--w:#e3a008;--b:#f85149}
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%;background:var(--bg);color:var(--t);font:14px system-ui,sans-serif;overflow:hidden;touch-action:none}
header{display:flex;gap:10px;align-items:center;padding:6px 10px;background:var(--p);border-bottom:1px solid var(--l);flex-wrap:wrap}
#st{font-weight:700;padding:2px 8px;border-radius:4px;background:var(--l)}
#st.DESARMADO{background:var(--ok);color:#000}#st.ARMADO{background:var(--b)}#st.FAILSAFE{background:var(--w);color:#000}
#info{color:var(--m);font-variant-numeric:tabular-nums}
#net{margin-left:auto;font-size:12px;color:var(--m)}
main{display:flex;justify-content:space-around;align-items:center;height:calc(100% - 40px);padding:8px}
.col{display:flex;flex-direction:column;align-items:center;gap:6px;color:var(--m);font-size:12px}
canvas{background:#161b22;border:1px solid var(--l);border-radius:14px;touch-action:none}
.mid{display:flex;flex-direction:column;gap:10px;align-items:center;max-width:30%}
button{font:inherit;font-weight:700;color:var(--t);background:#1d242e;border:1px solid var(--l);border-radius:8px;padding:12px 14px;min-width:120px}
#arm.on{background:var(--b);border-color:var(--b)}#mode.on,#alt.on{background:var(--a);border-color:var(--a)}
#msg{color:var(--w);text-align:center;min-height:2.6em;font-size:12px}
#thr{font-variant-numeric:tabular-nums}
</style></head><body>
<header><span id="st">SIN DRON</span><span id="info">--</span><span id="net">desconectado</span></header>
<main>
 <div class="col"><canvas id="L"></canvas><span>throttle <b id="thr">0</b> · yaw</span></div>
 <div class="mid">
  <button id="arm">ARMAR</button>
  <button id="mode" class="on">ÁNGULO</button>
  <button id="alt">ALTURA</button>
  <button id="fs">Pantalla completa</button>
  <div id="msg">Throttle abajo, luego ARMAR.</div>
 </div>
 <div class="col"><canvas id="R"></canvas><span>roll · pitch</span></div>
</main>
<script>
const BLOCK=['listo para armar','sin enlace con el mando','throttle no está abajo','dron inclinado','IMU calibrando','batería baja','prueba de motores','FALLA DE IMU','modo altura sin barómetro'];
const STATE=['DESARMADO','ARMADO','FAILSAFE'];
class Stick{
 constructor(c,sx,sy,y0){this.c=c;this.x=0;this.y=y0;this.sx=sx;this.sy=sy;this.id=null;this.g=c.getContext('2d');
  c.addEventListener('pointerdown',e=>{this.id=e.pointerId;c.setPointerCapture(e.pointerId);this.set(e)});
  c.addEventListener('pointermove',e=>{if(e.pointerId===this.id)this.set(e)});
  const up=e=>{if(e.pointerId!==this.id)return;this.id=null;if(this.sx)this.x=0;if(this.sy)this.y=0;this.draw()};
  c.addEventListener('pointerup',up);c.addEventListener('pointercancel',up);}
 set(e){const r=this.c.getBoundingClientRect(),p=22;
  this.x=Math.max(-1,Math.min(1,((e.clientX-r.left-p)/(r.width-2*p))*2-1));
  this.y=Math.max(-1,Math.min(1,1-((e.clientY-r.top-p)/(r.height-2*p))*2));this.draw()}
 draw(){const g=this.g,w=this.c.width,h=this.c.height,p=22*devicePixelRatio;g.clearRect(0,0,w,h);
  g.strokeStyle='#2a3340';g.lineWidth=devicePixelRatio;g.strokeRect(p,p,w-2*p,h-2*p);
  g.beginPath();g.moveTo(w/2,p);g.lineTo(w/2,h-p);g.moveTo(p,h/2);g.lineTo(w-p,h/2);g.stroke();
  g.fillStyle=this.id!==null?'#4fa3ff':'#8a96a6';g.beginPath();
  g.arc(p+(this.x+1)/2*(w-2*p),p+(1-this.y)/2*(h-2*p),18*devicePixelRatio,0,7);g.fill()}}
const $=id=>document.getElementById(id);
const L=new Stick($('L'),true,false,-1),R=new Stick($('R'),true,true,0);
function size(){const s=Math.min(innerWidth*0.36,innerHeight-80);for(const k of [L,R]){k.c.style.width=k.c.style.height=s+'px';
 k.c.width=k.c.height=Math.round(s*devicePixelRatio);k.draw()}}
addEventListener('resize',size);size();
let armed=false,angle=true,alt=false,ws=null,lastTelem=0;
function setArm(v){armed=v;$('arm').classList.toggle('on',v);$('arm').textContent=v?'DESARMAR':'ARMAR'}
$('arm').onclick=()=>{
 if(!armed&&!alt&&L.y>-0.95){$('msg').textContent='Baja el throttle del todo antes de armar.';return}
 if(!armed&&alt&&L.y>0.2){$('msg').textContent='Suelta el throttle (al centro) antes de armar.';return}
 setArm(!armed);$('msg').textContent=armed?'Armado: el dron arranca si todo está bien.':''};
$('mode').onclick=()=>{if(alt)return;angle=!angle;$('mode').classList.toggle('on',angle);$('mode').textContent=angle?'ÁNGULO':'ACRO'};
// Modo altura: el throttle vuelve al centro y el centro = quedarse a esa altura.
$('alt').onclick=()=>{alt=!alt;$('alt').classList.toggle('on',alt);L.sy=alt;
 if(alt){angle=true;$('mode').classList.add('on');$('mode').textContent='ÁNGULO';if(L.id===null){L.y=0;L.draw()}
  $('msg').textContent='Centro = quieto. Arriba sube, abajo baja.'}
 else{if(L.id===null){L.y=-1;L.draw()}$('msg').textContent='Throttle manual.'}};
$('fs').onclick=()=>{document.documentElement.requestFullscreen?.().then(()=>screen.orientation?.lock?.('landscape').catch(()=>{})).catch(()=>{})};
function connect(){
 ws=new WebSocket('ws://'+location.host+'/ws');ws.binaryType='arraybuffer';
 ws.onopen=()=>{$('net').textContent='conectado';setArm(false)};
 ws.onclose=()=>{$('net').textContent='desconectado';setArm(false);ws=null;setTimeout(connect,800)};
 ws.onmessage=e=>{const d=new DataView(e.data);if(d.byteLength<14)return;lastTelem=Date.now();
  const ok=d.getUint8(0),st=$('st');
  if(!ok){st.textContent='SIN DRON';st.className='';$('info').textContent='sin telemetría';return}
  const s=STATE[d.getUint8(1)]||'?';st.textContent=s;st.className=s;
  const v=d.getUint16(4,true)/1000,r=d.getInt16(6,true)/100,p=d.getInt16(8,true)/100;
  const h=d.byteLength>=16?d.getInt16(14,true)/10:0;
  $('info').textContent=`${v.toFixed(2)} V · altura ${h.toFixed(1)} m · enlace ${d.getUint8(3)}% · roll ${r.toFixed(0)}° pitch ${p.toFixed(0)}°`+
   (s==='DESARMADO'?' · '+(BLOCK[d.getUint8(2)]||''):'')}}
connect();
// La pagina oculta (pantalla bloqueada, otra app) deja de mandar: el dron entra en failsafe.
document.addEventListener('visibilitychange',()=>{if(document.hidden&&ws){setArm(false);ws.close()}});
setInterval(()=>{
 const thr=Math.round((L.y+1)/2*1000);
 $('thr').textContent=alt?(L.y>0.2?'subir':L.y<-0.2?'bajar':'quieto'):Math.round(thr/10)+'%';
 if(!ws||ws.readyState!==1)return;
 const b=new DataView(new ArrayBuffer(9));
 b.setUint16(0,thr,true);b.setInt16(2,Math.round(R.x*500),true);b.setInt16(4,Math.round(-R.y*500),true);
 b.setInt16(6,Math.round(L.x*500),true);b.setUint8(8,(armed?1:0)|(angle?2:0)|(alt?4:0));ws.send(b.buffer)},20);
</script></body></html>)HTML";
