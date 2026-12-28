// Pagina del simulador: recibe el estado por SSE y manda comandos por POST.
import { Chart, WINDOW_SECONDS } from './charts.js';
import { Stick } from './sticks.js';

const $ = (id) => document.getElementById(id);
const AXES = ['roll', 'pitch', 'yaw'];
const KEEP_ROWS = 250 * (WINDOW_SECONDS + 1);

let rows = [];
let last = null;
let scene = null;
let logNext = 0;
let seriesNext = -1;
let gainsShown = '';

// ------------------------------------------------------------------ comandos
function send(cmd) {
  return fetch('/cmd', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(cmd),
  }).catch(() => {});
}
const consoleCmd = (line) => send({ cmd: 'console', line });

// ------------------------------------------------------------------ vista 3D
import('./scene.js')
  .then((m) => m.createScene($('scene')))
  .then((s) => { scene = s; })
  .catch((e) => {
    console.warn(e);
    $('noThree').classList.remove('hidden');
  });

document.querySelectorAll('.camBtns button').forEach((b) => {
  b.onclick = () => {
    document.querySelectorAll('.camBtns button').forEach((x) => x.classList.toggle('on', x === b));
    scene?.setCamera(b.dataset.cam);
  };
});

// ------------------------------------------------------------------ pestanas
document.querySelectorAll('.tabs button').forEach((b) => {
  b.onclick = () => {
    document.querySelectorAll('.tabs button').forEach((x) => x.classList.toggle('on', x === b));
    document.querySelectorAll('.tab').forEach((t) => t.classList.toggle('hidden', t.id !== 'tab-' + b.dataset.tab));
  };
});

// ------------------------------------------------------------------ graficas
const charts = [
  new Chart($('chRoll'), [{ col: 1, color: '--sp' }, { col: 4, color: '--gy' }, { col: 7, color: '--real', width: 1 }], { minSpan: 40 }),
  new Chart($('chPitch'), [{ col: 2, color: '--sp' }, { col: 5, color: '--gy' }, { col: 8, color: '--real', width: 1 }], { minSpan: 40 }),
  new Chart($('chYaw'), [{ col: 3, color: '--sp' }, { col: 6, color: '--gy' }, { col: 9, color: '--real', width: 1 }], { minSpan: 40 }),
  new Chart($('chAtt'), [
    { col: 12, color: '--real' }, { col: 10, color: '--gy' },
    { col: 13, color: '--real', dash: true }, { col: 11, color: '--gy', dash: true }], { minSpan: 10 }),
  new Chart($('chAlt'), [{ col: 18, color: '--real' }, { col: 22, color: '--gy' }, { col: 23, color: '--sp', dash: true }], { minSpan: 2 }),
  new Chart($('chMot'), [{ col: 14, color: '--m1' }, { col: 15, color: '--m2' }, { col: 16, color: '--m3' }, { col: 17, color: '--m4' }], { fixed: [0, 1] }),
];

// ------------------------------------------------------------------ PID
function buildGainRows() {
  const steps = { kp: 0.0001, ki: 0.001, kd: 0.000001, kff: 0.0001 };
  $('gainRows').innerHTML = AXES.map((a) => `
    <tr data-axis="${a}"><td>${a}</td>
      ${['kp', 'ki', 'kd', 'kff'].map((k) => `<td><input type="number" data-k="${k}" step="${steps[k]}" min="0"></td>`).join('')}
      <td><button data-apply="${a}">✓</button></td></tr>`).join('');
  document.querySelectorAll('[data-apply]').forEach((b) => {
    b.onclick = () => {
      const tr = b.closest('tr');
      const v = ['kp', 'ki', 'kd', 'kff'].map((k) => tr.querySelector(`[data-k=${k}]`).value || '0');
      consoleCmd(`pid ${b.dataset.apply} ${v.join(' ')}`);
    };
  });
}
buildGainRows();
$('angleApply').onclick = () => consoleCmd(`pid angle ${$('angleKp').value || '0'}`);
$('altApply').onclick = () => consoleCmd(`pid alt ${['altKp', 'altVkp', 'altVki'].map((i) => $(i).value || '0').join(' ')}`);
$('readGains').onclick = () => consoleCmd('pid');

function showGains(s) {
  const key = JSON.stringify(s.gains);
  if (key === gainsShown || !s.gains.roll) return;
  gainsShown = key;
  for (const a of AXES) {
    const g = s.gains[a];
    if (!g) continue;
    const tr = document.querySelector(`tr[data-axis=${a}]`);
    ['kp', 'ki', 'kd', 'kff'].forEach((k, i) => {
      const inp = tr.querySelector(`[data-k=${k}]`);
      if (document.activeElement !== inp) inp.value = g[i];
    });
  }
  if (s.gains.angle !== undefined && document.activeElement !== $('angleKp')) $('angleKp').value = s.gains.angle;
  if (s.gains.alt) {
    ['altKp', 'altVkp', 'altVki'].forEach((id, i) => {
      if (document.activeElement !== $(id)) $(id).value = s.gains.alt[i];
    });
  }
  const f = (v) => {
    const t = Number(v).toPrecision(3).replace(/\.?0+(e|$)/, '$1');
    return (t.includes('.') || t.includes('e') ? t : t + '.0') + 'f';
  };
  const lines = AXES.filter((a) => s.gains[a]).map((a) => {
    const [kp, ki, kd, kff] = s.gains[a];
    const [il, ol] = s.limits[a];
    return `#define PID_${a.toUpperCase().padEnd(6)} { ${[kp, ki, kd, kff, il, ol].map(f).join(', ')} }`;
  });
  if (s.gains.angle !== undefined) lines.push(`#define ANGLE_KP ${f(s.gains.angle)}`);
  if (s.gains.alt) {
    ['ALT_KP     ', 'ALT_VEL_KP ', 'ALT_VEL_KI '].forEach((n, i) => lines.push(`#define ${n}${f(s.gains.alt[i])}`));
  }
  $('snippet').textContent = lines.join('\n');
}
$('copySnippet').onclick = () => navigator.clipboard?.writeText($('snippet').textContent);

$('kickDps').oninput = () => { $('kickVal').textContent = $('kickDps').value; };
document.querySelectorAll('[data-kick]').forEach((b) => {
  b.onclick = () => send({ cmd: 'kick', axis: b.dataset.kick, dps: Number($('kickDps').value) });
});

function showMetrics(list) {
  $('metricRows').innerHTML = list.slice().reverse().map((m) => `
    <tr><td>${m.axis}</td>
      <td class="${m.settled ? '' : 'bad'}">${m.settled ? m.settle_ms + ' ms' : 'no se quedó quieto'}</td>
      <td class="${m.oscillations > 2 ? 'bad' : ''}">${m.oscillations}</td>
      <td>${m.peak_deg}°</td></tr>`).join('');
}

// ------------------------------------------------------------------ entorno
function bindSlider(id, fmt, onChange) {
  const el = $(id);
  el.oninput = () => { $(id + 'V').textContent = fmt(el.value); onChange(); };
}
const sendWind = () => send({ cmd: 'wind', speed: +$('windSpd').value, dir: +$('windDir').value, turbulence: +$('turb').value });
bindSlider('windSpd', (v) => v, sendWind);
bindSlider('windDir', (v) => v, sendWind);
bindSlider('turb', (v) => v, sendWind);
bindSlider('vib', (v) => v, () => send({ cmd: 'vibration', level: +$('vib').value }));
$('gustBtn').onclick = () => send({ cmd: 'gust', speed: 6 });
$('baroBtn').onclick = () => send({ cmd: 'baro', on: !last?.baro_enabled });
$('resetBtn').onclick = () => { send({ cmd: 'reset' }); scene?.clearTrail(); };
$('resetFcBtn').onclick = () => send({ cmd: 'reset_fc' });
$('recBtn').onclick = () => send({ cmd: 'record', on: !last?.recording });

// ------------------------------------------------------------------ consola
$('conForm').onsubmit = (e) => {
  e.preventDefault();
  const v = $('conInput').value.trim();
  if (v) consoleCmd(v);
  $('conInput').value = '';
};
function appendLog(lines) {
  if (!lines.length) return;
  const box = $('log');
  const stick = box.scrollTop + box.clientHeight >= box.scrollHeight - 20;
  for (const l of lines) {
    const div = document.createElement('div');
    div.textContent = l;
    if (l.startsWith('> ')) div.className = 'me';
    else if (l.startsWith('[sim]')) div.className = 'sim';
    box.appendChild(div);
  }
  while (box.childNodes.length > 600) box.removeChild(box.firstChild);
  if (stick) box.scrollTop = box.scrollHeight;
}

// ------------------------------------------------------------------ mando local (SITL)
const stickL = new Stick($('stickL'), { springY: false, startY: -1 });
const stickR = new Stick($('stickR'));
let armed = false;
let angleMode = true;
let altMode = false;
$('armBtn').onclick = () => { armed = !armed; $('armBtn').classList.toggle('on', armed); $('armBtn').textContent = armed ? 'DESARMAR' : 'ARMAR'; };
$('modeBtn').onclick = () => {
  if (altMode) return;  // el modo altura siempre vuela en modo angulo
  angleMode = !angleMode;
  $('modeBtn').classList.toggle('on', angleMode);
  $('modeBtn').textContent = angleMode ? 'ÁNGULO' : 'ACRO';
};
// Modo altura: el throttle vuelve al centro (centro = quedarse a esa altura).
$('altBtn').onclick = () => {
  altMode = !altMode;
  $('altBtn').classList.toggle('on', altMode);
  stickL.springY = altMode;
  if (altMode) {
    angleMode = true;
    $('modeBtn').classList.add('on');
    $('modeBtn').textContent = 'ÁNGULO';
    if (stickL.pointer === null) stickL.show(stickL.x, 0);
  } else if (stickL.pointer === null) {
    stickL.show(stickL.x, -1);  // sin resorte: throttle abajo por seguridad
  }
};
setInterval(() => {
  if (last?.mode !== 'sitl') return;
  send({
    cmd: 'rc', throttle: (stickL.y + 1) / 2, yaw: stickL.x,
    roll: stickR.x, pitch: -stickR.y, arm: armed, angle: angleMode, alt: altMode,
  });
}, 20);

// ------------------------------------------------------------------ estado
function showState(s) {
  $('mode').textContent = s.mode === 'sitl' ? 'SITL (sin hardware)' : 'HIL · ' + s.transport;
  const fc = s.fc;
  const st = $('fcState');
  if (!s.fc_alive) {
    st.textContent = 'CONTROLADOR NO RESPONDE';
    st.className = 'state failsafe';
  } else if (fc) {
    st.textContent = fc.state;
    st.className = 'state ' + { DESARMADO: 'disarmed', ARMADO: 'armed', FAILSAFE: 'failsafe' }[fc.state];
  }
  $('block').textContent = !s.calibrated ? 'calibrando gyro...' : fc && fc.state === 'DESARMADO' ? fc.block : '';
  $('batt').textContent = `${s.batt.v.toFixed(2)} V · ${s.batt.a.toFixed(1)} A · ${s.batt.mah} mAh`;
  $('simt').textContent = s.t.toFixed(1) + ' s';
  $('rt').textContent = s.rt.toFixed(2);
  $('loop').textContent = fc ? fc.loop_us + ' µs' : '--';

  const fa = fc?.alt;
  $('alt').textContent = `${(-s.pos[2]).toFixed(1)} / ${fa ? fa.h.toFixed(1) : '--'}`;
  $('altMode').textContent = !fa ? '--' : !fa.baro_ok ? 'sin barómetro' : !fa.active ? 'no'
    : !fa.flying ? 'en tierra' : fa.holding ? `quieto en ${fa.target.toFixed(1)} m` : `${fa.vz >= 0 ? 'subiendo' : 'bajando'} ${Math.abs(fa.vz).toFixed(1)} m/s`;
  $('spd').textContent = Math.hypot(...s.vel).toFixed(1);
  const est = fc ? fc.att : [0, 0, 0];
  $('rollCmp').textContent = `${s.euler[0].toFixed(0)} / ${est[0].toFixed(0)}`;
  $('pitchCmp').textContent = `${s.euler[1].toFixed(0)} / ${est[1].toFixed(0)}`;
  $('hdg').textContent = ((s.euler[2] + 360) % 360).toFixed(0);
  $('motors').innerHTML = s.esc.map((e, i) =>
    `<i data-n="M${i + 1}" class="${e.armed ? '' : 'off'}" style="height:${Math.max(2, e.frac * 100)}%"></i>`).join('');

  const crash = $('crash');
  crash.classList.toggle('hidden', !s.crashed);
  if (s.crashed) crash.innerHTML = `¡Choque! (${s.crash_reason})<br><small>Desarma y pulsa "Dron al suelo" en Entorno</small>`;

  $('sticks').classList.toggle('hidden', false);
  const local = s.mode === 'sitl';
  $('armBtn').disabled = !local;
  $('modeBtn').disabled = !local;
  $('altBtn').disabled = !local;
  $('baroBtn').textContent = s.baro_enabled ? 'Barómetro: conectado' : 'Barómetro: DESCONECTADO';
  $('baroBtn').classList.toggle('warn', !s.baro_enabled);
  $('stickHint').textContent = local ? 'Mando local (SITL).' : 'Mando remoto: lo que llega por ESP-NOW desde el transmisor web.';
  if (!local && fc) {
    stickL.show(fc.rc[3], fc.rc[0] * 2 - 1);
    stickR.show(fc.rc[1], -fc.rc[2]);
    $('armBtn').classList.toggle('on', fc.arm);
    $('armBtn').textContent = fc.arm ? 'ARMADO (sw)' : 'DESARMADO (sw)';
    $('modeBtn').classList.toggle('on', fc.angle);
    $('modeBtn').textContent = fc.angle ? 'ÁNGULO' : 'ACRO';
    $('altBtn').classList.toggle('on', fc.alt_on);
  }

  $('recBtn').textContent = s.recording ? '■ Detener grabación' : '● Grabar CSV';
  $('recBtn').classList.toggle('warn', s.recording);
  $('envInfo').textContent = `hover con ${(s.hover * 100).toFixed(0)} % de motor · altura máx ${s.alt_max} m · ` +
    `tramas con error ${s.crc_errors} · CRC DShot ${s.esc.map((e) => e.crc).join('/')}`;
  showGains(s);
  showMetrics(s.metrics);
}

function connect() {
  const es = new EventSource(`/events?s=${seriesNext}&l=${logNext}`);
  es.onmessage = (ev) => {
    const s = JSON.parse(ev.data);
    last = s;
    seriesNext = s.series_next;
    logNext = s.log_next;
    if (s.series.length) {
      if (rows.length && s.series[0][0] < rows[rows.length - 1][0]) rows = [];  // reinicio
      rows.push(...s.series);
      if (rows.length > KEEP_ROWS) rows = rows.slice(rows.length - KEEP_ROWS);
    }
    appendLog(s.log);
    showState(s);
  };
  es.onerror = () => {
    $('fcState').textContent = 'SIMULADOR DETENIDO';
    $('fcState').className = 'state';
    es.close();
    setTimeout(connect, 1000);
  };
}
connect();

function frame() {
  if (last && scene) scene.update(last);
  for (const c of charts) c.draw(rows);
  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
