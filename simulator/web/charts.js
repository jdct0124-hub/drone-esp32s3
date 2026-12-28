// Graficas de tiempo real en canvas (ultimos WINDOW_S segundos).

const WINDOW_S = 5;

function cssVar(name) {
  return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
}

export class Chart {
  // lines: [{col, color, dash}] columnas de la fila de la serie.
  constructor(canvas, lines, { fixed = null, minSpan = 10 } = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.lines = lines.map((l) => ({ ...l, color: cssVar(l.color) || l.color }));
    this.fixed = fixed;
    this.minSpan = minSpan;
    this.grid = cssVar('--line');
    this.muted = cssVar('--muted');
  }

  draw(rows) {
    const c = this.canvas;
    const dpr = window.devicePixelRatio || 1;
    const w = c.clientWidth, h = c.clientHeight;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) {
      c.width = Math.round(w * dpr);
      c.height = Math.round(h * dpr);
    }
    const ctx = this.ctx;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);
    if (!rows.length) return;

    const tEnd = rows[rows.length - 1][0];
    const tStart = tEnd - WINDOW_S;
    let lo, hi;
    if (this.fixed) {
      [lo, hi] = this.fixed;
    } else {
      lo = Infinity; hi = -Infinity;
      for (const r of rows) {
        if (r[0] < tStart) continue;
        for (const l of this.lines) {
          const v = r[l.col];
          if (v < lo) lo = v;
          if (v > hi) hi = v;
        }
      }
      const mid = (lo + hi) / 2;
      const span = Math.max(hi - lo, this.minSpan) * 1.15;
      lo = mid - span / 2;
      hi = mid + span / 2;
    }
    const x = (t) => ((t - tStart) / WINDOW_S) * w;
    const y = (v) => h - ((v - lo) / (hi - lo)) * (h - 4) - 2;

    ctx.strokeStyle = this.grid;
    ctx.lineWidth = 1;
    if (lo < 0 && hi > 0) {
      ctx.beginPath();
      ctx.moveTo(0, y(0));
      ctx.lineTo(w, y(0));
      ctx.stroke();
    }
    ctx.fillStyle = this.muted;
    ctx.font = '10px system-ui';
    ctx.fillText(hi.toFixed(hi - lo < 5 ? 2 : 0), 3, 10);
    ctx.fillText(lo.toFixed(hi - lo < 5 ? 2 : 0), 3, h - 3);

    for (const l of this.lines) {
      ctx.strokeStyle = l.color;
      ctx.lineWidth = l.width || 1.3;
      ctx.setLineDash(l.dash ? [4, 3] : []);
      ctx.beginPath();
      let first = true;
      for (const r of rows) {
        if (r[0] < tStart) continue;
        const px = x(r[0]), py = y(r[l.col]);
        if (first) { ctx.moveTo(px, py); first = false; } else ctx.lineTo(px, py);
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);
  }
}

export const WINDOW_SECONDS = WINDOW_S;
