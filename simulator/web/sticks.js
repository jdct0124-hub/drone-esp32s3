// Stick virtual tactil / raton. x derecha +, y arriba +, en -1..1.
// springX / springY: vuelve al centro al soltar (el throttle no vuelve).

export class Stick {
  constructor(canvas, { springX = true, springY = true, startY = 0 } = {}) {
    this.c = canvas;
    this.ctx = canvas.getContext('2d');
    this.springX = springX;
    this.springY = springY;
    this.x = 0;
    this.y = startY;
    this.pointer = null;
    canvas.addEventListener('pointerdown', (e) => this.down(e));
    canvas.addEventListener('pointermove', (e) => this.move(e));
    canvas.addEventListener('pointerup', (e) => this.up(e));
    canvas.addEventListener('pointercancel', (e) => this.up(e));
    this.draw();
  }

  set(e) {
    const r = this.c.getBoundingClientRect();
    const pad = 18;
    const nx = ((e.clientX - r.left - pad) / (r.width - 2 * pad)) * 2 - 1;
    const ny = 1 - ((e.clientY - r.top - pad) / (r.height - 2 * pad)) * 2;
    this.x = Math.max(-1, Math.min(1, nx));
    this.y = Math.max(-1, Math.min(1, ny));
    this.draw();
  }

  down(e) {
    this.pointer = e.pointerId;
    this.c.setPointerCapture(e.pointerId);
    this.set(e);
  }

  move(e) {
    if (e.pointerId === this.pointer) this.set(e);
  }

  up(e) {
    if (e.pointerId !== this.pointer) return;
    this.pointer = null;
    if (this.springX) this.x = 0;
    if (this.springY) this.y = 0;
    this.draw();
  }

  // Muestra una posicion sin tocar (mando remoto en modo HIL).
  show(x, y) {
    this.x = x;
    this.y = y;
    this.draw();
  }

  draw() {
    const { ctx, c } = this;
    const w = c.width, h = c.height, pad = 18;
    ctx.clearRect(0, 0, w, h);
    ctx.strokeStyle = '#2a3340';
    ctx.lineWidth = 1;
    ctx.strokeRect(pad, pad, w - 2 * pad, h - 2 * pad);
    ctx.beginPath();
    ctx.moveTo(w / 2, pad); ctx.lineTo(w / 2, h - pad);
    ctx.moveTo(pad, h / 2); ctx.lineTo(w - pad, h / 2);
    ctx.stroke();
    const px = pad + ((this.x + 1) / 2) * (w - 2 * pad);
    const py = pad + ((1 - this.y) / 2) * (h - 2 * pad);
    ctx.fillStyle = this.pointer !== null ? '#4fa3ff' : '#8a96a6';
    ctx.beginPath();
    ctx.arc(px, py, 14, 0, Math.PI * 2);
    ctx.fill();
  }
}
