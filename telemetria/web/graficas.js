// Grafica de linea en SVG, sin librerias. La usan index.html (historico al
// pinchar un valor) y datos.html (sesiones guardadas).
//   graficaLinea(caja, { xs, ys, unidad, fmtX, fmtY, refs: [{v, texto, color}], vueltas: [{x, n}], alto })
// xs en segundos; los huecos de mas de 5 s cortan la linea. Al pasar el
// raton (o el dedo) muestra el valor.
'use strict';
function graficaLinea(caja, o) {
  const xs = o.xs || [], ys = o.ys || [];
  const fmtX = o.fmtX || (s => { s = Math.round(s); return Math.floor(s / 60) + ':' + String(s % 60).padStart(2, '0'); });
  const fmtY = o.fmtY || (v => (Math.abs(v) < 10 ? v.toFixed(2) : Math.round(v)));
  caja.innerHTML = '<svg role="img" style="display:block;width:100%;touch-action:none"></svg>' +
    '<div class="tipG" style="position:absolute;pointer-events:none;display:none;font-size:12px;padding:3px 7px;border-radius:5px;' +
    'white-space:nowrap;background:var(--tinta);color:var(--panel);font-variant-numeric:tabular-nums"></div>';
  caja.style.position = 'relative';
  const svg = caja.querySelector('svg'), tip = caja.querySelector('.tipG');
  const W = caja.clientWidth || 320, H = o.alto || 180, x0 = 40, x1 = W - 8, y0 = 10, y1 = H - 20;
  svg.setAttribute('viewBox', '0 0 ' + W + ' ' + H);
  svg.style.height = H + 'px';
  if (xs.length < 2) { svg.innerHTML = '<text x="' + x0 + '" y="' + H / 2 + '" style="font-size:12px;fill:var(--tinta2)">Sin datos</text>'; return; }
  const refs = (o.refs || []).filter(r => r.v != null);
  let lo = Math.min(...ys), hi = Math.max(...ys);
  for (const r of refs) { lo = Math.min(lo, r.v); hi = Math.max(hi, r.v); }
  if (o.desdeCero && lo > 0) lo = 0;
  if (hi === lo) { hi += 1; lo -= 1; }
  const pad = (hi - lo) * 0.08; hi += pad; lo -= o.desdeCero && lo === 0 ? 0 : pad;
  const t0 = xs[0], t1 = xs[xs.length - 1];
  const sx = t => x0 + (t - t0) / (t1 - t0 || 1) * (x1 - x0), sy = v => y1 - (v - lo) / (hi - lo) * (y1 - y0);
  let h = '';
  for (const v of [lo, (lo + hi) / 2, hi]) {
    h += '<line x1="' + x0 + '" x2="' + x1 + '" y1="' + sy(v) + '" y2="' + sy(v) + '" stroke="var(--borde)"/>' +
      '<text x="' + (x0 - 4) + '" y="' + (sy(v) + 3) + '" text-anchor="end" style="font-size:10px;fill:var(--tinta2)">' + fmtY(v) + '</text>';
  }
  for (const vu of o.vueltas || []) {
    if (vu.x < t0 || vu.x > t1) continue;
    h += '<line x1="' + sx(vu.x) + '" x2="' + sx(vu.x) + '" y1="' + y0 + '" y2="' + y1 + '" stroke="var(--borde)" stroke-dasharray="2 3"/>' +
      '<text x="' + (sx(vu.x) + 2) + '" y="' + (y0 + 8) + '" style="font-size:9px;fill:var(--tinta2)">' + vu.n + '</text>';
  }
  for (const r of refs) {
    h += '<line x1="' + x0 + '" x2="' + x1 + '" y1="' + sy(r.v) + '" y2="' + sy(r.v) + '" stroke="' + r.color + '" stroke-dasharray="5 3"/>' +
      '<text x="' + x1 + '" y="' + (sy(r.v) - 3) + '" text-anchor="end" style="font-size:10px;fill:' + r.color + '">' + r.texto + '</text>';
  }
  let d = '';
  for (let i = 0; i < xs.length; i++) d += (i && xs[i] - xs[i - 1] <= 5 ? 'L' : 'M') + sx(xs[i]).toFixed(1) + ' ' + sy(ys[i]).toFixed(1);
  h += '<path d="' + d + '" fill="none" stroke="var(--linea)" stroke-width="2" stroke-linejoin="round"/>';
  h += '<text x="' + x0 + '" y="' + (H - 4) + '" style="font-size:10px;fill:var(--tinta2)">' + fmtX(t0) + '</text>' +
    '<text x="' + x1 + '" y="' + (H - 4) + '" text-anchor="end" style="font-size:10px;fill:var(--tinta2)">' + fmtX(t1) + '</text>';
  h += '<line class="cz" y1="' + y0 + '" y2="' + y1 + '" stroke="var(--tinta2)" style="display:none"/><circle class="pt" r="4" fill="var(--linea)" stroke="var(--panel)" stroke-width="2" style="display:none"/>';
  svg.innerHTML = h;
  const cz = svg.querySelector('.cz'), pt = svg.querySelector('.pt');
  const mover = e => {
    const r = svg.getBoundingClientRect(), x = (e.clientX - r.left) * W / r.width;
    const s = t0 + (x - x0) / (x1 - x0) * (t1 - t0);
    let lo2 = 0, hi2 = xs.length - 1;
    while (hi2 - lo2 > 1) { const m = (lo2 + hi2) >> 1; xs[m] < s ? lo2 = m : hi2 = m; }
    const i = Math.abs(xs[lo2] - s) < Math.abs(xs[hi2] - s) ? lo2 : hi2;
    const px = sx(xs[i]), py = sy(ys[i]);
    cz.setAttribute('x1', px); cz.setAttribute('x2', px); cz.style.display = '';
    pt.setAttribute('cx', px); pt.setAttribute('cy', py); pt.style.display = '';
    tip.textContent = fmtX(xs[i]) + ' · ' + fmtY(ys[i]) + ' ' + (o.unidad || '') + (o.extra ? o.extra(i) : '');
    tip.style.display = 'block';
    const lx = px / W * r.width;
    tip.style.left = Math.min(Math.max(0, lx - tip.offsetWidth / 2), r.width - tip.offsetWidth) + 'px';
    tip.style.top = '-22px';
  };
  svg.addEventListener('pointermove', mover);
  svg.addEventListener('pointerdown', mover);
  svg.addEventListener('pointerleave', () => { tip.style.display = 'none'; cz.style.display = 'none'; pt.style.display = 'none'; });
}

// Variables de un punto del historico [lat, lon, km/h, rpm, bar, C, margen, vuelta en curso ms, n vuelta]
const VARIABLES = {
  t:   { i: 5, titulo: 'Temperatura del aceite', unidad: '°C', refs: [{ v: 125, texto: 'aviso 125 °C', color: 'var(--aviso)' }, { v: 135, texto: 'crítico 135 °C', color: 'var(--mal)' }] },
  p:   { i: 4, titulo: 'Presión del aceite', unidad: 'bar', desdeCero: true },
  m:   { i: 6, titulo: 'Margen de presión (sobre el mínimo)', unidad: 'bar', refs: [{ v: 0, texto: 'mínimo', color: 'var(--mal)' }] },
  rpm: { i: 3, titulo: 'Revoluciones', unidad: 'rpm', desdeCero: true },
  v:   { i: 2, titulo: 'Velocidad', unidad: 'km/h', desdeCero: true },
};
// Limites de la temperatura del aceite (decision de Ray, 28/11/2026)
const T_AVISO = 125, T_CRITICO = 135;

// filas: {seg: punto}. Devuelve xs, ys y los inicios de vuelta para graficaLinea.
function serieDe(filas, clave) {
  const V = VARIABLES[clave], ks = Object.keys(filas).map(Number).sort((a, b) => a - b);
  const xs = [], ys = [], vueltas = [];
  let nAnt = null;
  for (const k of ks) {
    const f = filas[k]; if (!f) continue;
    if (clave === 'm' && f[3] < 400) continue;          // margen solo con el motor en marcha
    xs.push(k); ys.push(f[V.i]);
    if (nAnt !== null && f[8] !== nAnt && f[8] > 0) vueltas.push({ x: k, n: f[8] });
    nAnt = f[8];
  }
  return { xs, ys, vueltas };
}
