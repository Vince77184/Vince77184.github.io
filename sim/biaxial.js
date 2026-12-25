/* Biaxial rig simulation: rig physics, text server (same commands as the real one) and LabVIEW-style VI.
   No library, no network, nothing real is driven. Forces come from a rubber-like model, not from measurements. */
(function () {
'use strict';
var root = document.getElementById('bsim');
if (!root || !window.BSIM_TEXT) return;
var LANG = (document.documentElement.lang || 'en').slice(0, 2);
if (!window.BSIM_TEXT[LANG]) LANG = 'en';
var TX = window.BSIM_TEXT[LANG];
function T(k) { var a = arguments; return String(TX[k] || window.BSIM_TEXT.en[k] || k).replace(/\{(\d)\}/g, function (_, i) { return a[+i + 1]; }); }
function num(x, n) { var s = Math.abs(x) < 0.5 * Math.pow(10, -n) ? (0).toFixed(n) : x.toFixed(n); s = s.replace('-', '\u2212'); return LANG === 'fr' || LANG === 'es' ? s.replace('.', ',') : s; }
function clamp(x, a, b) { return x < a ? a : x > b ? b : x; }
function smooth(a, b, x) { var t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }
function el(tag, cls, html) { var e = document.createElement(tag); if (cls) e.className = cls; if (html !== undefined) e.innerHTML = html; return e; }
function esc(s) { return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;'); }
var NS = 'http://www.w3.org/2000/svg';
var seed = 7; function rnd() { seed = (seed * 16807) % 2147483647; return seed / 2147483647; }
function gauss() { return Math.sqrt(-2 * Math.log(1 - Math.random())) * Math.cos(6.2831853 * Math.random()); }

/* ------------------------------------------------------------------ rig */
var AX = { A: '#ffb03a', B: '#4fd6b8' };
/* position in the drive frame: + towards the centre, limits of the real software */
var arms = [
  { id: 1, axis: 'A', side: -1, ang: 225, init: -32.5, cell: false },
  { id: 2, axis: 'B', side: 1, ang: 315, init: -29.5, cell: false },
  { id: 3, axis: 'B', side: -1, ang: 135, init: -29.5, cell: true },
  { id: 4, axis: 'A', side: 1, ang: 45, init: -32.5, cell: true }];
var ACC = 60, LIM_OUT = -97, L0 = 63, HALF = L0 / 2;
arms.forEach(function (a, i) { a.x = a.init - [26, 31, 22, 29][i]; a.v = 0; a.a = 0; a.target = a.x; a.vmax = 5; a.torque = false; a.halt = false; a.rec = 0; a.f = 0; a.fmax = 0; });
function disp(a) { return a.init - a.x; }                       /* outwards from the initial position, mm */
function limIn(a) { return a.init + (rig.spec === 'ok' ? 0 : 5); }
var rig = { spec: 'none', q: { A: 0, B: 0 }, fe: { A: 0, B: 0 }, F: { A: 0, B: 0 }, lam: { A: 1, B: 1 }, lmax: 1, frames: 0, pulses: false, tcam: 0, zero: { 3: 248, 4: -14 } };
var MU = 50, JM = 13, BREAK = 7.6;

function stepRig(dt) {
  arms.forEach(function (a) {
    var v0 = a.v, want = 0;
    if (a.torque && !a.halt) {
      var d = a.target - a.x;
      want = Math.sign(d) * Math.min(a.vmax, Math.sqrt(2 * ACC * Math.abs(d)));
      if (Math.abs(d) < 0.004 && Math.abs(a.v) < 0.8) { a.x = a.target; a.v = 0; a.a = 0; return; }
    }
    a.v += clamp(want - a.v, -ACC * dt, ACC * dt);
    a.x = clamp(a.x + a.v * dt, LIM_OUT, limIn(a));
    a.a = (a.v - v0) / dt;
  });
  var g = {}; arms.forEach(function (a) { g[a.axis] = (g[a.axis] || 0) + disp(a); });
  ['A', 'B'].forEach(function (k) { rig.lam[k] = Math.max(1, 1 + g[k] / L0); });
  var fa = 0, fb = 0;
  if (rig.spec === 'ok') {
    var la = rig.lam.A, lb = rig.lam.B, l3 = 1 / (la * lb), I = la * la + lb * lb + l3 * l3 - 3;
    var c = MU * JM / Math.max(1, JM - I);
    fa = Math.max(0, c * (la - l3 * l3 / la)); fb = Math.max(0, c * (lb - l3 * l3 / lb));
    if (la === 1 && lb === 1) fa = fb = 0;
    rig.lmax = Math.max(rig.lmax, la, lb);
    if (I > BREAK) { rig.spec = 'broken'; rig.torn = { A: la, B: lb }; }
  }
  [['A', fa], ['B', fb]].forEach(function (p) {                  /* one Maxwell branch: rate effect and relaxation */
    var k = p[0]; rig.q[k] += 0.4 * (p[1] - rig.fe[k]); rig.q[k] -= rig.q[k] * dt / 1.4; rig.fe[k] = p[1];
    if (rig.spec !== 'ok') rig.q[k] = 0;
    rig.F[k] = Math.max(0, p[1] + rig.q[k]);
  });
  if (rig.pulses) { rig.tcam += dt; rig.frames = Math.floor(rig.tcam * 100) + 1; }
}

/* ------------------------------------------------------ specimen geometry */
var outline = (function () {
  var p = [], hw = 5.3, c = 20.5, s = Math.SQRT1_2;
  function seg(a, b, n) { for (var i = 0; i < n; i++) p.push([a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n]); }
  for (var k = 0; k < 4; k++) {
    var q = [], P = p; p = [];
    var lo = [(c + hw) * s, (c - hw) * s];
    seg([lo[0], -lo[1]], [31.5, -24], 5); seg([31.5, -24], [55, -24], 2); seg([55, -24], [55, 24], 2); seg([55, 24], [31.5, 24], 2); seg([31.5, 24], lo, 5);
    for (var i = 0; i <= 10; i++) { var t = -Math.PI / 2 - Math.PI * i / 10, u = c + hw * Math.cos(t + 0) * 0, e = c - hw * Math.sin(Math.PI * i / 10), n = hw * Math.cos(Math.PI * i / 10); p.push([(e + n) * s, (e - n) * s]); }
    q = p; p = P;
    q.forEach(function (v) { var x = v[0], y = v[1]; for (var r = 0; r < k; r++) { var tx = -y; y = x; x = tx; } p.push([x, y]); });
  }
  return p;
})();
function gfun(s) { var t = Math.min(1, s / HALF); return t + 0.09 * Math.sin(Math.PI * t); }
/* reference point (a, b) in mm -> deformed point; d = [A+, A-, B+, B-] arm displacements */
function deform(a, b, d) {
  var aa = Math.abs(a), ab = Math.abs(b);
  var la = 1 + Math.max(0, d[0] + d[1]) / L0, lb = 1 + Math.max(0, d[2] + d[3]) / L0;
  var wa = 1 - smooth(13, HALF, ab), wb = 1 - smooth(13, HALF, aa);
  var na = 1 - 0.34 * (1 - 1 / Math.sqrt(lb)) * Math.sin(Math.PI * clamp((ab - 6) / 25.5, 0, 1));
  var nb = 1 - 0.34 * (1 - 1 / Math.sqrt(la)) * Math.sin(Math.PI * clamp((aa - 6) / 25.5, 0, 1));
  if (d[4]) return [a * na + (a > 0 ? d[0] : -d[1]) * gfun(aa) * wa, b * nb + d[2] * Math.pow(clamp((b - CUT) / (HALF - CUT), 0, 1), 1.3) * wb]; /* torn: free edge at CUT */
  return [a * na + (a > 0 ? d[0] : -d[1]) * gfun(aa) * wa, b * nb + (b > 0 ? d[2] : -d[3]) * gfun(ab) * wb];
}
function toXY(p) { return [(p[0] + p[1]) * Math.SQRT1_2, (p[0] - p[1]) * Math.SQRT1_2]; }
function dvec() { return [disp(arms[3]), disp(arms[0]), disp(arms[1]), disp(arms[2])]; }
var CUT = -21;                                                 /* the tear crosses the neck of arm 3 */
function tear(b0, a) { return b0 + 1.6 * Math.sin(a * 1.1) + 0.9 * Math.sin(a * 2.7); }
function clipPart(keepCentre) {                                /* reference outline cut along the tear line */
  var out = [], n = outline.length;
  function inside(p) { return Math.abs(p[0]) > 25 ? keepCentre : (keepCentre ? p[1] > CUT : p[1] <= CUT); }
  for (var i = 0; i < n; i++) {
    var p = outline[i], q = outline[(i + 1) % n], ip = inside(p), iq = inside(q);
    if (ip) out.push(p);
    if (ip !== iq && Math.abs(p[0]) <= 25 && Math.abs(q[0]) <= 25 && q[1] !== p[1]) {
      var t = (CUT - p[1]) / (q[1] - p[1]), x = p[0] + t * (q[0] - p[0]);
      out.push([x, CUT]);
      if (ip) for (var j = 1; j < 14; j++) { var xx = x + (-2 * x) * j / 14; out.push([xx, tear(CUT, xx)]); }
    }
  }
  return out;
}
var partC = clipPart(true), partE = clipPart(false);
function pathOf(poly, d) { var s = ''; for (var i = 0; i < poly.length; i++) { var p = toXY(deform(poly[i][0], poly[i][1], d)); s += (i ? 'L' : 'M') + p[0].toFixed(1) + ' ' + p[1].toFixed(1); } return s + 'Z'; }
function tornVec(d, end) { return end ? [2, 2, 0, d[3]] : [d[0], d[1], Math.max(d[2], 0), 0, true]; }

/* ---------------------------------------------------------------- server */
var server = {
  busy: false, action: '', step: 'IDLE', progress: 0, log: [], contact: 0, gen: null, wait: null, initOk: false, mounted: false, ready: false, clock: 0,
  say: function (key, bad) { var a = [].slice.call(arguments, 2), d = new Date(), s = T.apply(null, [key].concat(a)); this.log.push({ t: d.toTimeString().slice(0, 8), s: s, bad: !!bad }); if (this.log.length > 60) this.log.shift(); this.n = (this.n || 0) + 1; },
  run: function (name, gen) { this.busy = true; this.action = name; this.progress = 0; this.gen = gen; this.wait = null; this.contact = 0; },
  end: function () { this.busy = false; this.action = ''; this.gen = null; this.wait = null; },
  tick: function (dt, wall) {
    this.clock += dt;
    if (this.busy) { this.contact += wall; if (this.contact > 3 && !this.stopping) { this.say('j_wd', true); this.arret(true); } }
    var guard = 0;
    while (this.gen && guard++ < 8) {
      if (this.wait) { if (typeof this.wait === 'number') { this.wait -= dt; if (this.wait > 0) return; } else if (!this.wait(dt)) return; }
      var r = this.gen.next(); if (r.done) { this.end(); return; } this.wait = r.value; dt = 0;
    }
  },
  torque: function (on) { arms.forEach(function (a) { a.torque = on; if (on) { a.halt = false; a.target = a.x; } }); },
  arret: function (quiet) {
    if (!quiet) this.say('j_stop', true);
    this.stopping = true; var me = this;
    this.gen = null; arms.forEach(function (a) { a.halt = true; });
    this.run('ARRET', (function* () {
      me.step = 'STOP';
      yield function () { return arms.every(function (a) { return Math.abs(a.v) < 0.01; }); };
      yield 0.25;
      yield* safe();
      me.stopping = false; me.ready = false; me.initOk = false;
    })());
    return 'OK ' + 'arret en cours';
  },
  command: function (line) {
    this.contact = 0;
    var f = line.trim().split(';'), c = f[0];
    if (c === 'ETAT') return JSON.stringify({ simulation: true, occupe: this.busy, progression: Math.round(this.progress), etape: this.step, message: this.log.length ? this.log[this.log.length - 1].s : '',
      bras: arms.map(function (a) { return { nom: 'Bras_' + a.id, position_um: Math.round(a.x * 1000), pret: a.torque, ref: true, defaut: false }; }) });
    if (c === 'ARRET') { this.reply = ['a_stop', false]; return this.arret(false); }
    if (this.busy) { this.reply = ['e_busy', true]; return 'ERREUR deja occupe'; }
    if (c === 'INITIALE') { this.reply = ['a_init', false]; this.run('INITIALE', seqInitial()); return 'OK position initiale lance'; }
    if (c === 'LANCER') {
      if (!this.ready || rig.spec !== 'ok') { this.reply = ['e_init', true]; return "ERREUR position initiale non atteinte : INITIALE d'abord, puis l'eprouvette"; }
      this.reply = ['a_test', false]; this.run('LANCER', seqTest(cfg.motion, cfg.stroke, cfg.speed)); return 'OK essai demo lance';
    }
    return 'ERREUR commande inconnue';
  }
};
var arrived = function () { return arms.every(function (a) { return a.x === a.target && a.v === 0; }); };
function* safe() {
  server.step = 'SAFE'; rig.pulses = false;
  arms.forEach(function (a) { a.halt = true; });
  yield 0.3; server.torque(false); arms.forEach(function (a) { a.v = 0; a.target = a.x; });
  server.say('j_safe'); if (rec) rec.open = false;
  server.step = 'IDLE';
}
function* seqInitial() {
  if (rig.spec !== 'none') { rig.spec = 'none'; server.say('j_rem'); }
  server.ready = false; rig.frames = 0; rig.tcam = 0; rig.lmax = 1; rec = null; arms.forEach(function (a) { a.fmax = 0; });
  server.step = 'ENABLE'; yield 0.35; server.torque(true); server.say('j_enable');
  server.step = 'INITIAL_POS'; server.say('j_init');
  var far = Math.max.apply(null, arms.map(function (a) { return Math.abs(a.x - a.init); })) || 1;
  arms.forEach(function (a) { a.vmax = 12; a.rec = 100; a.target = a.init; });
  yield function () { server.progress = 100 * (1 - Math.max.apply(null, arms.map(function (a) { return Math.abs(a.x - a.init); })) / far); return arrived(); };
  yield 0.25; server.progress = 100; server.say('j_initok'); server.initOk = true; server.step = 'IDLE'; ui.askMount();
}
function* seqTest(motion, stroke, speed) {
  server.ready = false; server.initOk = false; server.step = 'PREFLIGHT'; yield 0.4; server.say('j_check');
  server.step = 'ENABLE'; yield 0.3; server.torque(true); server.say('j_enable');
  server.step = 'ARM'; server.say('j_zero');
  rec = { open: true, t0: server.clock + 1, h: [], n0: server.clock, motion: motion, brk: false, stroke: stroke, speed: speed, d0: 0 }; arms.forEach(function (a) { a.fmax = 0; });
  yield 1;
  server.step = 'TRIGGER'; server.say('j_trig'); rig.frames = 0; rig.tcam = 0; rig.pulses = true;
  yield 0.02;
  server.step = 'TEST';
  var phases = motion === 'equi' ? ['AB'] : motion === 'uni' ? ['A'] : ['A', 'B'], total = phases.length * stroke, done = 0;
  for (var i = 0; i < phases.length; i++) {
    arms.forEach(function (a) { if (phases[i].indexOf(a.axis) >= 0) { a.vmax = speed; a.rec = 100 + Math.round(stroke / 5); a.target = a.init - stroke; } });
    yield (function (ph) { return function () { var a = arms[ph.indexOf('A') >= 0 ? 3 : 2]; server.progress = 95 * (done + disp(a)) / total; return arrived() || rec.stop; }; })(phases[i]);
    if (rec.stop) return;
    done += stroke; if (i < phases.length - 1) yield 0.5;
  }
  server.step = 'HOLD'; server.say('j_hold'); yield 2; server.progress = 100;
  rig.pulses = false; rec.samples = Math.round((server.clock - rec.n0) * 2000);
  yield* safe();
  server.say('j_done', false, rig.frames, rec.samples);
}

/* ------------------------------------------------------- recording 50 Hz */
var rec = null, live = [], sampAcc = 0;
function sample() {
  var s = cfg.avg ? 2 / Math.sqrt(20) : 2, t = server.clock, f3 = rig.F.B + s * gauss(), f4 = rig.F.A + s * gauss();
  arms[2].f = f3; arms[3].f = f4;
  var row = { t: t, f3: f3, f4: f4, x: arms.map(function (a) { return a.x; }), v: arms.map(function (a) { return a.v; }), a: arms.map(function (a) { return a.a; }), d3: disp(arms[2]), d4: disp(arms[3]) };
  live.push(row); while (live.length && live[0].t < t - 14) live.shift();
  if (rec && rec.open) {
    rec.h.push(row);
    arms[2].fmax = Math.max(arms[2].fmax, f3); arms[3].fmax = Math.max(arms[3].fmax, f4);
    if (server.step === 'TEST' || server.step === 'HOLD') {
      var top = Math.max(f3, f4);
      if (cfg.limit && top > cfg.limit && !rec.stop) { rec.stop = true; server.say('j_limit', true, num(top, 0), cfg.limit); server.arret(true); }
      if (!rec.brk && ((arms[2].fmax > 40 && f3 < 0.5 * arms[2].fmax) || (arms[3].fmax > 40 && f4 < 0.5 * arms[3].fmax))) { rec.brk = true; rec.stop = true; rec.tb = t; server.say('j_break', true); server.arret(true); }
    }
  }
}
function results() {
  if (!rec || !rec.h.length) return null;
  var pre = rec.h.filter(function (r) { return r.t < rec.t0; }), m = 0, s = 0;
  pre.forEach(function (r) { m += r.f4; }); m /= pre.length || 1; pre.forEach(function (r) { s += (r.f4 - m) * (r.f4 - m); });
  var vmax = 0; rec.h.forEach(function (r) { vmax = Math.max(vmax, Math.abs(r.v[3])); });
  var a = null, b = null; rec.h.forEach(function (r) { var v = Math.abs(r.v[3]); if (a === null && v > 0.1 * vmax && vmax > 0.1) a = r.t; if (b === null && v > 0.9 * vmax && vmax > 0.1) b = r.t; });
  return { noise: Math.sqrt(s / Math.max(1, pre.length - 1)), ramp: a !== null && b !== null ? Math.max(0.02, (b - a) / 0.8) : null };
}

/* --------------------------------------------------------------- settings */
var cfg = { motion: 'equi', stroke: 25, pct: 40, speed: 6.8, limit: 0, avg: false, scale: 1 };

/* -------------------------------------------------------------- interface */
var ui = {};
root.className = 'bsim'; root.setAttribute('data-l', LANG); root.innerHTML = '';
root.appendChild(el('div', 'bs-title', '<svg width="18" height="18" viewBox="-9 -9 18 18" aria-hidden="true"><g transform="rotate(45)"><path d="M-8-2.6H-2.6V-8H2.6V-2.6H8V2.6H2.6V8H-2.6V2.6H-8Z" fill="#ffb03a"/><rect x="-2" y="-2" width="4" height="4" fill="#35383d"/></g></svg><b dir="ltr">Banc_START.vi</b><span class="bs-badge">' + T('sim') + '</span>'));
var bar = el('div', 'bs-bar'); root.appendChild(bar);
function icon(label, svg) { var b = el('button', 'bs-ic', svg); b.type = 'button'; b.title = label; b.setAttribute('aria-label', label); bar.appendChild(b); return b; }
ui.run = icon(T('run'), '<svg width="20" height="16" viewBox="0 0 20 16"><path d="M1 5h9V1l9 7-9 7v-4H1z" fill="#fff" stroke="#1b1c1e" stroke-width="1.4"/></svg>');
ui.abort = icon(T('abort'), '<svg width="17" height="17" viewBox="0 0 17 17"><path d="M5.5 1h6L16 5.500v6L11.500 16h-6L1 11.500v-6z" fill="#d23b30" stroke="#5d120d"/></svg>');
var tabs = el('div', 'bs-tabs'); tabs.setAttribute('role', 'tablist'); bar.appendChild(tabs);
ui.tabF = el('button', 'tx', T('front')); ui.tabD = el('button', 'tx', T('diag'));
[ui.tabF, ui.tabD].forEach(function (b, i) { b.type = 'button'; b.setAttribute('role', 'tab'); b.setAttribute('aria-selected', String(!i)); tabs.appendChild(b); });
bar.appendChild(el('span', 'bs-sp'));
function segment(items, val, fn, label) {
  var s = el('span', 'bs-seg'); s.setAttribute('role', 'group'); if (label) s.setAttribute('aria-label', label);
  items.forEach(function (it) { var b = el('button', 'tx', it[1]); b.type = 'button'; b.setAttribute('aria-pressed', String(it[0] === val)); b.onclick = function () { [].forEach.call(s.children, function (c) { c.setAttribute('aria-pressed', String(c === b)); }); fn(it[0]); }; s.appendChild(b); });
  return s;
}
bar.appendChild(segment([[1, '×1'], [2, '×2'], [4, '×4']], 1, function (v) { cfg.scale = v; }, T('time')));
ui.full = icon(T('full'), '<svg width="16" height="16" viewBox="0 0 16 16" fill="none" stroke="#1b1c1e" stroke-width="1.700"><path d="M1 5V1h4M11 1h4v4M15 11v4h-4M5 15H1v-4"/></svg>');
if (root.requestFullscreen) ui.full.onclick = function () { document.fullscreenElement ? document.exitFullscreen() : root.requestFullscreen(); }; else ui.full.remove();

var front = el('div', 'bs-front'), diag = el('div', 'bs-bd'); diag.hidden = true; root.appendChild(front); root.appendChild(diag);
function show(d) { diag.hidden = !d; front.hidden = d; ui.tabF.setAttribute('aria-selected', String(!d)); ui.tabD.setAttribute('aria-selected', String(d)); draw(true); }
ui.tabF.onclick = function () { show(false); }; ui.tabD.onclick = function () { show(true); };
var fp = el('div', 'bs-fp'); front.appendChild(fp);

/* rig drawing (millimetres; the centre is to scale, the frame is shortened) */
var bench = el('div', 'bs-bench'); fp.appendChild(bench);
var stage = el('div', 'bs-stage'); bench.appendChild(stage);
function finH() { var s = ''; for (var i = 0; i < 5; i++) s += '<path d="M' + (268 + i * 8) + '-17V17" stroke="#6d7278" stroke-width="1.500"/>'; return s; }
var armFixed = function (a) {
  return '<g transform="rotate(' + a.ang + ')">' +
    [-47, 33].map(function (y) { return '<rect x="138" y="' + y + '" width="190" height="14" fill="url(#bsAl)" stroke="#5a5f65" stroke-width=".8"/><path d="M138 ' + (y + 5) + 'H328M138 ' + (y + 9) + 'H328" stroke="#7d838a" stroke-width="1"/>'; }).join('') +
    '<rect x="160" y="-24" width="100" height="48" rx="3" fill="url(#bsCy)" stroke="#555a60"/><path d="M160-12H260M160 12H260" stroke="#9aa0a6" stroke-width="1"/><rect x="156" y="-19" width="9" height="38" rx="2" fill="#6f757c"/>' +
    '<rect x="260" y="-20" width="52" height="40" rx="3" fill="#8b9198" stroke="#4d5257"/>' + finH() + '</g>';
};
var armMoving = function (a) {
  var col = AX[a.axis];
  return '<g class="bs-arm" data-i="' + (a.id - 1) + '" transform="rotate(' + a.ang + ')"><g class="mv">' +
    '<rect x="50" y="-30" width="130" height="60" fill="transparent"/>' +
    '<rect x="62" y="-6.500" width="130" height="13" fill="url(#bsRod)" stroke="#5a5f65" stroke-width=".7"/>' +
    (a.cell ? '<rect x="72" y="-15" width="26" height="30" rx="3" fill="#d9dde1" stroke="#4b5056"/><rect x="72" y="-15" width="26" height="6" fill="' + col + '"/><path d="M85 15v9" stroke="#111" stroke-width="2.500" fill="none"/>' : '<rect x="72" y="-9" width="22" height="18" rx="2" fill="#a9afb5" stroke="#5a5f65"/>') +
    '<path d="M33-25H62V25H33L31.500 23.500V-23.500Z" fill="#b9bfc5" stroke="#43484d"/><path d="M33-25H62V-19H33z" fill="' + col + '"/>' +
    '<g fill="#3a3e43">' + [[40, -12], [52, -12], [40, 12], [52, 12]].map(function (p) { return '<circle cx="' + p[0] + '" cy="' + p[1] + '" r="3.400"/>'; }).join('') + '</g>' +
    '<path class="hl" d="M31-27H64V27H31Z" fill="none" stroke="#fff" stroke-width="2"/></g></g>';
};
var tags = { 1: [-232, -62, 'start'], 2: [232, -62, 'end'], 3: [-232, 44, 'start'], 4: [232, 44, 'end'] };
stage.innerHTML = '<svg viewBox="-238 -238 476 476" role="img" aria-label="' + esc(T('bench')) + '"><defs>' +
  '<linearGradient id="bsAl" x2="0" y2="1"><stop stop-color="#d3d7db"/><stop offset="1" stop-color="#9ba1a7"/></linearGradient>' +
  '<linearGradient id="bsCy" x2="0" y2="1"><stop stop-color="#8d939a"/><stop offset=".35" stop-color="#e4e7ea"/><stop offset="1" stop-color="#7c8289"/></linearGradient>' +
  '<linearGradient id="bsRod" x2="0" y2="1"><stop stop-color="#8a9097"/><stop offset=".4" stop-color="#f2f4f5"/><stop offset="1" stop-color="#8a9097"/></linearGradient>' +
  '<radialGradient id="bsPl"><stop stop-color="#e9ebed"/><stop offset="1" stop-color="#a9aeb3"/></radialGradient></defs>' +
  '<circle r="146" fill="#191b1e"/><circle r="134" fill="url(#bsPl)"/><circle class="ring" r="139" fill="none" stroke="#fdfdf6" stroke-width="7"/>' +
  '<g class="fix2"></g><g class="movs">' + arms.map(armMoving).join('') + '</g><g class="spec"><path class="sp2"/><path class="sp1"/><g class="dots" fill="#20262b"></g></g><g class="top"></g><g class="fix" pointer-events="none">' + arms.map(armFixed).join('') + '</g>' +
  '<path d="M-7 0H7M0-7V7" stroke="#b3261e" stroke-width="1" class="cross"/>' +
  arms.map(function (a) { var t = tags[a.id], x = t[0]; return '<g class="bs-tag" data-i="' + (a.id - 1) + '" text-anchor="' + t[2] + '" font-family="IBM Plex Sans, sans-serif"><text x="' + x + '" y="' + t[1] + '" fill="' + AX[a.axis] + '" font-size="13" font-weight="600">' + esc(T('armn', a.id)) + '</text><text class="p" x="' + x + '" y="' + (t[1] + 16) + '" fill="#fff" font-size="12.500" font-family="IBM Plex Mono, monospace"></text>' + (a.cell ? '<text class="f" x="' + x + '" y="' + (t[1] + 32) + '" fill="#fff" font-size="12.500" font-family="IBM Plex Mono, monospace"></text>' : '') + '</g>'; }).join('') + '</svg>';
var svg = stage.firstChild, mv = [].slice.call(svg.querySelectorAll('.mv')), sp1 = svg.querySelector('.sp1'), sp2 = svg.querySelector('.sp2'), ring = svg.querySelector('.ring'), dotsG = svg.querySelector('.dots'), cross = svg.querySelector('.cross');
/* the clamped ends of the specimen sit under the grips: redraw the grips above it */
var topG = svg.querySelector('.top'); topG.innerHTML = arms.map(function (a) { return '<g transform="rotate(' + a.ang + ')" pointer-events="none"><g class="mv2"><path d="M33-25H62V25H33L31.500 23.500V-23.500Z" fill="#b9bfc5" stroke="#43484d"/><path d="M33-25H62V-19H33z" fill="' + AX[a.axis] + '"/><g fill="#3a3e43"><circle cx="40" cy="-10" r="3.400"/><circle cx="53" cy="-10" r="3.400"/><circle cx="40" cy="12" r="3.400"/><circle cx="53" cy="12" r="3.400"/></g></g></g>'; }).join('');
var mv2 = [].slice.call(topG.querySelectorAll('.mv2'));
[sp1, sp2].forEach(function (p) { p.setAttribute('fill', '#cfe6ee'); p.setAttribute('fill-opacity', '.93'); p.setAttribute('stroke', '#47707f'); p.setAttribute('stroke-width', '1.200'); });
function inSpec(x, y) { var c = false, o = outline; for (var i = 0, j = o.length - 1; i < o.length; j = i++) if ((o[i][1] > y) !== (o[j][1] > y) && x < (o[j][0] - o[i][0]) * (y - o[i][1]) / (o[j][1] - o[i][1]) + o[i][0]) c = !c; return c; }
var dots = []; while (dots.length < 90) { var dx = (rnd() - 0.5) * 62, dy = (rnd() - 0.5) * 62; if (inSpec(dx, dy)) { var c0 = document.createElementNS(NS, 'circle'); c0.setAttribute('r', (0.6 + rnd() * 0.7).toFixed(2)); dotsG.appendChild(c0); dots.push([dx, dy, c0]); } }
var tagP = [].map.call(svg.querySelectorAll('.bs-tag'), function (g) { return { p: g.querySelector('.p'), f: g.querySelector('.f') }; });

ui.dlg = el('div', 'bs-dlg', '<p class="tx">' + T('dlg') + '</p>'); ui.dlg.hidden = true; ui.dlg.setAttribute('role', 'alertdialog');
ui.ok = el('button', 'bs-demo tx', T('ok')); ui.ok.type = 'button'; ui.dlg.appendChild(ui.ok); stage.appendChild(ui.dlg);
ui.hint = el('div', 'bs-hint tx'); ui.hint.setAttribute('aria-live', 'polite'); bench.appendChild(ui.hint);
var vis = el('div', 'bs-vision'); bench.appendChild(vis);
var cam = el('canvas'); cam.setAttribute('role', 'img'); cam.setAttribute('aria-label', T('camv')); vis.appendChild(cam);
var dl = el('dl', '', '<dt class="tx">' + T('cam') + '</dt><dd data-k="fr">0</dd><dt class="tx">' + T('stA') + '</dt><dd data-k="la">1.00</dd><dt class="tx">' + T('stB') + '</dt><dd data-k="lb">1.00</dd><dt class="tx">' + T('spec') + '</dt><dd data-k="sp"></dd><dt class="tx" style="grid-column:1/-1">' + T('strain') + '</dt><div class="bs-cbar"></div><div class="bs-cbl"><span>1</span><span>' + num(1.75, 2) + '</span><span>' + num(2.5, 1) + '</span></div>');
vis.appendChild(dl); var ddv = {}; [].forEach.call(dl.querySelectorAll('[data-k]'), function (d) { ddv[d.getAttribute('data-k')] = d; });

/* settings */
var set = el('div', 'bs-set'); fp.appendChild(set);
function row(label, node, out) { var r = el('div', 'bs-row'), l = el(node.tagName === 'INPUT' ? 'label' : 'span', 'lb tx', label); if (node.tagName === 'INPUT') { node.id = 'bs' + Math.random().toString(36).slice(2, 8); l.htmlFor = node.id; } r.appendChild(l); r.appendChild(node); if (out) r.appendChild(out); set.appendChild(r); return r; }
function range(min, max, step, val, fn) { var i = el('input'); i.type = 'range'; i.min = min; i.max = max; i.step = step; i.value = val; i.oninput = function () { fn(+i.value); }; fn(+val); return i; }
row(T('motion'), segment([['equi', T('equi')], ['uni', T('uni')], ['seq', T('seq')]], 'equi', function (v) { cfg.motion = v; }, T('motion')));
var oS = el('output'), oV = el('output'), oL = el('output');
row(T('stroke'), range(5, 45, 5, 25, function (v) { cfg.stroke = v; oS.innerHTML = v + ' mm · <span class="tx">' + T('line', 100 + v / 5) + '</span>'; }), oS);
row(T('speed'), range(6, 100, 1, 40, function (v) { cfg.pct = v; cfg.speed = 0.17 * v; oV.textContent = num(cfg.speed, 2) + ' mm/s · ' + v + ' %'; }), oV);
row(T('limit'), range(50, 400, 10, 400, function (v) { cfg.limit = v >= 400 ? 0 : v; oL.innerHTML = cfg.limit ? v + ' N' : '<span class="tx">' + T('off') + '</span>'; }), oL);
var chk = el('label', 'bs-chk', '<input type="checkbox"><span class="tx">' + T('avg') + '</span>'); chk.firstChild.onchange = function () { cfg.avg = this.checked; }; set.appendChild(chk);

/* buttons */
var act = el('div', 'bs-act'); fp.appendChild(act); var btns = el('div', 'bs-btns'); act.appendChild(btns);
function btn(cls, t) { var b = el('button', cls + ' tx', t); b.type = 'button'; btns.appendChild(b); return b; }
ui.demo = btn('bs-demo', T('demo')); ui.init = btn('bs-big init', T('init')); ui.go = btn('bs-big go', T('start')); ui.stop = btn('bs-big halt', T('stop'));
var prog = el('div', 'bs-prog', '<span class="st">IDLE</span><div class="trk"><i></i></div>'); act.appendChild(prog);
ui.rep = el('div', 'bs-rep tx'); ui.rep.setAttribute('aria-live', 'polite'); act.appendChild(ui.rep);

/* plots */
var plots = el('div', 'bs-plots'); fp.appendChild(plots);
function plot(options, keys) {
  var p = el('div', 'bs-plot'), h = el('div', 'bs-ph'), s = el('select', 'tx'); s.setAttribute('aria-label', T('choose'));
  options.forEach(function (o) { var e = el('option', '', T(o)); e.value = o; s.appendChild(e); }); h.appendChild(s);
  var k = keys.map(function (q) { var e = el('span', 'bs-key', '<i class="' + (q.dash ? 'dash' : '') + '" style="border-color:' + q.col + '"></i><span class="tx">' + T('armn', q.id) + '</span><b style="font-weight:500"></b>'); h.appendChild(e); return e.lastChild; });
  var c = el('canvas'); var cw = el('div', 'bs-cv'); cw.appendChild(c); p.appendChild(h); p.appendChild(cw); plots.appendChild(p);
  var o = { sel: s, cv: c, keys: k, def: keys, mx: null };
  c.onpointermove = function (e) { var r = c.getBoundingClientRect(); o.mx = e.clientX - r.left; }; c.onpointerleave = function () { o.mx = null; };
  return o;
}
var P1 = plot(['p_ft', 'p_fd'], [{ id: 4, col: AX.A }, { id: 3, col: AX.B }]);
var P2 = plot(['p_x', 'p_v', 'p_a'], [{ id: 1, col: AX.A, dash: true }, { id: 4, col: AX.A }, { id: 2, col: AX.B, dash: true }, { id: 3, col: AX.B }]);

/* arms table, log, results */
var at = el('div', 'bs-arms'); fp.appendChild(at);
at.innerHTML = '<table><thead><tr><th class="tx">' + T('arm') + '</th><th class="tx">' + T('torque') + '</th><th class="tx opt">' + T('refd') + '</th><th class="n tx">' + T('pos') + ' (mm)</th><th class="n tx opt">' + T('vel') + ' (mm/s)</th><th class="tx">' + T('jog') + '</th></tr></thead><tbody>' +
  arms.map(function (a) { return '<tr><td><span class="bs-dot" style="background:' + AX[a.axis] + '"></span>' + a.id + '</td><td><span class="bs-led"></span></td><td class="opt"><span class="bs-led on"></span></td><td class="n"></td><td class="n opt"></td><td><span class="bs-jog"><button type="button" data-d="-1" title="' + esc(T('out', a.id)) + '" aria-label="' + esc(T('out', a.id)) + '">−</button><button type="button" data-d="1" title="' + esc(T('inn', a.id)) + '" aria-label="' + esc(T('inn', a.id)) + '">+</button></span></td></tr>'; }).join('') + '</tbody></table>';
var trs = [].map.call(at.querySelectorAll('tbody tr'), function (r) { return { led: r.querySelector('.bs-led'), pos: r.children[3], vel: r.children[4], b: r.querySelectorAll('button') }; });
var side = el('div', 'bs-side'); fp.appendChild(side);
ui.log = el('ul', 'bs-log'); ui.log.setAttribute('role', 'log'); ui.log.tabIndex = 0; side.appendChild(ui.log);
var res = el('div', 'bs-res', '<dl>' + [['r_f3', 'N'], ['r_f4', 'N'], ['r_st', ''], ['r_fr', ''], ['r_ramp', 's'], ['r_noise', 'N']].map(function (q) { return '<div><dt class="tx">' + T(q[0]) + '</dt><dd>–</dd></div>'; }).join('') + '</dl>'); front.appendChild(res);
var rdd = [].slice.call(res.querySelectorAll('dd')); ui.csv = el('button', 'bs-csv tx', T('csv')); ui.csv.type = 'button'; ui.csv.disabled = true; res.firstChild.appendChild(ui.csv);

/* ------------------------------------------------------------ VI behaviour */
var vi = { on: true, acc: 0, wall: 0, frozen: false, last: null, tcp: [], etat: 0 };
function wire(line) {                                          /* TCP Write, then TCP Read */
  var ans = server.command(line);
  if (line === 'ETAT') { vi.etat++; var L = vi.tcp[vi.tcp.length - 1]; if (L && L.o === 'ETAT') { L.i = ans; L.n++; } else vi.tcp.push({ o: line, i: ans, n: 1 }); }
  else vi.tcp.push({ o: line, i: ans, n: 1 });
  if (vi.tcp.length > 40) vi.tcp.shift();
  bd.fire(line.split(';')[0]); return ans;
}
function send(line) {
  if (!vi.on) { reply('e_vi', true); return false; }
  server.reply = null; var ans = wire(line), bad = ans.indexOf('ERREUR') === 0;
  if (server.reply) reply(server.reply[0], bad); return !bad;
}
function reply(k, bad) { ui.rep.textContent = (bad ? '' : 'OK · ') + T(k); ui.rep.className = 'bs-rep tx' + (bad ? ' err' : ''); }
var demo = false, demoT = 0;
ui.askMount = function () { ui.dlg.hidden = false; demoT = 1.3; };
ui.ok.onclick = function () { ui.dlg.hidden = true; if (rig.spec === 'none' && !server.busy) { rig.spec = 'ok'; rig.q.A = rig.q.B = rig.fe.A = rig.fe.B = 0; server.ready = true; server.mounted = true; server.say('j_mount'); demoT = 0.8; } };
function look() {                                              /* one-column layout: keep the arms in sight */
  if (!window.matchMedia('(max-width:960px)').matches) return; var r = stage.getBoundingClientRect();
  if (r.top < 56 || r.bottom > window.innerHeight) stage.scrollIntoView({ block: 'start', behavior: window.matchMedia('(prefers-reduced-motion: reduce)').matches ? 'auto' : 'smooth' });
}
ui.init.onclick = function () { demo = false; ui.dlg.hidden = true; if (send('INITIALE')) look(); };
ui.go.onclick = function () { demo = false; if (send(launch())) look(); };
function launch() { return 'LANCER;demo;;PET;;' + (100 + cfg.stroke / 5); }
ui.stop.onclick = function () { demo = false; ui.dlg.hidden = true; send('ARRET'); };
ui.demo.onclick = function () { if (!vi.on) startVI(); if (server.busy) return; ui.dlg.hidden = true; demo = true; send('INITIALE'); look(); };
function startVI() { if (vi.on) return; vi.on = true; vi.frozen = false; server.say('j_run'); ui.rep.textContent = ''; }
ui.run.onclick = startVI;
ui.abort.onclick = function () { if (!vi.on) return; vi.on = false; demo = false; server.say('j_abort', true); };
ui.csv.onclick = function () {
  if (!rec) return; var s = 't_s;Force_3_N;Force_4_N;Arm_1_mm;Arm_2_mm;Arm_3_mm;Arm_4_mm\n';
  rec.h.forEach(function (r) { s += (r.t - rec.t0).toFixed(3) + ';' + r.f3.toFixed(3) + ';' + r.f4.toFixed(3) + ';' + r.x.map(function (x) { return x.toFixed(3); }).join(';') + '\n'; });
  var u = URL.createObjectURL(new Blob(['# SIMULATED DATA, not a measurement\n' + s], { type: 'text/csv' })), a = el('a'); a.href = u; a.download = 'simulated_biaxial_test.csv'; document.body.appendChild(a); a.click(); a.remove(); setTimeout(function () { URL.revokeObjectURL(u); }, 2000);
};

/* manual moves: drag an arm or hold a jog button */
function canMove() { return !server.busy && vi.on && ui.dlg.hidden; }
function manual(a, target, speed) {
  if (rec && !rec.open && rec.h.length) rec.seen = true;
  if (!a.torque) { a.torque = true; }
  a.halt = false; a.rec = 0; a.vmax = speed; a.target = clamp(target, LIM_OUT, limIn(a));
  if (server.ready && Math.abs(a.target - a.init) > 0.1) server.ready = false; showLive = true;
}
var drag = null, showLive = true;
[].forEach.call(svg.querySelectorAll('.bs-arm'), function (g) {
  var a = arms[+g.getAttribute('data-i')], u = [Math.cos(a.ang * Math.PI / 180), Math.sin(a.ang * Math.PI / 180)];
  function along(e) { var m = svg.getScreenCTM(), x = (e.clientX - m.e) / m.a, y = (e.clientY - m.f) / m.d; return x * u[0] + y * u[1]; }
  g.addEventListener('pointerdown', function (e) { if (!canMove()) return; e.preventDefault(); g.setPointerCapture(e.pointerId); drag = { a: a, off: along(e) - disp(a) }; g.classList.add('drag'); server.say('j_man', false, a.id); });
  g.addEventListener('pointermove', function (e) { if (drag && drag.a === a) manual(a, a.init - (along(e) - drag.off), 40); });
  g.addEventListener('touchstart', function (e) { if (canMove()) e.preventDefault(); }, { passive: false }); /* no page scroll while dragging */
  function up() { if (drag && drag.a === a) { drag = null; g.classList.remove('drag'); } }
  g.addEventListener('pointerup', up); g.addEventListener('pointercancel', up);
});
trs.forEach(function (r, i) {
  [].forEach.call(r.b, function (b) {
    var d = +b.getAttribute('data-d'), a = arms[i], held = false;
    function dn(e) { if (e.type === 'keydown' && (e.repeat || (e.key !== ' ' && e.key !== 'Enter'))) return; if (e.type === 'keydown') e.preventDefault(); if (!canMove()) return; held = true; server.say('j_man', false, a.id); manual(a, d > 0 ? 99 : -999, 10); }
    function up() { if (!held) return; held = false; if (!server.busy) a.target = clamp(a.x + Math.sign(a.v) * a.v * a.v / (2 * ACC), LIM_OUT, limIn(a)); }
    b.addEventListener('pointerdown', dn); ['pointerup', 'pointerleave', 'pointercancel', 'blur', 'keyup'].forEach(function (n) { b.addEventListener(n, up); }); b.addEventListener('keydown', dn);
    b.addEventListener('touchstart', function (e) { if (!b.disabled) e.preventDefault(); }, { passive: false });
    b.addEventListener('contextmenu', function (e) { e.preventDefault(); });
  });
});

/* --------------------------------------------------------- block diagram */
var bd = (function () {
  var C = { str: '#e0489a', int: '#2a5bd7', err: '#a08a1c', ref: '#178a83', bool: '#1f8a3d', clu: '#a0522d', ink: '#222' }, CHAIN = ['IDLE', 'PREFLIGHT', 'ENABLE', 'INITIAL_POS', 'ARM', 'TRIGGER', 'TEST', 'HOLD', 'STOP', 'SAFE'];
  function box(x, y, w, h, t, o) { o = o || {}; var L = String(t).split('|'); return '<rect x="' + x + '" y="' + y + '" width="' + w + '" height="' + h + '" rx="' + (o.r || 0) + '" fill="' + (o.f || '#fffbd6') + '" stroke="' + (o.s || C.ink) + '" stroke-width="' + (o.w || 1.2) + '"' + (o.c ? ' class="' + o.c + '"' : '') + '/>' + L.map(function (s, i) { return '<text x="' + (x + w / 2) + '" y="' + (y + h / 2 + 4 + (i - (L.length - 1) / 2) * 13) + '" text-anchor="middle" font-size="' + (o.z || 11) + '" fill="' + (o.t || '#222') + '"' + (o.m ? ' font-family="IBM Plex Mono, monospace"' : '') + '>' + esc(s) + '</text>'; }).join(''); }
  function w(d, c, k, dash) { return '<path d="' + d + '" fill="none" stroke="' + c + '" stroke-width="' + (k || 2) + '"' + (dash ? ' stroke-dasharray="3 2.500"' : '') + '/>'; }
  function cst(x, y, ww, t, c) { return box(x, y, ww, 19, t, { s: c, f: '#fff', m: 1, t: c === C.str ? '#a01f65' : '#173f9e', w: 1.6 }); }
  var s = '<svg viewBox="0 0 1080 540" role="img" aria-label="' + esc(T('diag')) + '"><rect width="1080" height="540" fill="#fff"/>';
  s += w('M106 96H128V128H138', C.str) + w('M106 137H138', C.int) + w('M106 172H128V146H138', C.int);
  s += cst(14, 86, 92, '"127.0.0.1"', C.str) + cst(50, 127, 56, '40555', C.int) + cst(50, 162, 56, '3000', C.int) + box(138, 112, 78, 48, 'TCP Open|Connection');
  s += '<rect x="246" y="22" width="640" height="308" fill="none" stroke="#8b8b8b" stroke-width="9"/><rect x="246" y="22" width="640" height="308" fill="none" stroke="#e9e9e9" stroke-width="3"/><text x="256" y="322" font-size="11" fill="#555">While Loop</text>';
  s += w('M216 128H290', C.ref, 3) + w('M216 148H290', C.err, 3) + w('M844 128H908', C.ref, 3) + w('M844 148H900V206H908', C.err, 3);
  [[241, 120], [241, 141], [881, 120], [881, 141]].forEach(function (p, i) { s += '<path d="M' + p[0] + ' ' + p[1] + 'h11v14h-11z" fill="#fff" stroke="' + (i % 2 ? C.err : C.ref) + '" stroke-width="1.600"/><path d="M' + (p[0] + 2.5) + ' ' + (p[1] + (p[0] < 500 ? 4 : 10)) + 'l3-' + 0 + 'l3 0l-3 ' + (p[0] < 500 ? 6 : -6) + 'z" fill="' + (i % 2 ? C.err : C.ref) + '"/>'; });
  s += '<rect x="290" y="62" width="554" height="196" fill="#fff" stroke="#555" stroke-width="5"/>' + box(454, 50, 226, 24, '', { c: 'case', f: '#fff', w: 1.5 }) + '<text class="ct" x="567" y="66" text-anchor="middle" font-size="12" font-weight="600"></text>';
  s += cst(306, 34, 38, '200', C.int) + w('M325 53V60', C.int) + '<path d="M319 62h12l-12 12h12z" fill="none" stroke="' + C.int + '" stroke-width="1.500"/>';
  s += w('M290 178H452', C.ref, 3) + w('M290 236H440V190H452', C.err, 3) + w('M524 178H576', C.ref, 3) + w('M524 190H576', C.err, 3) + w('M640 178H662V214H844', C.ref, 3) + w('M640 190H652V236H844', C.err, 3) + w('M640 164H684', C.str, 2.5) + w('M426 122H438V166H452', C.str, 2.5);
  s += box(452, 154, 72, 46, 'TCP|Write') + box(576, 154, 64, 46, 'TCP|Read');
  s += cst(560, 86, 58, '100000', C.int) + cst(560, 110, 42, '2000', C.int) + w('M590 129V154', C.int);
  s += '<g class="c0">' + cst(310, 98, 48, 'ETAT', C.str) + box(302, 128, 64, 20, 'End of Line', { z: 10.5 }) + w('M358 107H378', C.str, 2.5) + w('M366 138H372V126H378', C.str, 2.5) + box(378, 98, 48, 46, 'Concat|Strings', { z: 10.500 }) + box(684, 142, 74, 44, 'Unflatten|From JSON') + w('M758 164H782', C.clu, 3) + box(782, 150, 48, 28, 'Etat', { s: C.clu, f: '#fdf3ec', w: 2 }) + '</g>';
  s += '<g class="c1">' + ['Nom', 'Opérateur', 'Éprouvette', 'Mouvement'].map(function (t, i) { return box(300, 88 + i * 21, 66, 17, t, { s: i === 3 ? C.int : C.str, f: '#fff', z: 10, w: 1.8 }) + w('M366 ' + (96.5 + i * 21) + 'H378', i === 3 ? C.int : C.str); }).join('') + box(378, 84, 48, 92, 'Format|Into|String', { z: 10.5 }) + '<text x="438" y="98" font-size="10.500" font-family="IBM Plex Mono, monospace" fill="#a01f65">LANCER;%s;%s;%s;%d</text>' + box(690, 150, 66, 28, 'Réponse', { s: C.str, f: '#fff', w: 2 }) + '</g>';
  s += '<g class="c2">' + '<rect x="306" y="112" width="68" height="20" fill="#fff" stroke="' + C.str + '" stroke-width="1.600"/><text class="cw" x="340" y="126" text-anchor="middle" font-size="11" font-family="IBM Plex Mono, monospace" fill="#a01f65"></text>' + w('M374 122H426', C.str, 2.5) + box(690, 150, 66, 28, 'Réponse', { s: C.str, f: '#fff', w: 2 }) + '</g>';
  s += w('M700 258V290H716', C.err, 2.5) + box(716, 278, 58, 24, 'status', { s: C.err, f: '#fff', z: 11 }) + w('M774 290H792', C.bool, 2, 1) + box(792, 278, 28, 24, '∨', { z: 14 }) + w('M820 290H838', C.bool, 2, 1) + '<circle cx="850" cy="290" r="11" fill="#fff" stroke="none"/><rect x="838" y="278" width="24" height="24" fill="#fff" stroke="#1f8a3d" stroke-width="1.500"/><circle cx="850" cy="290" r="6.500" fill="#d23b30"/>';
  s += box(908, 106, 82, 48, 'TCP Close|Connection') + box(908, 190, 82, 48, 'Simple Error|Handler');
  s += '<text x="14" y="24" font-size="13" font-weight="600">Banc_START.vi</text>';
  s += w('M488 200V382', C.str, 2.500, 1) + w('M608 382V200', C.str, 2.500, 1) + '<path class="pw" d="M488 200V382" fill="none"/><path class="pr" d="M608 382V200" fill="none"/><rect x="497" y="340" width="102" height="19" fill="#fff"/><text x="548" y="354" text-anchor="middle" font-size="11" font-family="IBM Plex Mono, monospace" fill="#444">127.0.0.1:40555</text>';
  s += '<rect x="200" y="382" width="600" height="142" rx="4" fill="#eef3f7" stroke="#2d4a66" stroke-width="1.500"/><text x="214" y="402" font-size="13" font-weight="600" fill="#1c3247">serveur.py</text>';
  CHAIN.forEach(function (t, i) { var c = i % 5, r = i < 5 ? 0 : 1, x = 214 + c * 116, y = 414 + r * 50; s += box(x, y, 100, 30, t, { c: 'st', f: '#fff', s: '#7d8fa0', m: 1, r: 3, z: 11 }) + (c < 4 ? '<path d="M' + (x + 101) + ' ' + (y + 15) + 'h12m-4-3.500l4 3.500l-4 3.500" fill="none" stroke="#5b7086" stroke-width="1.300"/>' : ''); });
  s += [['4 × Festo CMMP-AS', 'Modbus TCP · FHPP', 'k1'], ['NI cDAQ + NI 9237', '2000 Hz', 'k2'], ['PFI 0 → camera', '100 fps', 'k3']].map(function (q, i) { var y = 382 + i * 49; return w('M800 ' + (y + 22) + 'H842', '#5b7086', 2) + '<rect x="842" y="' + y + '" width="224" height="44" rx="4" fill="#fff" stroke="#2d4a66" stroke-width="1.300"/><text x="852" y="' + (y + 18) + '" font-size="12" font-weight="600">' + q[0] + '</text><text x="1056" y="' + (y + 18) + '" font-size="10.500" text-anchor="end" fill="#555">' + q[1] + '</text><text class="' + q[2] + '" x="852" y="' + (y + 35) + '" font-size="11.500" font-family="IBM Plex Mono, monospace" fill="#1c3247"></text>'; }).join('');
  s += '<g class="wd"><text x="14" y="402" font-size="12" font-weight="600">Watchdog</text><rect x="14" y="412" width="160" height="14" fill="#fff" stroke="#7d8fa0"/><rect class="wb" x="15" y="413" width="0" height="12" fill="#1f8a3d"/><text class="wt" x="14" y="444" font-size="11.500" font-family="IBM Plex Mono, monospace" fill="#333"></text></g>';
  s += '<circle class="mw" r="6" fill="#e0489a" stroke="#fff" stroke-width="1.500" visibility="hidden"/><circle class="mr" r="6" fill="#2a5bd7" stroke="#fff" stroke-width="1.500" visibility="hidden"/></svg>';
  diag.innerHTML = '<div class="bs-scroll" tabindex="0">' + s + '</div><p class="bs-bdcap tx">' + T('bdcap') + '</p><div class="tx" style="margin-bottom:4px;font-weight:500">' + T('tcp') + '</div><pre class="bs-tcp" dir="ltr" tabindex="0"></pre>';
  var q = function (c) { return diag.querySelector(c); }, sts = [].slice.call(diag.querySelectorAll('.st')), o = { t: 9, cs: 'ETAT', csT: 0, shown: '' };
  o.fire = function (cmd) { if (cmd !== 'ETAT') { o.cs = cmd; o.csT = 2.2; o.t = 0; } else if (o.t > 0.9 && o.csT <= 0) { o.cs = cmd; o.t = 0; } };
  o.draw = function (dt) {
    o.t += dt; o.csT -= dt; if (o.csT <= 0 && o.t > 0.8) o.cs = 'ETAT';
    if (o.shown !== o.cs) { o.shown = o.cs; q('.ct').textContent = '◂ ' + ({ ETAT: '[0] Timeout', LANCER: '[1] "START": Value Change', ARRET: '[2] "ARRÊT": Value Change', INITIALE: '[4] "INITIALE": Value Change' }[o.cs]) + ' ▸'; q('.cw').textContent = o.cs; q('.c0').style.display = o.cs === 'ETAT' ? '' : 'none'; q('.c1').style.display = o.cs === 'LANCER' ? '' : 'none'; q('.c2').style.display = o.cs === 'ARRET' || o.cs === 'INITIALE' ? '' : 'none'; }
    [['.mw', '.pw', 0], ['.mr', '.pr', 0.36]].forEach(function (m) { var u = (o.t - m[2]) / 0.36, c = q(m[0]); if (u >= 0 && u <= 1) { var p = q(m[1]), z = p.getPointAtLength(u * p.getTotalLength()); c.setAttribute('cx', z.x); c.setAttribute('cy', z.y); c.setAttribute('visibility', 'visible'); } else c.setAttribute('visibility', 'hidden'); });
    sts.forEach(function (b, i) { var on = CHAIN[i] === server.step; b.setAttribute('fill', on ? '#ffd257' : '#fff'); b.setAttribute('stroke-width', on ? 2.4 : 1.2); });
    q('.k1').textContent = arms.map(function (a) { return num(a.x, 1); }).join('  '); q('.k2').textContent = num(arms[2].f, 1) + ' N   ' + num(arms[3].f, 1) + ' N'; q('.k3').textContent = rig.frames + (rig.pulses ? '  ▮▯▮▯' : '');
    var c = server.busy ? Math.min(3, server.contact) : 0; q('.wb').setAttribute('width', (158 * c / 3).toFixed(1)); q('.wb').setAttribute('fill', c > 1 ? '#d23b30' : '#1f8a3d'); q('.wt').textContent = num(c, 1) + ' / 3 s';
  };
  o.tcp = function () { var p = q('.bs-tcp'), h = vi.tcp.slice(-14).map(function (m) { return '<span class="o">→ ' + esc(m.o) + '</span>' + (m.n > 1 ? '  ×' + m.n : '') + '\n<span class="' + (m.i.indexOf('ERREUR') === 0 ? 'e' : 'i') + '">← ' + esc(m.i.length > 330 ? m.i.slice(0, 330) + '…' : m.i) + '</span>'; }).join('\n'); var end = p.scrollTop + p.clientHeight > p.scrollHeight - 30; p.innerHTML = h; if (end) p.scrollTop = 1e6; };
  return o;
})();

/* ---------------------------------------------------------------- drawing */
function fit(c) { var r = c.getBoundingClientRect(), k = Math.min(2, window.devicePixelRatio || 1), w = Math.round(r.width * k), h = Math.round(r.height * k); if (c.width !== w || c.height !== h) { c.width = w; c.height = h; } var g = c.getContext('2d'); g.setTransform(k, 0, 0, k, 0, 0); g.clearRect(0, 0, r.width, r.height); return { g: g, w: r.width, h: r.height }; }
var STOPS = [[48, 49, 143], [47, 127, 184], [73, 184, 138], [201, 214, 74], [248, 230, 33]];
function heat(l) { var t = clamp((l - 1) / 1.5, 0, 0.9999) * 4, i = Math.floor(t), f = t - i, a = STOPS[i], b = STOPS[i + 1]; return 'rgb(' + [0, 1, 2].map(function (k) { return Math.round(a[k] + (b[k] - a[k]) * f); }).join(',') + ')'; }
var speck = []; while (speck.length < 420) { var ax = (rnd() - 0.5) * 60, ay = (rnd() - 0.5) * 60; if (inSpec(ax, ay)) speck.push([ax, ay, 0.35 + rnd() * 0.75]); }
var cells = []; for (var ci = -57; ci < 57; ci += 3) for (var cj = -57; cj < 57; cj += 3) { var hit = false; [0, 1.5, 3].forEach(function (u) { [0, 1.5, 3].forEach(function (w) { hit = hit || inSpec(ci + u, cj + w); }); }); if (hit) cells.push([ci, cj]); }
function drawCam() {
  var o = fit(cam), g = o.g, k = o.w / 104; g.fillStyle = '#15171a'; g.fillRect(0, 0, o.w, o.h);
  if (rig.spec === 'none') { g.strokeStyle = '#4a5057'; g.lineWidth = 1; g.beginPath(); g.moveTo(o.w / 2 - 9, o.h / 2); g.lineTo(o.w / 2 + 9, o.h / 2); g.moveTo(o.w / 2, o.h / 2 - 9); g.lineTo(o.w / 2, o.h / 2 + 9); g.stroke(); return; }
  var d = dvec(), br = rig.spec === 'broken', dc = br ? tornVec(d, false) : d, de = br ? tornVec(d, true) : d;
  function P(a, b) { var v = br && b < CUT ? de : dc, p = toXY(deform(a, b, v)); return [o.w / 2 + p[0] * k, o.h / 2 + p[1] * k]; }
  function path(poly, v) { poly.forEach(function (q, i) { var p = toXY(deform(q[0], q[1], v)); g[i ? 'lineTo' : 'moveTo'](o.w / 2 + p[0] * k, o.h / 2 + p[1] * k); }); g.closePath(); }
  g.save(); g.beginPath(); if (br) { path(partC, dc); path(partE, de); } else path(outline, d); g.clip();
  cells.forEach(function (c) {
    if (br && c[1] < CUT && c[1] + 3 > CUT) { quad(c, dc); quad(c, de); } else quad(c, br && c[1] < CUT ? de : dc);
  });
  function quad(c, v) {
    function Q(a, b) { var p = toXY(deform(a, b, v)); return [o.w / 2 + p[0] * k, o.h / 2 + p[1] * k]; }
    var p = Q(c[0], c[1]), q = Q(c[0] + 3, c[1]), r = Q(c[0] + 3, c[1] + 3), s = Q(c[0], c[1] + 3);
    var ar = Math.abs((q[0] - p[0]) * (s[1] - p[1]) - (q[1] - p[1]) * (s[0] - p[0])) / (9 * k * k);
    g.fillStyle = heat(Math.sqrt(Math.max(1, ar))); g.beginPath(); g.moveTo(p[0], p[1]); g.lineTo(q[0], q[1]); g.lineTo(r[0], r[1]); g.lineTo(s[0], s[1]); g.closePath(); g.fill(); g.strokeStyle = g.fillStyle; g.lineWidth = 0.8; g.stroke();
  }
  g.fillStyle = 'rgba(10,12,14,.8)'; speck.forEach(function (s) { var p = P(s[0], s[1]); g.beginPath(); g.arc(p[0], p[1], s[2] * k, 0, 6.3); g.fill(); });
  g.restore();
  if (rig.pulses) { g.fillStyle = '#ff5a4a'; g.beginPath(); g.arc(11, 11, 4.5, 0, 6.3); g.fill(); g.fillStyle = '#fff'; g.font = '11px IBM Plex Mono, monospace'; g.fillText('REC', 20, 15); }
}
function nice(r) { var p = Math.pow(10, Math.floor(Math.log10(r))), f = r / p; return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * p; }
function drawPlot(P, series, xs, xlab, min0) {
  var o = fit(P.cv), g = o.g, L = 44, R = 10, Tp = 8, B = 20, W = o.w - L - R, H = o.h - Tp - B; if (W < 40 || H < 20) return;
  var y0 = Infinity, y1 = -Infinity, n = xs.length; series.forEach(function (s) { for (var i = 0; i < n; i++) { var v = s.y(i); if (v < y0) y0 = v; if (v > y1) y1 = v; } });
  if (!n) { y0 = 0; y1 = 1; } if (y1 - y0 < min0) { var m = (y0 + y1) / 2; y0 = m - min0 / 2; y1 = m + min0 / 2; } var pd = (y1 - y0) * 0.07; y0 -= pd; y1 += pd;
  var same = series.map(function (s, k) { return !k || s.x ? s.x || null : null; });
  var x0 = Infinity, x1 = -Infinity; series.forEach(function (s) { var gx = s.x || function (i) { return xs[i]; }; for (var i = 0; i < n; i++) { var v = gx(i); if (v < x0) x0 = v; if (v > x1) x1 = v; } }); if (!n) { x0 = 0; x1 = 1; } if (x1 - x0 < 1) x1 = x0 + 1;
  var X = function (v) { return L + (v - x0) / (x1 - x0) * W; }, Y = function (v) { return Tp + H - (v - y0) / (y1 - y0) * H; };
  g.font = '11px IBM Plex Mono, monospace'; g.lineWidth = 1; g.strokeStyle = '#23302a'; g.fillStyle = '#93a398';
  var sy = nice((y1 - y0) / 4), sx = nice((x1 - x0) / 6); g.textAlign = 'right'; g.textBaseline = 'middle';
  for (var v = Math.ceil(y0 / sy) * sy; v <= y1; v += sy) { g.beginPath(); g.moveTo(L, Y(v)); g.lineTo(L + W, Y(v)); g.stroke(); g.fillText(num(v, sy < 1 ? 1 : 0), L - 5, Y(v)); }
  g.textAlign = 'center'; g.textBaseline = 'top'; for (v = Math.ceil(x0 / sx) * sx; v <= x1; v += sx) { g.beginPath(); g.moveTo(X(v), Tp); g.lineTo(X(v), Tp + H); g.stroke(); if (X(v) < L + W - 26) g.fillText(num(v, sx < 1 ? 1 : 0), X(v), Tp + H + 5); }
  g.textAlign = 'right'; g.fillText(xlab, L + W + 6, Tp + H + 5);
  g.save(); g.beginPath(); g.rect(L, Tp - 2, W, H + 4); g.clip();
  series.forEach(function (s) { var gx = s.x || function (i) { return xs[i]; }, st = Math.max(1, Math.floor(n / (2.5 * W))); g.strokeStyle = s.col; g.lineWidth = 1.8; g.setLineDash(s.dash ? [5, 4] : []); g.beginPath(); for (var i = 0; i < n; i += st) { var a = X(gx(i)), b = Y(s.y(i)); i ? g.lineTo(a, b) : g.moveTo(a, b); } g.stroke(); }); g.setLineDash([]);
  if (P.mx !== null && n > 1 && !series[0].x) { var tx = x0 + (P.mx - L) / W * (x1 - x0), j = 0; while (j < n - 1 && xs[j] < tx) j++; if (P.mx > L && P.mx < L + W) { g.strokeStyle = '#e8efe9'; g.beginPath(); g.moveTo(X(xs[j]), Tp); g.lineTo(X(xs[j]), Tp + H); g.stroke(); g.restore(); return j; } }
  g.restore(); return n - 1;
}
function curve() {
  var src = rec && rec.h.length > 1 && !(showLive && !rec.open) ? rec.h : live, t0 = src === live ? server.clock : rec.t0, xs = src.map(function (r) { return r.t - t0; }), fd = P1.sel.value === 'p_fd';
  var j = drawPlot(P1, [{ col: AX.A, y: function (i) { return src[i].f4; }, x: fd ? function (i) { return src[i].d4; } : null }, { col: AX.B, y: function (i) { return src[i].f3; }, x: fd ? function (i) { return src[i].d3; } : null }], xs, fd ? 'mm' : 's', 30);
  if (src[j]) { P1.keys[0].textContent = num(src[j].f4, 1) + ' N'; P1.keys[1].textContent = num(src[j].f3, 1) + ' N'; }
  var k = P2.sel.value.slice(2);
  j = drawPlot(P2, [0, 3, 1, 2].map(function (n, q) { return { col: P2.def[q].col, dash: P2.def[q].dash, y: function (i) { return src[i][k][n]; } }; }), xs, 's', k === 'x' ? 10 : 4);
  if (src[j]) [0, 3, 1, 2].forEach(function (n, q) { P2.keys[q].textContent = num(src[j][k][n], k === 'a' ? 0 : 1); });
}
function drawBench() {
  var d = dvec(), br = rig.spec === 'broken', none = rig.spec === 'none';
  arms.forEach(function (a, i) { var s = 'translate(' + disp(a).toFixed(2) + ')'; mv[i].setAttribute('transform', s); mv2[i].setAttribute('transform', s); tagP[i].p.textContent = num(a.x, 1) + ' mm'; if (tagP[i].f) tagP[i].f.textContent = num(a.f, 0) + ' N'; });
  topG.style.display = sp1.style.display = dotsG.style.display = none ? 'none' : ''; sp2.style.display = br ? '' : 'none'; cross.style.display = none ? '' : 'none';
  if (!none) {
    sp1.setAttribute('d', pathOf(br ? partC : outline, br ? tornVec(d, false) : d)); if (br) sp2.setAttribute('d', pathOf(partE, tornVec(d, true)));
    dots.forEach(function (q) { var p = toXY(deform(q[0], q[1], br ? tornVec(d, q[1] < CUT) : d)); q[2].setAttribute('cx', p[0].toFixed(1)); q[2].setAttribute('cy', p[1].toFixed(1)); });
  }
  ring.setAttribute('stroke', rig.pulses && (rig.frames >> 3) % 2 ? '#ffffff' : rig.pulses ? '#ffeaa6' : '#e4e5e0');
}
var logN = -1;
function panel() {                                             /* refreshed by the VI at each ETAT, like the real one */
  prog.firstChild.textContent = server.step; prog.querySelector('i').style.width = clamp(server.progress, 0, 100) + '%';
  arms.forEach(function (a, i) { trs[i].led.className = 'bs-led' + (a.torque ? ' on' : ''); trs[i].pos.textContent = num(a.x, 3); trs[i].vel.textContent = num(a.v, 2); });
  if (logN !== server.n) { logN = server.n; ui.log.innerHTML = server.log.slice(-30).map(function (l) { return '<li class="tx' + (l.bad ? ' bad' : '') + '"><time dir="ltr">' + l.t + '</time>' + esc(l.s) + '</li>'; }).join(''); ui.log.scrollTop = 1e6; }
}
function status() {
  var k = !vi.on ? (server.busy && !server.stopping ? 'h_wd' : 'h_ab') : !ui.dlg.hidden ? 'dlg' : server.action === 'INITIALE' ? 'h_init' : server.busy ? 'h_test' : server.ready ? 'h_ready' : rec && !rec.open && !showLive ? 'h_done' : 'h_idle';
  if (ui.k !== k) { ui.k = k; ui.hint.textContent = T(k); }
  var free = canMove(); stage.classList.toggle('bs-locked', !free); trs.forEach(function (r) { r.b[0].disabled = r.b[1].disabled = !free; });
  ui.demo.disabled = server.busy || !ui.dlg.hidden; ui.run.disabled = vi.on; ui.abort.disabled = !vi.on;
  ui.init.classList.toggle('next', free && !server.ready); ui.go.classList.toggle('next', free && server.ready);
  ddv.fr.textContent = rig.frames; ddv.la.textContent = num(rig.spec === 'ok' ? rig.lam.A : rig.spec === 'broken' ? rig.torn.A : 1, 2); ddv.lb.textContent = num(rig.spec === 'ok' ? rig.lam.B : rig.spec === 'broken' ? rig.torn.B : 1, 2);
  var sp = T(rig.spec === 'ok' ? 's_ok' : rig.spec === 'broken' ? 's_br' : 's_none'); if (ddv.sp.textContent !== sp) { ddv.sp.textContent = sp; ddv.sp.className = 'tx'; }
  var done = rec && !rec.open && rec.h.length > 1; ui.csv.disabled = !done;
  if (done && !rec.shown) { rec.shown = true; var r = results(); [num(arms[2].fmax, 0) + ' N', num(arms[3].fmax, 0) + ' N', num(rig.lmax, 2), String(rig.frames), r.ramp ? num(r.ramp, 2) + ' s' : '–', num(r.noise, 2) + ' N'].forEach(function (v, i) { rdd[i].textContent = v; }); }
  if (!rec) rdd.forEach(function (e) { if (e.textContent !== '–') e.textContent = '–'; });
}

/* ------------------------------------------------------------------- loop */
var DT = 1 / 250, debt = 0, prev = 0, visible = true, raf = 0, slow = 0;
function advance(wall) {
  wall = Math.min(wall, 0.1); debt += wall * cfg.scale;
  while (debt >= DT) { debt -= DT; stepRig(DT); server.tick(DT, DT / cfg.scale); sampAcc += DT; if (sampAcc >= 0.02 - 1e-9) { sampAcc = 0; sample(); } }
  if (rec && rec.open) showLive = false;
  if (vi.on) { vi.acc += wall; if (vi.acc >= 0.2) { vi.acc = 0; wire('ETAT'); panel(); if (!diag.hidden) bd.tcp(); } } else if (!server.busy || server.stopping) panel();
  if (demo) { if (!ui.dlg.hidden) { demoT -= wall; if (demoT <= 0) ui.ok.onclick(); } else if (server.ready && !server.busy) { demoT -= wall; if (demoT <= 0) { demo = false; send(launch()); } } }
}
function draw(all) { if (!diag.hidden) { bd.draw(0); if (all) bd.tcp(); } else { drawBench(); drawCam(); curve(); } status(); }
function frame(now) { raf = 0; var wall = prev ? (now - prev) / 1000 : 0; prev = now; advance(wall); if (!diag.hidden) { bd.draw(wall); status(); } else { drawBench(); if (++slow % 2 === 0) { drawCam(); curve(); } status(); } go(); }
function go() { if (!raf && visible && !document.hidden) raf = requestAnimationFrame(frame); }
if ('IntersectionObserver' in window) new IntersectionObserver(function (e) { visible = e[0].isIntersecting; prev = 0; go(); }, { rootMargin: '80px' }).observe(root);
document.addEventListener('visibilitychange', function () { prev = 0; go(); });
server.say('j_ready'); panel(); draw(true); go();
window.BSIM = { cfg: cfg, rig: rig, arms: arms, server: server, vi: vi, advance: advance, draw: draw, rec: function () { return rec; }, ui: ui };
})();
