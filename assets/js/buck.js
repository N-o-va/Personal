/* Buck converter playground: a switching-level model of an asynchronous buck
   converter (switch + Schottky diode + LC filter), drawn in SVG. No dependencies. */
(function () {
  "use strict";
  var schem = document.getElementById("bk-schem");
  if (!schem) return;
  var scope = document.getElementById("bk-scope");
  var settle = document.getElementById("bk-settle");
  var NS = "http://www.w3.org/2000/svg";
  function el(tag, attrs, parent) {
    var e = document.createElementNS(NS, tag);
    for (var k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  function $(id) { return document.getElementById(id); }
  function clamp(x, a, b) { return x < a ? a : x > b ? b : x; }

  /* ---------- Parts ----------
     Generic values, roughly a small 12 V → 5 V, 1 A converter. Inductor and
     capacitor steps follow the E6 series. Larger inductors in the same footprint
     have more winding resistance, so DCR grows with L. */
  var LS = [2.2, 3.3, 4.7, 6.8, 10, 15, 22, 33, 47, 68, 100, 150, 220];             // µH
  var CS = [2.2, 3.3, 4.7, 6.8, 10, 15, 22, 33, 47, 68, 100, 150, 220, 330, 470];   // µF
  var FS = [50, 75, 100, 150, 200, 300, 400, 500, 750, 1000];                       // kHz
  var RS = [1, 1.2, 1.5, 1.8, 2.2, 2.7, 3.3, 3.9, 4.7, 5.6, 6.8, 8.2, 10, 12, 15, 18,
            22, 27, 33, 39, 47, 56, 68, 82, 100];                                    // Ω
  var PAR = {
    rds: 0.025,     // switch on-resistance, Ω
    ttr: 12e-9,     // switch rise / fall time, s (each)
    qg: 8e-9,       // gate charge, C
    vdrv: 5,        // gate drive voltage, V
    vf: 0.38,       // Schottky forward drop, V
    rd: 0.02,       // diode series resistance, Ω
    esr: 0.01,      // output capacitor ESR, Ω
    dcr22: 0.03     // inductor DCR at 22 µH, Ω
  };
  var NSUB = 200;          // integration steps per switching cycle (duty resolution 0.5%)
  var LOAD_STEP = 3;       // the load-step button triples the load current
  var WIN = 4e-3;          // output-voltage chart window, s
  var P = { vin: 12, d: 0.44, fs: 200e3, L: 22e-6, C: 47e-6, R: 4.7, step: false };
  function dcrOf(L) { return PAR.dcr22 * Math.pow(L / 22e-6, 0.6); }
  function rLoad() { return P.step ? P.R / LOAD_STEP : P.R; }

  /* ---------- Simulation ----------
     State: inductor current iL and capacitor voltage vC. Each cycle is split into
     NSUB fixed steps; parameter changes take effect at the next cycle boundary.
     Semi-implicit Euler (iL first, then vC with the new iL) keeps the LC ringing
     from gaining energy. Losses are integrated alongside: conduction in the switch,
     diode and inductor, and switching loss as ½·Vin·I·t per edge plus gate charge. */
  var S, cur, prev, prev2, hist, h0;
  function newBuf() {
    return { vsw: new Float32Array(NSUB + 1), il: new Float32Array(NSUB + 1),
             vo: new Float32Array(NSUB + 1), mode: new Uint8Array(NSUB + 1), n: 0, on: 0, fs: 0 };
  }
  function reset() {
    S = { iL: 0, vC: 0, t: 0, k: 0, c: null, frac: 0 };
    cur = newBuf(); prev = null; prev2 = null; hist = []; h0 = 0;
  }
  function beginCycle() {
    var L = P.L;
    var c = S.c = {
      vin: P.vin, d: P.d, on: Math.round(P.d * NSUB), fs: P.fs, dt: 1 / (P.fs * NSUB),
      L: L, C: P.C, R: rLoad(), dcr: dcrOf(L), dcm: false,
      eout: 0, cond: 0, sw: 0, diode: 0, ind: 0, gate: PAR.qg * PAR.vdrv,
      vsum: 0, vmin: Infinity, vmax: -Infinity, isum: 0, imin: Infinity, imax: -Infinity
    };
    c.sw += 0.5 * c.vin * Math.max(S.iL, 0) * PAR.ttr;          // turn-on edge
    cur.on = c.on; cur.fs = c.fs; cur.n = 0;
    cur.il[0] = S.iL; cur.vo[0] = vout(S.vC, S.iL, c.R);
  }
  function vout(vC, iL, R) { return (vC + PAR.esr * iL) / (1 + PAR.esr / R); }
  function step() {
    if (S.k === 0) beginCycle();
    var c = S.c, k = S.k, dt = c.dt, iL = S.iL, R = c.R;
    var on = k < c.on;
    if (k === c.on) c.sw += 0.5 * c.vin * Math.max(iL, 0) * PAR.ttr;   // turn-off edge
    var vo = vout(S.vC, iL, R), vsw, mode;
    if (on) { vsw = c.vin - iL * PAR.rds; mode = 1; }
    else if (iL > 0) { vsw = -(PAR.vf + iL * PAR.rd); mode = 2; }
    else if (iL < 0) { vsw = c.vin + PAR.vf; mode = 2; }   // reverse current returns through the switch's body diode
    else { vsw = vo; mode = 3; }                            // diode blocking, inductor idle (DCM)
    var iN = iL;
    if (mode !== 3) {
      iN = iL + (vsw - vo - iL * c.dcr) / c.L * dt;
      if (!on && iL > 0 && iN <= 0) { iN = 0; c.dcm = true; }
      else if (!on && iL < 0 && iN >= 0) iN = 0;
    } else c.dcm = true;
    var vo2 = vout(S.vC, iN, R);
    S.vC += (iN - vo2 / R) / c.C * dt;
    S.iL = iN;
    vo2 = vout(S.vC, iN, R);
    var ia = 0.5 * (iL + iN), i2 = (iL * iL + iL * iN + iN * iN) / 3;
    if (on) c.cond += i2 * PAR.rds * dt;
    else if (mode === 2) c.diode += (PAR.vf * Math.abs(ia) + i2 * PAR.rd) * dt;
    c.ind += i2 * c.dcr * dt;
    c.eout += vo2 * vo2 / R * dt;
    c.vsum += vo2; if (vo2 < c.vmin) c.vmin = vo2; if (vo2 > c.vmax) c.vmax = vo2;
    c.isum += ia; if (iN < c.imin) c.imin = iN; if (iN > c.imax) c.imax = iN;
    if (iL < c.imin) c.imin = iL; if (iL > c.imax) c.imax = iL;
    cur.vsw[k] = vsw; cur.mode[k] = mode; cur.il[k + 1] = iN; cur.vo[k + 1] = vo2; cur.n = k + 1;
    S.t += dt;
    if (++S.k === NSUB) endCycle();
  }
  function endCycle() {
    var c = S.c;
    hist.push({ t: S.t, vavg: c.vsum / NSUB, vmin: c.vmin, vmax: c.vmax,
      iavg: c.isum / NSUB, imin: c.imin, imax: c.imax, dcm: c.dcm, R: c.R,
      eout: c.eout, cond: c.cond, sw: c.sw, diode: c.diode, ind: c.ind, gate: c.gate });
    while (h0 < hist.length && hist[h0].t < S.t - WIN - 2e-4) h0++;
    if (h0 > 4000) { hist = hist.slice(h0); h0 = 0; }
    var spare = prev2 || newBuf();
    prev2 = prev; prev = cur; cur = spare;
    cur.n = 0;
    S.k = 0;
  }
  function advance(n) { for (var i = 0; i < n; i++) step(); }

  /* ---------- Controls ---------- */
  var speed = "slow", running = false;
  var SPEEDS = { cycle: null, slow: 0.2e-3, fast: 2e-3 };   // circuit seconds per real second
  var CYCLE_SECONDS = 3;                                    // "cycle by cycle": one cycle every 3 s
  var mq = window.matchMedia("(max-width: 600px)");

  function fmtNum(x, d) { return x.toFixed(d).replace("-", "−"); }
  function fmtA(x) { return Math.abs(x) < 0.995 ? fmtNum(x * 1000, 0) + " mA" : fmtNum(x, 2) + " A"; }
  function fmtV(x) { return Math.abs(x) < 0.995 ? fmtNum(x * 1000, Math.abs(x) < 0.01 ? 1 : 0) + " mV" : fmtNum(x, 2) + " V"; }
  function fmtW(x) { return x < 0.995 ? fmtNum(x * 1000, 0) + " mW" : fmtNum(x, 2) + " W"; }
  function fmtF(f) { return f >= 1e6 ? (f / 1e6) + " MHz" : (f / 1e3) + " kHz"; }
  function fmtR(r) { return (r < 10 ? r.toFixed(1).replace(".0", "") : r.toFixed(0)) + " Ω"; }

  var ctl = {
    d:   { input: $("c-d"),   out: $("o-d"),   get: function (v) { return v / 100; }, show: function (v) { return Math.round(v * 100) + "%"; }, key: "d" },
    vin: { input: $("c-vin"), out: $("o-vin"), get: function (v) { return +v; }, show: function (v) { return v.toFixed(1).replace(".0", "") + " V"; }, key: "vin" },
    fs:  { input: $("c-fs"),  out: $("o-fs"),  get: function (v) { return FS[v] * 1e3; }, show: fmtF, key: "fs" },
    L:   { input: $("c-l"),   out: $("o-l"),   get: function (v) { return LS[v] * 1e-6; }, show: function (v) { return +(v * 1e6).toFixed(1) + " µH"; }, key: "L" },
    C:   { input: $("c-c"),   out: $("o-c"),   get: function (v) { return CS[v] * 1e-6; }, show: function (v) { return +(v * 1e6).toFixed(1) + " µF"; }, key: "C" },
    R:   { input: $("c-r"),   out: $("o-r"),   get: function (v) { return RS[v]; }, show: fmtR, key: "R" }
  };
  ctl.fs.input.max = FS.length - 1; ctl.L.input.max = LS.length - 1;
  ctl.C.input.max = CS.length - 1; ctl.R.input.max = RS.length - 1;
  ctl.fs.input.value = FS.indexOf(200); ctl.L.input.value = LS.indexOf(22);
  ctl.C.input.value = CS.indexOf(47); ctl.R.input.value = RS.indexOf(4.7);
  Object.keys(ctl).forEach(function (name) {
    var c = ctl[name];
    function read() { P[c.key] = c.get(c.input.value); c.out.textContent = c.show(P[c.key]); }
    read();
    c.input.addEventListener("input", function () { read(); setRunning(true); drawSchem(); updateReadouts(true); });
  });

  var bPlay = $("bk-play"), bRestart = $("bk-restart"), bStep = $("bk-step"), status = $("bk-status");
  function setStatus() {
    if (!running) { status.textContent = S.t > 0 && hasPlayed ? "Paused" : "Ready · press Play to start"; return; }
    var slower;
    if (speed === "cycle") {
      slower = CYCLE_SECONDS * P.fs;
      status.textContent = "Running · one switching cycle every " + CYCLE_SECONDS + " s (" + Math.round(slower).toLocaleString("en-US") + "× slower)";
    } else {
      slower = 1 / SPEEDS[speed];
      status.textContent = "Running · 1 s on screen = " + (SPEEDS[speed] * 1e3) + " ms in the circuit (" + Math.round(slower).toLocaleString("en-US") + "× slower)";
    }
  }
  var hasPlayed = false;
  function setRunning(r) {
    running = r; if (r) hasPlayed = true;
    bPlay.textContent = r ? "⏸ Pause" : "▶ Play";
    bPlay.setAttribute("aria-pressed", r ? "true" : "false");
    setStatus();
    if (r && !raf) { last = performance.now(); raf = requestAnimationFrame(frame); }
  }
  bPlay.addEventListener("click", function () { setRunning(!running); });
  bRestart.addEventListener("click", function () {
    reset(); drawAll(true); setRunning(true);
  });
  bStep.addEventListener("click", function () {
    P.step = !P.step;
    bStep.setAttribute("aria-pressed", P.step ? "true" : "false");
    bStep.textContent = P.step ? "⚡ Remove load step" : "⚡ Load step ×3";
    setRunning(true); drawSchem(); updateReadouts(true);
  });
  Array.prototype.forEach.call(document.querySelectorAll("[data-speed]"), function (b) {
    b.addEventListener("click", function () {
      speed = b.getAttribute("data-speed");
      Array.prototype.forEach.call(document.querySelectorAll("[data-speed]"), function (o) {
        o.setAttribute("aria-pressed", o === b ? "true" : "false");
      });
      setStatus(); drawAll(false);
    });
  });

  /* ---------- Schematic ---------- */
  var SC = {};
  function buildSchem() {
    var g = el("g", {}, schem);
    // current-path highlights, under the wiring
    SC.hl = {
      on:   el("path", { class: "c-path", d: "M60 105 V50 H540 V160 H60 V105" }, g),
      off:  el("path", { class: "c-path", d: "M250 160 V50 H540 V160 H250" }, g),
      idle: el("path", { class: "c-path", d: "M430 105 V50 H540 V160 H430 V105" }, g)
    };
    SC.flow = {
      on:   el("path", { class: "c-flow", d: "M60 105 V50 H540 V160 H60 V105" }, g),
      off:  el("path", { class: "c-flow", d: "M250 160 V50 H540 V160 H250" }, g),
      idle: el("path", { class: "c-flow", d: "M430 105 V50 H540 V160 H430 V105" }, g)
    };
    var w = el("g", { class: "c-wire" }, schem);
    el("path", { d: "M60 87 V50 H130 M180 50 H280 M360 50 H540 V80 M540 130 V160 H60 V123" }, w);
    el("path", { d: "M250 50 V94 M250 118 V160 M430 50 V99 M430 111 V160" }, w);
    // source
    el("circle", { class: "c-part", cx: 60, cy: 105, r: 18 }, schem);
    el("path", { class: "c-wire", d: "M54 96 H66 M60 90 V102 M54 116 H66" }, schem);
    // switch
    el("circle", { class: "c-node", cx: 130, cy: 50, r: 3.5 }, schem);
    el("circle", { class: "c-node", cx: 180, cy: 50, r: 3.5 }, schem);
    SC.lever = el("line", { class: "c-lever", x1: 130, y1: 50, x2: 180, y2: 50 }, schem);
    // diode (cathode up, to the switch node)
    el("path", { class: "c-part c-diode", d: "M238 118 H262 L250 95 Z" }, schem);
    el("path", { class: "c-wire", d: "M237 94 H263" }, schem);
    // inductor
    el("path", { class: "c-wire", d: "M280 50 a10 10 0 0 1 20 0 a10 10 0 0 1 20 0 a10 10 0 0 1 20 0 a10 10 0 0 1 20 0" }, schem);
    // capacitor
    el("path", { class: "c-plate", d: "M412 99 H448 M412 111 H448" }, schem);
    // load
    el("path", { class: "c-wire", d: "M540 80 L530 84 L550 92 L530 100 L550 108 L530 116 L550 124 L540 128 V130" }, schem);
    el("circle", { class: "c-node", cx: 250, cy: 50, r: 3.5 }, schem);
    el("circle", { class: "c-node", cx: 430, cy: 50, r: 3.5 }, schem);
    el("circle", { class: "c-node", cx: 250, cy: 160, r: 3.5 }, schem);
    el("circle", { class: "c-node", cx: 430, cy: 160, r: 3.5 }, schem);
    // labels: name + value
    SC.names = [];
    function lbl(x, y, name, anchor, short) {
      var t = el("text", { class: "c-name", x: x, y: y, "text-anchor": anchor || "start" }, schem);
      SC.names.push([t, name, short]);
      var v = el("text", { class: "c-val", x: x, y: y + 17, "text-anchor": anchor || "start" }, schem);
      return v;
    }
    SC.vVin = lbl(88, 101, "Input", "start", "Vin");
    SC.vSw = lbl(155, 80, "Switch", "middle", "S");
    SC.vD = lbl(270, 101, "Diode", "start", "D");
    SC.vL = lbl(320, 14, "Inductor", "middle", "L");
    SC.vC = lbl(452, 101, "Capacitor", "start", "C");
    SC.vR = lbl(562, 101, "Load", "start", "R");
    SC.vD.textContent = "Schottky";
    SC.iL = el("text", { class: "c-live", x: 320, y: 76, "text-anchor": "middle" }, schem);
    SC.vo = el("text", { class: "c-live", x: 485, y: 38, "text-anchor": "middle" }, schem);
    SC.swState = el("text", { class: "c-live", x: 155, y: 18, "text-anchor": "middle" }, schem);
  }
  var PATH_TEXT = {
    1: "Switch closed: the input drives current through the inductor, which stores energy while it feeds the load.",
    2: "Switch open: the inductor keeps its current flowing, now through the diode, and spends its stored energy on the load.",
    3: "The inductor current has hit zero (discontinuous mode). The diode blocks, and the capacitor alone feeds the load."
  };
  var pathCap = $("bk-path"), lastPathText = "";
  function drawSchem() {
    var slowMode = speed === "cycle", m, frac = { 1: 0, 2: 0, 3: 0 };
    if (slowMode) {
      m = S.k === 0 ? (prev ? prev.mode[NSUB - 1] : 1) : cur.mode[S.k - 1];
      frac[m] = 1;
    } else if (prev) {
      for (var j = 0; j < NSUB; j++) frac[prev.mode[j]] += 1 / NSUB;
    } else frac[1] = 1;
    var keys = { 1: "on", 2: "off", 3: "idle" };
    for (var q = 1; q <= 3; q++) {
      var o = slowMode ? frac[q] : (frac[q] > 0.005 ? 0.25 + 0.75 * frac[q] : 0);
      SC.hl[keys[q]].style.opacity = o;
      SC.flow[keys[q]].style.opacity = o;
    }
    if (slowMode) {
      var closed = m === 1;
      SC.lever.setAttribute("x2", closed ? 180 : 175); SC.lever.setAttribute("y2", closed ? 50 : 28);
      SC.lever.setAttribute("class", "c-lever");
    } else {
      SC.lever.setAttribute("x2", 178); SC.lever.setAttribute("y2", 40);
      SC.lever.setAttribute("class", "c-lever blur");
    }
    var f = prev || cur;
    SC.vVin.textContent = ctl.vin.show(P.vin);
    SC.vSw.textContent = "D " + Math.round(P.d * 100) + "%";
    SC.swState.textContent = slowMode ? (m === 1 ? "closed" : "open") : "";
    SC.vL.textContent = ctl.L.show(P.L);
    SC.vC.textContent = ctl.C.show(P.C);
    SC.vR.textContent = fmtR(rLoad());
    var iNow = slowMode ? S.iL : (hist.length ? hist[hist.length - 1].iavg : S.iL);
    var vNow = slowMode ? vout(S.vC, S.iL, rLoad()) : (hist.length ? hist[hist.length - 1].vavg : S.vC);
    SC.iL.textContent = "i = " + fmtA(iNow);
    SC.vo.textContent = "Vout " + fmtV(vNow);
    var text;
    if (slowMode) text = PATH_TEXT[m];
    else {
      text = "Switching " + Math.round(P.fs).toLocaleString("en-US") + " times a second: closed " +
        Math.round(frac[1] * 100) + "% of each cycle, freewheeling through the diode " + Math.round(frac[2] * 100) + "%" +
        (frac[3] > 0.005 ? ", and idle " + Math.round(frac[3] * 100) + "% (discontinuous mode)." : ".");
    }
    if (text !== lastPathText) { pathCap.textContent = text; lastPathText = text; }
  }

  /* ---------- Oscilloscope ---------- */
  var SG = null;
  function buildScope() {
    var phone = mq.matches, W = phone ? 400 : 640, H = phone ? 440 : 340;
    scope.setAttribute("viewBox", "0 0 " + W + " " + H);
    scope.textContent = "";
    var pl = phone ? 64 : 58, pr = 8, top = phone ? 24 : 20, axis = phone ? 30 : 22, gap = phone ? 32 : 26;
    var ph = (H - top - axis - 2 * gap) / 3;
    var g = { W: W, H: H, pl: pl, pw: W - pl - pr, panels: [], top: top };
    var frames = el("g", {}, scope);
    var bandG = el("g", {}, scope);
    var names = ["Switch node voltage", "Inductor current", "Output ripple (AC)"];
    var cls = ["s-vsw", "s-il", "s-vo"];
    for (var i = 0; i < 3; i++) {
      var y0 = top + i * (ph + gap), y1 = y0 + ph;
      var p = { y0: y0, y1: y1, lo: 0, hi: 1 };
      el("rect", { class: "s-frame", x: pl, y: y0, width: g.pw, height: ph }, frames);
      p.bands = [el("rect", { class: "s-on", y: y0, height: ph }, bandG), el("rect", { class: "s-on", y: y0, height: ph }, bandG)];
      p.ref = el("line", { class: "s-ref", x1: pl, x2: pl + g.pw }, scope);
      p.refLbl = el("text", { class: "s-reflbl", x: pl + g.pw - 6, "text-anchor": "end" }, scope);
      p.path = el("path", { class: cls[i] }, scope);
      p.hiT = el("text", { class: "g-tick", x: pl - 6, "text-anchor": "end" }, scope);
      p.loT = el("text", { class: "g-tick", x: pl - 6, "text-anchor": "end" }, scope);
      var t = el("text", { class: "s-title " + cls[i] + "-t", x: pl, y: y0 - 7 }, scope);
      t.textContent = names[i];
      g.panels.push(p);
    }
    g.cursor = el("line", { class: "s-cursor", y1: top, y2: g.panels[2].y1 }, scope);
    g.xt = [0, 1, 2].map(function (j) {
      return el("text", { class: "g-tick", x: pl + j * g.pw / 2, y: H - (phone ? 6 : 5),
        "text-anchor": j === 0 ? "start" : j === 2 ? "end" : "middle" }, scope);
    });
    g.ilHi = 0.1; g.ilLo = 0; g.rip = 1e-3;
    SG = g;
  }
  function ease(curv, target) { return target > curv ? target : curv + (target - curv) * 0.06; }
  function drawScope(snap) {
    var g = SG, slowMode = speed === "cycle";
    var bufs = slowMode ? [prev, cur] : [prev2, prev];
    if (!bufs[1] || (!slowMode && !bufs[0])) bufs = [prev, cur];
    var ref = prev || cur;
    var cw = g.pw / 2, vin = P.vin;
    // averages and extremes of the displayed cycles
    var vavg = 0, n = ref.n || 1;
    for (var j = 0; j < n; j++) vavg += ref.vo[j + 1];
    vavg /= n;
    var iavg = 0;
    for (j = 0; j < n; j++) iavg += 0.5 * (ref.il[j] + ref.il[j + 1]);
    iavg /= n;
    var imin = 0, imax = 0, rip = 0;
    bufs.forEach(function (b) {
      if (!b) return;
      for (var q = 0; q <= b.n; q++) {
        if (b.il[q] < imin) imin = b.il[q]; if (b.il[q] > imax) imax = b.il[q];
        var r = Math.abs(b.vo[q] - vavg); if (r > rip) rip = r;
      }
    });
    if (snap) { g.ilHi = imax; g.ilLo = imin; g.rip = rip; }
    g.ilHi = ease(g.ilHi, Math.max(imax, 0.02));
    g.ilLo = -ease(-g.ilLo, -imin);
    g.rip = ease(g.rip, Math.max(rip, 2e-4));
    var P0 = g.panels[0], P1 = g.panels[1], P2 = g.panels[2];
    P0.lo = -0.12 * vin; P0.hi = 1.12 * vin;
    var span = g.ilHi - g.ilLo || 1;
    P1.lo = g.ilLo - 0.14 * span; P1.hi = g.ilHi + 0.14 * span;
    P2.lo = -1.18 * g.rip; P2.hi = 1.18 * g.rip;
    function Y(p, v) { return clamp(p.y1 - (v - p.lo) / (p.hi - p.lo) * (p.y1 - p.y0), p.y0 - 1, p.y1 + 1); }
    var d0 = "", d1 = "", d2 = "";
    bufs.forEach(function (b, s) {
      var x0 = g.pl + s * cw, dx = cw / NSUB, bw = b ? (Math.min(b.on, b.n) * dx).toFixed(1) : 0;
      g.panels.forEach(function (p) { p.bands[s].setAttribute("x", x0.toFixed(1)); p.bands[s].setAttribute("width", bw); });
      if (!b || b.n === 0) return;
      var q;
      for (q = 0; q < b.n; q++) {
        var xa = (x0 + q * dx).toFixed(1), xb = (x0 + (q + 1) * dx).toFixed(1), yv = Y(P0, b.vsw[q]).toFixed(1);
        d0 += (q === 0 ? "M" : "L") + xa + " " + yv + "L" + xb + " " + yv;
      }
      for (q = 0; q <= b.n; q++) {
        var x = (x0 + q * dx).toFixed(1), c0 = q === 0 ? "M" : "L";
        d1 += c0 + x + " " + Y(P1, b.il[q]).toFixed(1);
        d2 += c0 + x + " " + Y(P2, b.vo[q] - vavg).toFixed(1);
      }
    });
    P0.path.setAttribute("d", d0); P1.path.setAttribute("d", d1); P2.path.setAttribute("d", d2);
    // reference lines and ticks
    function setRef(p, v, text) {
      var y = Y(p, v).toFixed(1);
      p.ref.setAttribute("y1", y); p.ref.setAttribute("y2", y);
      p.refLbl.setAttribute("y", (+y - 4).toFixed(1)); p.refLbl.textContent = text;
    }
    function ticks(p, hiV, hiTxt, loV, loTxt) {
      p.hiT.setAttribute("y", (Y(p, hiV) + 4).toFixed(1)); p.hiT.textContent = hiTxt;
      p.loT.setAttribute("y", (Y(p, loV) + 4).toFixed(1)); p.loT.textContent = loTxt;
    }
    setRef(P0, 0, "");
    ticks(P0, vin, fmtNum(vin, vin % 1 ? 1 : 0) + " V", 0, "0 V");
    setRef(P1, iavg, "average " + fmtA(iavg));
    ticks(P1, g.ilHi, fmtA(g.ilHi), 0, "0");
    setRef(P2, 0, "average " + fmtV(vavg));
    var rl = g.rip < 0.995 ? fmtNum(g.rip * 1000, g.rip < 0.01 ? 1 : 0) + " mV" : fmtNum(g.rip, 2) + " V";
    ticks(P2, g.rip, "+" + rl, -g.rip, "−" + rl);
    // cursor (cycle-by-cycle mode only)
    if (slowMode && bufs[1] === cur) {
      var xc = (g.pl + cw + S.k / NSUB * cw).toFixed(1);
      g.cursor.setAttribute("x1", xc); g.cursor.setAttribute("x2", xc); g.cursor.style.display = "";
    } else g.cursor.style.display = "none";
    var T = 1e6 / (ref.fs || P.fs);
    g.xt[0].textContent = "0";
    g.xt[1].textContent = fmtNum(T, T < 10 ? 2 : 1).replace(/\.?0+$/, "") + " µs";
    g.xt[2].textContent = fmtNum(2 * T, T < 10 ? 2 : 1).replace(/\.?0+$/, "") + " µs";
  }

  /* ---------- Output voltage over the last few milliseconds ---------- */
  var TG = null;
  function buildSettle() {
    var phone = mq.matches, W = phone ? 400 : 640, H = phone ? 230 : 170;
    settle.setAttribute("viewBox", "0 0 " + W + " " + H);
    settle.textContent = "";
    var pl = phone ? 56 : 58, pr = 8, top = 8, axis = phone ? 30 : 22;
    var g = { W: W, H: H, pl: pl, pw: W - pl - pr, y0: top, y1: H - axis, hi: 14 };
    g.grid = []; g.lbl = [];
    for (var i = 0; i <= 4; i++) {
      g.grid.push(el("line", { class: i === 0 ? "g-axis" : "g-grid", x1: pl, x2: pl + g.pw }, settle));
      g.lbl.push(el("text", { class: "g-tick", x: pl - 6, "text-anchor": "end" }, settle));
    }
    for (i = 0; i <= 4; i++) {
      var x = pl + g.pw * i / 4;
      if (i > 0 && i < 4) el("line", { class: "g-grid", x1: x, x2: x, y1: top, y2: g.y1 }, settle);
      var t = el("text", { class: "g-tick", x: x, y: H - (phone ? 6 : 5), "text-anchor": i === 0 ? "start" : i === 4 ? "end" : "middle" }, settle);
      t.textContent = i === 4 ? "now" : "−" + (4 - i) + " ms";
    }
    g.ideal = el("line", { class: "t-ideal", x1: pl, x2: pl + g.pw }, settle);
    g.band = el("path", { class: "t-band" }, settle);
    g.line = el("path", { class: "t-line" }, settle);
    g.end = el("text", { class: "t-end", "text-anchor": "end" }, settle);
    TG = g;
  }
  function drawSettle() {
    var g = TG, vmaxSeen = P.vin;
    for (var i = h0; i < hist.length; i++) if (hist[i].vmax > vmaxSeen) vmaxSeen = hist[i].vmax;
    var hi = Math.ceil(vmaxSeen * 1.04 / 2) * 2;
    if (hi !== g.hi) g.hi = hi;
    function Y(v) { return g.y1 - clamp(v / g.hi, -0.02, 1.02) * (g.y1 - g.y0); }
    for (i = 0; i <= 4; i++) {
      var v = g.hi * i / 4, y = Y(v).toFixed(1);
      g.grid[i].setAttribute("y1", y); g.grid[i].setAttribute("y2", y);
      g.lbl[i].setAttribute("y", (+y + 4).toFixed(1));
      g.lbl[i].textContent = fmtNum(v, (g.hi / 4) % 1 ? 1 : 0) + (i === 4 ? " V" : "");
    }
    var yi = Y(P.vin * P.d).toFixed(1);
    g.ideal.setAttribute("y1", yi); g.ideal.setAttribute("y2", yi);
    // bucket cycles into pixel columns
    var cols = Math.round(g.pw), up = [], dn = [], mid = [], col = -1, a = 0, nA = 0, lo = 0, hiV = 0, xc = 0;
    function flush() {
      if (col < 0) return;
      mid.push(xc.toFixed(1) + " " + Y(a / nA).toFixed(1));
      up.push(xc.toFixed(1) + " " + Y(hiV).toFixed(1));
      dn.push(xc.toFixed(1) + " " + Y(lo).toFixed(1));
    }
    for (i = h0; i < hist.length; i++) {
      var h = hist[i], age = S.t - h.t;
      if (age > WIN) continue;
      var c = Math.floor((1 - age / WIN) * cols);
      if (c !== col) { flush(); col = c; a = 0; nA = 0; lo = Infinity; hiV = -Infinity; }
      xc = g.pl + (1 - age / WIN) * g.pw;
      a += h.vavg; nA++; if (h.vmin < lo) lo = h.vmin; if (h.vmax > hiV) hiV = h.vmax;
    }
    flush();
    g.line.setAttribute("d", mid.length ? "M" + mid.join("L") : "");
    g.band.setAttribute("d", up.length ? "M" + up.join("L") + "L" + dn.reverse().join("L") + "Z" : "");
    var lastH = hist[hist.length - 1];
    if (lastH) {
      g.end.setAttribute("x", g.pl + g.pw - 6);
      g.end.setAttribute("y", (Y(lastH.vavg) - 8).toFixed(1));
      g.end.textContent = fmtV(lastH.vavg);
    } else g.end.textContent = "";
  }

  /* ---------- Readouts ---------- */
  var R = {
    vout: $("bk-vout"), ideal: $("bk-ideal"), eff: $("bk-eff"), mode: $("bk-mode"), bound: $("bk-bound"),
    iout: $("bk-iout"), dil: $("bk-dil"), dv: $("bk-dv"), loss: $("bk-loss"),
    bars: { cond: $("bk-l-cond"), sw: $("bk-l-sw"), diode: $("bk-l-diode"), ind: $("bk-l-ind") },
    vals: { cond: $("bk-v-cond"), sw: $("bk-v-sw"), diode: $("bk-v-diode"), ind: $("bk-v-ind") }
  };
  var lastReadout = 0;
  function updateReadouts(force) {
    var now = performance.now();
    if (!force && now - lastReadout < 150) return;
    lastReadout = now;
    var n = Math.min(20, hist.length - h0);
    R.ideal.textContent = fmtV(P.vin * P.d);
    var icrit = P.vin * P.d * (1 - P.d) / (2 * P.L * P.fs);
    R.bound.textContent = "Discontinuous below ≈ " + fmtA(icrit) + " of load";
    if (n <= 0) return;
    var e = { eout: 0, cond: 0, sw: 0, diode: 0, ind: 0, gate: 0 }, T = 0, last = hist[hist.length - 1];
    for (var i = hist.length - n; i < hist.length; i++) {
      for (var k in e) e[k] += hist[i][k];
    }
    T = n / P.fs;
    var loss = e.cond + e.sw + e.gate + e.diode + e.ind;
    var eff = e.eout / (e.eout + loss);
    R.vout.textContent = fmtV(last.vavg);
    R.eff.textContent = isFinite(eff) && e.eout > 0 ? (eff * 100).toFixed(1) + "%" : "–";
    R.loss.textContent = fmtW(loss / T);
    R.mode.textContent = last.dcm ? "Discontinuous (DCM)" : "Continuous (CCM)";
    R.mode.className = last.dcm ? "mode dcm" : "mode ccm";
    R.iout.textContent = fmtA(last.vavg / last.R);
    R.dil.textContent = fmtA(last.imax - last.imin);
    R.dv.textContent = fmtV(last.vmax - last.vmin);
    var parts = { cond: e.cond, sw: e.sw + e.gate, diode: e.diode, ind: e.ind };
    for (k in parts) {
      R.bars[k].style.width = (loss > 0 ? parts[k] / loss * 100 : 0).toFixed(1) + "%";
      R.vals[k].textContent = fmtW(parts[k] / T);
    }
  }

  /* ---------- Loop ---------- */
  var raf = 0, last = 0;
  function drawAll(snap) { drawSchem(); drawScope(snap); drawSettle(); updateReadouts(true); }
  function frame(now) {
    raf = 0;
    if (!running) return;
    var dtR = Math.min(0.1, (now - last) / 1000);
    last = now;
    var subs = speed === "cycle" ? dtR * NSUB / CYCLE_SECONDS : dtR * SPEEDS[speed] * P.fs * NSUB;
    S.frac += subs;
    var nStep = Math.floor(S.frac);
    S.frac -= nStep;
    advance(nStep);
    drawSchem(); drawScope(false); drawSettle(); updateReadouts(false);
    raf = requestAnimationFrame(frame);
  }
  function rebuild() {
    SC.names.forEach(function (n) { n[0].textContent = mq.matches ? n[2] : n[1]; });
    buildScope(); buildSettle(); drawAll(true);
  }
  if (mq.addEventListener) mq.addEventListener("change", rebuild); else mq.addListener(rebuild);

  // Start from 0 V and run 4 ms so the page opens on the start-up transient and steady state.
  reset();
  advance(Math.round(WIN * P.fs) * NSUB);
  buildSchem();
  rebuild();
  setStatus();

  // Test hook: run a parameter set from 0 V for `ms` and return the last cycle's numbers.
  window.__buck = {
    P: P, PAR: PAR,
    run: function (params, ms) {
      var keep = {}, k;
      for (k in params) { keep[k] = P[k]; P[k] = params[k]; }
      var sS = S, sCur = cur, sPrev = prev, sPrev2 = prev2, sHist = hist, sH0 = h0;
      reset(); advance(Math.round((ms || 6) * 1e-3 * P.fs) * NSUB);
      var lastC = hist[hist.length - 1], tail = hist.slice(-20), eo = 0, el2 = 0;
      tail.forEach(function (h) { eo += h.eout; el2 += h.cond + h.sw + h.gate + h.diode + h.ind; });
      var out = { vavg: lastC.vavg, dil: lastC.imax - lastC.imin, dv: lastC.vmax - lastC.vmin,
        iavg: lastC.iavg, dcm: lastC.dcm, eff: eo / (eo + el2) };
      for (k in keep) P[k] = keep[k];
      S = sS; cur = sCur; prev = sPrev; prev2 = sPrev2; hist = sHist; h0 = sH0;
      return out;
    }
  };
})();
