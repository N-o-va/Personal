/* MPPT demo: solar string model + three trackers, drawn in SVG. No dependencies. */
(function () {
  "use strict";
  var chart = document.getElementById("m-chart");
  if (!chart) return;
  var strip = document.getElementById("m-strip");
  var NS = "http://www.w3.org/2000/svg";
  function el(tag, attrs, parent) {
    var e = document.createElementNS(NS, tag);
    for (var k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  function $(id) { return document.getElementById(id); }

  /* ---------- Panel model ----------
     Six 30 cm² AZUR SPACE 3G30-Advanced triple-junction cells in series, as one
     ideal single-diode string. Values from AZUR SPACE's public datasheet
     DB 00010892-01 (11 Apr 2025), coverglassed assembly (CIC), BOL, AM0 1367 W/m²,
     28 °C, with currents halved from the 60.35 cm² cell to a 30 cm² cell. The
     ideality factor is fitted so the string's MPP lands on the datasheet's
     Vmp 2.400 V / Imp 0.499 A per cell. */
  var KQ = 8.617e-5;                 // Boltzmann / electron charge, V/K
  var CELL = { voc: 2.700, isc: 0.515, tRef: 28, dVoc: -0.0062, dIsc: 0.00036, n: 3.45 };
  var NCELLS = 6;
  var VMAX = 21, PMAX = 9, IMAX = 0.6;

  function stringParams(G, T) {
    var vt = NCELLS * CELL.n * KQ * (T + 273.15);
    var voc = NCELLS * (CELL.voc + CELL.dVoc * (T - CELL.tRef));
    var isc = CELL.isc + CELL.dIsc * (T - CELL.tRef);
    return { vt: vt, i0: isc / (Math.exp(voc / vt) - 1), isc: isc * G };
  }
  function buildCurve(G, T) {
    if (G < 0.005) return null;
    var s = stringParams(G, T);
    var voc = s.vt * Math.log(s.isc / s.i0 + 1);
    var V = [], I = [];
    for (var j = 0; j <= 240; j++) {               // sample evenly in voltage
      var vj = voc * j / 240;
      V.push(vj);
      I.push(Math.max(0, s.isc - s.i0 * (Math.exp(vj / s.vt) - 1)));
    }
    function iAt(v) {
      if (v <= V[0]) return I[0];
      if (v >= voc) return 0;
      var lo = 0, hi = V.length - 1;
      while (hi - lo > 1) { var m = (lo + hi) >> 1; if (V[m] <= v) lo = m; else hi = m; }
      var span = V[hi] - V[lo];
      return I[lo] + (I[hi] - I[lo]) * (span > 0 ? (v - V[lo]) / span : 0);
    }
    var pm = 0, vm = 0;
    for (var k = 0; k <= 800; k++) {
      var v = voc * k / 800, p = v * iAt(v);
      if (p > pm) { pm = p; vm = v; }
    }
    return { V: V, I: I, voc: voc, iAt: iAt, pmpp: pm, vmpp: vm };
  }

  var VFIX = buildCurve(1, 28).vmpp;   // fixed-voltage baseline: tuned for 28 °C, full sun

  /* ---------- State ---------- */
  var S = { algo: "po", G: Math.cos(20 * Math.PI / 180), temp: 28, step: 0.3,                // tracker step: fixed 0.3 V at 12 steps/s
            orbit: false, paused: false, done: false, started: false, phase: 0, visible: true };
  var T = { v: 1, dir: 1, pPrev: 0, vPrev: 0.7, iPrev: 0, eGot: 0, eAv: 0, bGot: 0, bAv: 0, trail: [], hist: [],
            I: 0, P: 0 };
  var curve = null, curveKey = "";

  function currentCurve() {
    var key = S.G.toFixed(4) + "|" + S.temp.toFixed(2);
    if (key !== curveKey) { curve = buildCurve(S.G, S.temp); curveKey = key; }
    return curve;
  }

  /* ---------- One control step of the tracker ---------- */
  function step(c) {
    var vHi = c ? c.voc * 0.98 : 0;
    var v = Math.min(T.v, vHi);
    var I = c ? c.iAt(v) : 0, P = v * I, st = S.step, next = v;

    if (S.algo === "fixed") {
      next = Math.min(VFIX, vHi);
    } else if (S.algo === "po") {                   // perturb and observe
      if (P < T.pPrev) T.dir = -T.dir;
      if (v <= 0.05) T.dir = 1; else if (v >= vHi - 1e-6) T.dir = -1;
      next = v + T.dir * st;
    } else {                                        // incremental conductance
      var dV = v - T.vPrev, dI = I - T.iPrev;
      if (v < 0.3) next = v + st;
      else if (Math.abs(dV) < 1e-6) { if (Math.abs(dI) > 0.002) next = v + (dI > 0 ? 1 : -1) * st; }
      else {
        var g = dI / dV + I / v;                    // zero at the MPP
        if (Math.abs(g) > 0.06 * I / v) next = v + (g > 0 ? 1 : -1) * st;
      }
    }
    T.pPrev = P; T.vPrev = v; T.iPrev = I; T.I = I; T.P = P; T.Pm = c ? c.pmpp : 0;
    T.v = Math.max(0, Math.min(next, vHi));
    if (c) { T.eGot += P; T.eAv += c.pmpp; T.bGot += P; T.bAv += c.pmpp; }
    T.trail.push(v); if (T.trail.length > 8) T.trail.shift();
    T.hist.push([P, c ? c.pmpp : 0]); if (T.hist.length > HIST) T.hist.shift();
    T.vShown = v;
  }

  /* ---------- Orbit mode ---------- */
  var ORBIT_S = 36, SUNLIT = 0.63, STEP_HZ = 12;    // tracker runs 12 steps per (demo) second
  var REAL_ORBIT_S = 92.5 * 60;                     // the real orbit it stands for: ~400 km, ISS-like
  function orbitG(phase) {
    return phase < SUNLIT ? Math.max(0.15, Math.cos((phase / SUNLIT - 0.5) * Math.PI * 0.9)) : 0;
  }
  function orbitTempEq(G) { return G > 0 ? 15 + 65 * G : -65; }
  var TEMP_TAU = ORBIT_S * 0.09;
  // Battery bar scale: energy a perfect tracker collects over a first orbit, rounded up to 0.5 Wh.
  var BAT_SCALE = (function () {
    var temp = -55, wh = 0, n = 360, dt = ORBIT_S / n;
    for (var k = 0; k < n; k++) {
      var G = orbitG(k / n);
      temp += (orbitTempEq(G) - temp) * (1 - Math.exp(-dt / TEMP_TAU));
      var c = buildCurve(G, temp);
      if (c) wh += c.pmpp * dt * (REAL_ORBIT_S / ORBIT_S) / 3600;
    }
    return Math.ceil(wh * 2) / 2;
  })();
  function orbitTick(dt) {
    var next = S.phase + dt / ORBIT_S;
    if (next >= 1) {                                // one full orbit: stop and hold the results
      S.phase = 1; S.paused = true; S.done = true;
      orbitButton();
      return;
    }
    S.phase = next;
    S.G = orbitG(S.phase);
    S.temp += (orbitTempEq(S.G) - S.temp) * (1 - Math.exp(-dt / TEMP_TAU));
    syncSliders();
  }

  /* ---------- Main chart ---------- */
  var W = 640, H = 320, L = 50, R = 590, TP = 16, B = 278;
  function x(v) { return L + v / VMAX * (R - L); }
  function yP(p) { return B - p / PMAX * (B - TP); }
  function yI(i) { return B - i / IMAX * (B - TP); }

  (function drawStatic() {
    var g = el("g", {}, chart);
    for (var p = 0; p <= PMAX; p += 1.5) {
      el("line", { x1: L, x2: R, y1: yP(p), y2: yP(p), "class": p % 3 ? "g-minor" : "g-grid" }, g);
      if (p % 3 === 0) {
        el("text", { x: L - 8, y: yP(p) + 4, "class": "g-tick", "text-anchor": "end" }, g).textContent = p;
        el("text", { x: R + 8, y: yP(p) + 4, "class": "g-tick" }, g).textContent = (p / PMAX * IMAX).toFixed(1);
      }
    }
    for (var v = 0; v <= VMAX; v += 3) {
      el("line", { x1: x(v), x2: x(v), y1: TP, y2: B, "class": "g-minor" }, g);
      el("text", { x: x(v), y: B + 18, "class": "g-tick", "text-anchor": "middle" }, g).textContent = v;
    }
    el("path", { d: "M" + L + " " + TP + "V" + B + "H" + R + "V" + TP, "class": "g-axis", fill: "none" }, g);
    el("text", { x: (L + R) / 2, y: H - 6, "class": "g-title", "text-anchor": "middle" }, g).textContent = "Panel voltage (V)";
    el("text", { x: 14, y: (TP + B) / 2, "class": "g-title", "text-anchor": "middle",
                 transform: "rotate(-90 14 " + (TP + B) / 2 + ")" }, g).textContent = "Power (W)";
    el("text", { x: W - 8, y: (TP + B) / 2, "class": "g-title", "text-anchor": "middle",
                 transform: "rotate(90 " + (W - 8) + " " + (TP + B) / 2 + ")" }, g).textContent = "Current (A)";
  })();

  var gArea = el("path", { "class": "p-area", fill: "none" }, chart);
  var gI = el("path", { "class": "i-line", fill: "none" }, chart);
  var gP = el("path", { "class": "p-line", fill: "none", stroke: "currentColor" }, chart);
  var gOpLine = el("line", { "class": "op-line", y1: TP, y2: B }, chart);
  var gTrail = [];
  for (var t = 0; t < 8; t++) gTrail.push(el("circle", { r: 3, "class": "op-trail" }, chart));
  var gMpp = el("circle", { r: 8, "class": "mpp-dot", fill: "none" }, chart);
  var gMppLbl = el("text", { "class": "mpp-label" }, chart);
  var gOp = el("circle", { r: 6.5, "class": "op-dot" }, chart);
  var gEcl = el("text", { x: (L + R) / 2, y: (TP + B) / 2, "class": "eclipse-label" }, chart);
  gEcl.textContent = "Eclipse: no sunlight, nothing to harvest";

  function drawChart(c) {
    var vis = c ? "visible" : "hidden";
    [gArea, gI, gP, gMpp, gMppLbl].forEach(function (e) { e.setAttribute("visibility", vis); });
    gEcl.setAttribute("visibility", c ? "hidden" : "visible");
    if (c) {
      var dP = "", dI = "";
      for (var k = 0; k < c.V.length; k++) {
        if (c.V[k] < 0) continue;
        var cmd = dP ? "L" : "M";
        dP += cmd + x(c.V[k]).toFixed(1) + " " + yP(c.V[k] * c.I[k]).toFixed(1);
        dI += cmd + x(c.V[k]).toFixed(1) + " " + yI(c.I[k]).toFixed(1);
      }
      gP.setAttribute("d", dP);
      gI.setAttribute("d", dI);
      gArea.setAttribute("d", dP + "L" + x(c.voc).toFixed(1) + " " + B + "L" + L + " " + B + "Z");
      var mx = x(c.vmpp), my = yP(c.pmpp);
      gMpp.setAttribute("cx", mx); gMpp.setAttribute("cy", my);
      var right = mx < R - 150;
      gMppLbl.setAttribute("x", right ? mx + 14 : mx - 14);
      gMppLbl.setAttribute("y", Math.max(TP + 12, my - 12));
      gMppLbl.setAttribute("text-anchor", right ? "start" : "end");
      gMppLbl.textContent = "MPP " + c.pmpp.toFixed(2) + " W";
    }
    var v = T.vShown || 0;
    var ox = x(v), oy = yP(v * (c ? c.iAt(v) : 0));
    gOp.setAttribute("cx", ox); gOp.setAttribute("cy", oy);
    gOpLine.setAttribute("x1", ox); gOpLine.setAttribute("x2", ox);
    gTrail.forEach(function (dot, i) {
      var tv = T.trail[T.trail.length - 2 - i];
      if (tv === undefined) { dot.setAttribute("visibility", "hidden"); return; }
      dot.setAttribute("visibility", "visible");
      dot.setAttribute("cx", x(tv));
      dot.setAttribute("cy", yP(tv * (c ? c.iAt(tv) : 0)));
      dot.setAttribute("opacity", (0.45 * (1 - i / 8)).toFixed(2));
    });
  }

  /* ---------- Strip chart: harvested vs available ---------- */
  var HIST = 440, SW = 640, SL = 50, SR = 590, ST = 8, SB = 70;
  function sx(i) { return SL + i / (HIST - 1) * (SR - SL); }
  function sy(p) { return SB - p / PMAX * (SB - ST); }
  el("path", { d: "M" + SL + " " + ST + "V" + SB + "H" + SR, "class": "g-axis", fill: "none" }, strip);
  el("text", { x: SL - 8, y: sy(0) + 4, "class": "g-tick", "text-anchor": "end" }, strip).textContent = "0";
  el("text", { x: SL - 8, y: sy(PMAX) + 8, "class": "g-tick", "text-anchor": "end" }, strip).textContent = PMAX + " W";
  el("text", { x: SL, y: 90, "class": "g-tick" }, strip).textContent = "← last ~36 s (one orbit)";
  el("text", { x: SR, y: 90, "class": "g-tick", "text-anchor": "end" }, strip).textContent = "now";
  var sEcl = el("path", { "class": "s-ecl", fill: "none" }, strip);
  var sAv = el("polyline", { "class": "s-avail", fill: "none" }, strip);
  var sGot = el("polyline", { "class": "s-got", fill: "none", stroke: "currentColor" }, strip);

  function drawStrip() {
    var off = HIST - T.hist.length, a = "", b = "", ecl = "";
    T.hist.forEach(function (h, i) {
      var px = sx(off + i).toFixed(1);
      a += px + "," + sy(h[1]).toFixed(1) + " ";
      b += px + "," + sy(h[0]).toFixed(1) + " ";
      if (h[1] === 0) ecl += "M" + px + " " + ST + "h" + ((SR - SL) / (HIST - 1) + 0.6).toFixed(2) + "V" + SB + "h-" + ((SR - SL) / (HIST - 1) + 0.6).toFixed(2) + "Z";
    });
    sAv.setAttribute("points", a);
    sGot.setAttribute("points", b);
    sEcl.setAttribute("d", ecl || "M0 0");
  }

  /* ---------- Readouts ---------- */
  function battery() {
    var k = (1 / STEP_HZ) * (REAL_ORBIT_S / ORBIT_S) / 3600;   // W per step -> Wh of real time
    var got = T.bGot * k, av = T.bAv * k;
    $("b-wh").textContent = got.toFixed(2) + " Wh";
    $("b-ideal").textContent = av.toFixed(2) + " Wh";
    $("b-got-bar").style.width = "calc((100% - 4px) * " + Math.min(1, got / BAT_SCALE).toFixed(4) + ")";
    $("b-ideal-bar").style.width = "calc((100% - 4px) * " + Math.min(1, av / BAT_SCALE).toFixed(4) + ")";
    $("b-scope").textContent = S.orbit || !S.started ? "Stored this orbit" : "Stored since your last change";
  }
  function readouts(c) {
    battery();
    var v = T.vShown || 0;
    $("r-op").textContent = S.started ? v.toFixed(1) + " V · " + T.I.toFixed(2) + " A" : "–";
    $("r-p").textContent = S.started ? T.P.toFixed(2) + " W" : "–";
    $("r-mpp").textContent = (c ? c.pmpp : 0).toFixed(2) + " W";
    $("r-vmpp").textContent = c ? "Maximum power point is at " + c.vmpp.toFixed(1) + " V" : "Eclipse: nothing to track";
    $("ov-eff").textContent = $("r-eff").textContent = S.started && T.Pm > 0.01 ? Math.min(100, 100 * T.P / T.Pm).toFixed(1) + "%" : "–";
    $("r-energy").textContent = T.eAv > 0 ? (100 * T.eGot / T.eAv).toFixed(1) + "%" : "–";
    var status;
    if (!S.started) status = "Ready · press Play an orbit to start";
    else if (S.done) status = "Orbit complete";
    else if (S.orbit) status = "Orbit " + Math.round(S.phase * 100) + "% · " + (S.phase < SUNLIT ? "sunlit" : "eclipse") + (S.paused ? " · paused" : "");
    else status = "Steady conditions";
    $("m-status").textContent = status;
  }

  /* ---------- Controls ---------- */
  var cSun = $("c-sun"), cTemp = $("c-temp");
  var bOrbit = $("b-orbit");
  function resetEnergy() { T.eGot = 0; T.eAv = 0; }
  function resetBattery() { T.bGot = 0; T.bAv = 0; }
  function syncSliders() {
    var lit = S.G > 0;
    var deg = lit ? Math.round(Math.acos(Math.min(1, S.G)) * 180 / Math.PI) : 85;
    cSun.value = Math.min(85, deg);
    $("o-sun").textContent = lit ? deg + "° · " + Math.round(S.G * 100) + "% sun" : "eclipse";
    cTemp.value = Math.round(S.temp);
    $("o-temp").textContent = Math.round(S.temp) + " °C";
    $("ov-env").textContent = (lit ? "Sun " + deg + "°" : "Eclipse") +
      " · " + Math.round(S.temp) + " °C";
  }
  function orbitButton() {
    bOrbit.textContent = !S.orbit ? "▶ Play an orbit" : S.done ? "▶ Play another orbit"
      : S.paused ? "▶ Resume orbit" : "❚❚ Pause orbit";
    bOrbit.setAttribute("aria-pressed", S.orbit && !S.paused ? "true" : "false");
  }
  function stopOrbit() {                            // leave orbit mode for manual control
    if (!S.orbit) return;
    S.orbit = false; S.paused = false; S.done = false;
    orbitButton();
  }
  function newOrbit() {                             // clear the chart and run from the start of an orbit
    S.orbit = true; S.paused = false; S.done = false; S.phase = 0;
    T.hist = []; resetEnergy(); resetBattery(); drawStrip();
    orbitButton();
  }
  function unpause() {
    if (S.done) newOrbit();
    else if (S.paused) { S.paused = false; orbitButton(); }
  }
  cSun.addEventListener("input", function () {
    stopOrbit(); S.G = Math.cos(cSun.value * Math.PI / 180); syncSliders(); resetEnergy(); resetBattery();
  });
  cTemp.addEventListener("input", function () {
    stopOrbit(); S.temp = +cTemp.value; syncSliders(); resetEnergy(); resetBattery();
  });
  document.querySelectorAll("[data-algo]").forEach(function (b) {
    b.addEventListener("click", function () {
      S.algo = b.getAttribute("data-algo");
      document.querySelectorAll("[data-algo]").forEach(function (o) {
        o.setAttribute("aria-pressed", o === b ? "true" : "false");
      });
      T.vPrev = T.v - S.step; resetEnergy();
    });
  });
  bOrbit.addEventListener("click", function () {
    if (!S.orbit) {                                 // first orbit starts just out of eclipse, cold
      S.started = true; S.temp = -55; newOrbit();
    } else if (S.done) {
      newOrbit();                                   // panels carry on from the end of the last orbit
    } else {
      S.paused = !S.paused;                         // pause freezes the tracker, charts and readouts
      orbitButton();
    }
    readouts(currentCurve());
  });
  $("b-reset").addEventListener("click", function () {
    // Back to the start of an orbit, frozen until Play: cold panels just out of eclipse,
    // tracker at its starting voltage, power chart and energy total cleared.
    S.started = false; S.orbit = false; S.paused = false; S.done = false;
    S.phase = 0; S.temp = -55; orbitTick(0);
    T.v = 1; T.dir = 1; T.pPrev = 0; T.vPrev = 0.7; T.iPrev = 0; T.I = 0; T.P = 0;
    T.trail = []; T.vShown = 1; T.hist = []; resetEnergy(); resetBattery();
    orbitButton(); drawStrip(); readouts(currentCurve());
  });
  // Phones show only perturb & observe (the algorithm buttons are hidden there).
  var mq = window.matchMedia ? window.matchMedia("(max-width: 600px)") : null;
  function phoneMode() {
    if (mq && mq.matches && S.algo !== "po") document.querySelector('[data-algo="po"]').click();
  }
  if (mq) { if (mq.addEventListener) mq.addEventListener("change", phoneMode); else mq.addListener(phoneMode); }
  phoneMode();

  syncSliders();
  $("b-scale").textContent = BAT_SCALE.toFixed(1) + " Wh";
  readouts(currentCurve());

  /* ---------- Loop: tracker steps at a fixed rate, drawing every frame ---------- */
  if ("IntersectionObserver" in window) {
    new IntersectionObserver(function (es) { S.visible = es[0].isIntersecting; })
      .observe(chart.closest(".mppt") || chart);
  }
  var acc = 0, last = null;
  function frame(now) {
    requestAnimationFrame(frame);
    if (!S.visible) { last = null; return; }
    var dt = last === null ? 0 : Math.min(0.1, (now - last) / 1000);
    last = now;
    if (S.paused || !S.started) {                   // frozen: paused, or waiting for Play
      var fc = currentCurve(); drawChart(fc);
      if (!S.started) readouts(fc);                 // keep "available" in step with the sliders
      return;
    }
    if (S.orbit) {
      orbitTick(dt);
      if (S.paused) { var ec = currentCurve(); drawChart(ec); drawStrip(); readouts(ec); return; }
    }
    var c = currentCurve();
    acc += dt;
    var stepped = false;
    while (acc >= 1 / STEP_HZ) { acc -= 1 / STEP_HZ; step(c); stepped = true; }
    if (T.vShown === undefined) { step(c); stepped = true; }
    drawChart(c);
    if (stepped) { drawStrip(); readouts(c); }
  }
  requestAnimationFrame(frame);

  // Exposed for testing in the console.
  window.__mppt = { buildCurve: buildCurve, S: S, T: T, VFIX: VFIX };
})();
