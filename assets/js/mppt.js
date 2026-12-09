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
     Six triple-junction cells in series, as two 3-cell substrings, each with a
     bypass diode. Each substring is an ideal single-diode model. */
  var KQ = 8.617e-5;                 // Boltzmann / electron charge, V/K
  var CELL = { voc: 2.70, isc: 0.52, tRef: 28, dVoc: -0.0062, dIsc: 0.00035, n: 3.6 };
  var SUB_CELLS = 3, VBYP = -0.4, SHADE = 0.6;
  var VMAX = 21, PMAX = 9, IMAX = 0.6;

  function substring(G, T) {
    var vt = SUB_CELLS * CELL.n * KQ * (T + 273.15);
    var voc = SUB_CELLS * (CELL.voc + CELL.dVoc * (T - CELL.tRef));
    var isc = CELL.isc + CELL.dIsc * (T - CELL.tRef);
    return { vt: vt, i0: isc / (Math.exp(voc / vt) - 1), isc: isc * G };
  }
  function subV(s, I) {
    if (I > s.isc) return VBYP;    // bypass diode conducts
    return Math.max(VBYP, s.vt * Math.log((s.isc - I) / s.i0 + 1));
  }

  function buildCurve(G, T, shade) {
    if (G < 0.005) return null;
    var subs = [substring(G, T), substring(G * (shade ? SHADE : 1), T)];
    var iTop = Math.max(subs[0].isc, subs[1].isc);
    var Is = [0];
    subs.forEach(function (s) {
      var voc = s.vt * Math.log(s.isc / s.i0 + 1);
      for (var j = 0; j <= 160; j++) {
        Is.push(Math.max(0, s.isc - s.i0 * (Math.exp(voc * j / 160 / s.vt) - 1)));
      }
      Is.push(s.isc * (1 + 1e-9));
    });
    var pts = Is.filter(function (I) { return I <= iTop; })
      .map(function (I) { return [subV(subs[0], I) + subV(subs[1], I), I]; })
      .sort(function (a, b) { return a[0] - b[0] || b[1] - a[1]; });
    var V = pts.map(function (p) { return p[0]; });
    var I = pts.map(function (p) { return p[1]; });
    var voc = V[V.length - 1];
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

  var VFIX = buildCurve(1, 28, false).vmpp;   // fixed-voltage baseline: tuned for 28 °C, full sun

  /* ---------- State ---------- */
  var S = { algo: "po", G: Math.cos(20 * Math.PI / 180), temp: 28, step: 0.3, shade: false,
            orbit: false, paused: false, started: false, phase: 0, scan: null, visible: true };
  var T = { v: 1, dir: 1, pPrev: 0, vPrev: 0.7, iPrev: 0, eGot: 0, eAv: 0, trail: [], hist: [],
            I: 0, P: 0 };
  var curve = null, curveKey = "";

  function currentCurve() {
    var key = S.G.toFixed(4) + "|" + S.temp.toFixed(2) + "|" + S.shade;
    if (key !== curveKey) { curve = buildCurve(S.G, S.temp, S.shade); curveKey = key; }
    return curve;
  }

  /* ---------- One control step of the tracker ---------- */
  function step(c) {
    var vHi = c ? c.voc * 0.98 : 0;
    var v = Math.min(T.v, vHi);
    var I = c ? c.iAt(v) : 0, P = v * I, st = S.step, next = v;

    if (S.scan) {                                   // global sweep, then hand back to the tracker
      if (P > S.scan.best) { S.scan.best = P; S.scan.v = v; }
      next = v + 0.5;
      if (next >= vHi || !c) { next = S.scan.v; S.scan = null; T.dir = 1; }
    } else if (S.algo === "fixed") {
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
    T.pPrev = P; T.vPrev = v; T.iPrev = I; T.I = I; T.P = P;
    T.v = Math.max(0, Math.min(next, vHi));
    if (c) { T.eGot += P; T.eAv += c.pmpp; }
    T.trail.push(v); if (T.trail.length > 8) T.trail.shift();
    T.hist.push([P, c ? c.pmpp : 0]); if (T.hist.length > HIST) T.hist.shift();
    T.vShown = v;
  }

  /* ---------- Orbit mode ---------- */
  var ORBIT_S = 36, SUNLIT = 0.63;
  function orbitTick(dt) {
    var next = S.phase + dt / ORBIT_S;
    if (next >= 1) { T.hist = []; T.eGot = 0; T.eAv = 0; }   // new orbit: clear the harvested-power chart
    S.phase = next % 1;
    var lit = S.phase < SUNLIT;
    S.G = lit ? Math.max(0.15, Math.cos((S.phase / SUNLIT - 0.5) * Math.PI * 0.9)) : 0;
    var tEq = lit ? 15 + 65 * S.G : -65;
    S.temp += (tEq - S.temp) * (1 - Math.exp(-dt / (ORBIT_S * 0.09)));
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
  gEcl.textContent = "Eclipse: no sunlight, the battery carries the load";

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
  var HIST = 200, SW = 640, SL = 50, SR = 590, ST = 8, SB = 70;
  function sx(i) { return SL + i / (HIST - 1) * (SR - SL); }
  function sy(p) { return SB - p / PMAX * (SB - ST); }
  el("path", { d: "M" + SL + " " + ST + "V" + SB + "H" + SR, "class": "g-axis", fill: "none" }, strip);
  el("text", { x: SL - 8, y: sy(0) + 4, "class": "g-tick", "text-anchor": "end" }, strip).textContent = "0";
  el("text", { x: SL - 8, y: sy(PMAX) + 8, "class": "g-tick", "text-anchor": "end" }, strip).textContent = PMAX + " W";
  el("text", { x: SL, y: 90, "class": "g-tick" }, strip).textContent = "← last ~16 s";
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
  function readouts(c) {
    var v = T.vShown || 0;
    $("r-op").textContent = S.started ? v.toFixed(1) + " V · " + T.I.toFixed(2) + " A" : "–";
    $("r-p").textContent = S.started ? T.P.toFixed(2) + " W" : "–";
    $("r-mpp").textContent = (c ? c.pmpp : 0).toFixed(2) + " W";
    $("r-vmpp").textContent = c ? "Maximum power point is at " + c.vmpp.toFixed(1) + " V" : "Eclipse: nothing to track";
    $("r-eff").textContent = S.started && c && c.pmpp > 0.01 ? (100 * T.P / c.pmpp).toFixed(1) + "%" : "–";
    $("r-energy").textContent = T.eAv > 0 ? (100 * T.eGot / T.eAv).toFixed(1) + "%" : "–";
    var status;
    if (!S.started) status = "Ready · press Play an orbit to start";
    else if (S.scan) status = "Scanning the whole curve…";
    else if (S.orbit) status = "Orbit " + Math.round(S.phase * 100) + "% · " + (S.phase < SUNLIT ? "sunlit" : "eclipse") + (S.paused ? " · paused" : "");
    else status = "Steady conditions";
    $("m-status").textContent = status;
  }

  /* ---------- Controls ---------- */
  var cSun = $("c-sun"), cTemp = $("c-temp"), cStep = $("c-step"), cShade = $("c-shade");
  var bOrbit = $("b-orbit");
  function resetEnergy() { T.eGot = 0; T.eAv = 0; }
  function syncSliders() {
    var lit = S.G > 0;
    var deg = lit ? Math.round(Math.acos(Math.min(1, S.G)) * 180 / Math.PI) : 85;
    cSun.value = Math.min(85, deg);
    $("o-sun").textContent = lit ? deg + "° · " + Math.round(S.G * 100) + "% sun" : "eclipse";
    cTemp.value = Math.round(S.temp);
    $("o-temp").textContent = Math.round(S.temp) + " °C";
  }
  function orbitButton() {
    bOrbit.textContent = !S.orbit ? "▶ Play an orbit" : S.paused ? "▶ Resume orbit" : "❚❚ Pause orbit";
    bOrbit.setAttribute("aria-pressed", S.orbit && !S.paused ? "true" : "false");
  }
  function stopOrbit() {                            // leave orbit mode for manual control
    if (!S.orbit) return;
    S.orbit = false; S.paused = false;
    orbitButton();
  }
  function unpause() { if (S.paused) { S.paused = false; orbitButton(); } }
  cSun.addEventListener("input", function () {
    stopOrbit(); S.G = Math.cos(cSun.value * Math.PI / 180); syncSliders(); resetEnergy();
  });
  cTemp.addEventListener("input", function () {
    stopOrbit(); S.temp = +cTemp.value; syncSliders(); resetEnergy();
  });
  cStep.addEventListener("input", function () {
    S.step = +cStep.value; $("o-step").textContent = S.step.toFixed(2) + " V"; resetEnergy();
  });
  cShade.addEventListener("change", function () { S.shade = cShade.checked; resetEnergy(); });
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
    if (!S.orbit) {                                 // start a fresh orbit, leaving eclipse cold
      S.started = true; S.orbit = true; S.paused = false; S.phase = 0; S.temp = -55;
      T.hist = []; resetEnergy(); drawStrip();
    } else {
      S.paused = !S.paused;                         // pause freezes the tracker, charts and readouts
    }
    orbitButton();
    readouts(currentCurve());
  });
  $("b-scan").addEventListener("click", function () { unpause(); S.scan = { best: -1, v: 0 }; T.v = 0; });
  $("b-reset").addEventListener("click", function () {
    unpause(); S.scan = null; T.v = 1; T.dir = 1; T.pPrev = 0; T.vPrev = 0.7; T.trail = []; resetEnergy();
  });
  syncSliders();
  readouts(currentCurve());

  /* ---------- Loop: tracker steps at a fixed rate, drawing every frame ---------- */
  if ("IntersectionObserver" in window) {
    new IntersectionObserver(function (es) { S.visible = es[0].isIntersecting; })
      .observe(chart.closest(".mppt") || chart);
  }
  var STEP_HZ = 12, acc = 0, last = null;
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
    if (S.orbit) orbitTick(dt);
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
