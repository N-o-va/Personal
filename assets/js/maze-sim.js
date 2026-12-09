/* Maze robot simulator.
   The controller follows the final Task 4 MicroPython file's
   rules (thresholds, duty pairs, pivot turns), driving continuously instead of
   pulsing and pausing. The maze is the one from
   the final Task 4 run, traced from the run video, so its dimensions are
   estimates. Motors and sensors are models.
   The Kalman filter underneath is display-only: like the real robot, the
   simulated robot drives on the raw readings. */
(function () {
  "use strict";
  var root = document.getElementById("maze-sim");
  if (!root) return;

  /* ---------- Maze: the final Task 4 run, traced from the video ----------
     Coordinates are cm, x to the right, y pointing down the board (screen
     orientation). About 105 x 150 cm with 32-38 cm paths. */
  var WALLS = [
    [0, 0, 73, 0],        // back wall, left part (the start lane's top end is open)
    [0, 0, 0, 150],       // long left wall
    [0, 150, 105, 150],   // front wall
    [105, 0, 105, 121],   // right wall of the start lane
    [73, 0, 73, 80],      // divider: the robot goes down one side and back up the other
    [35, 42, 35, 121],    // inner wall
    [35, 121, 105, 121]   // inner wall's bottom; the gap below it on the right is the exit
  ].map(function (w) {
    var dx = w[2] - w[0], dy = w[3] - w[1], L = Math.hypot(dx, dy);
    return { ax: w[0], ay: w[1], bx: w[2], by: w[3], nx: -dy / L, ny: dx / L };
  });
  var CORNERS = [];
  WALLS.forEach(function (w) {
    [[w.ax, w.ay], [w.bx, w.by]].forEach(function (c) {
      if (!CORNERS.some(function (k) { return Math.hypot(k.x - c[0], k.y - c[1]) < 0.5; })) CORNERS.push({ x: c[0], y: c[1] });
    });
  });
  var EXIT_X = 105, EXIT_Y = 121;
  var VIEW = { x0: -6, y0: -13, x1: 129, y1: 157 };

  /* ---------- Robot geometry (cm, body frame: +x forward, +y right) ---------- */
  var BODY = { rear: -11, front: 6.5, half: 5 };
  var WHEEL = { len: 3.3, half: 6.5 };                // wheels stick out past the chassis
  var TRACK = 13;                                      // effective wheel spacing for turning
  var SENSORS = {
    front: { x: 7, y: 2.5, a: 0 },
    side:  { x: 4, y: 6.5, a: Math.PI / 2 }          // faces the right-hand wall
  };
  // collision boxes in the body frame: [rear, front, half-width]
  var BOXES = [[BODY.rear, BODY.front, BODY.half], [-WHEEL.len, WHEEL.len, WHEEL.half],
               [2, 6, 7], [6, 8.5, 4]];                     // side and front sensors

  /* ---------- Constants copied from AE 1 Task 4.py ---------- */
  var SPEED_A = 24000, SPEED_B = 27000;                // right / left cruise
  var SPEED_A_TURN = 24500, SPEED_B_TURN = 31000;
  var TURN_A = 35000, TURN_B = 41500;                  // speed_a / speed_b in turn_left/right
  var FRONT_DANGER = 15, SIDE_OPTIMAL = 10, SIDE_MIN = 7, SIDE_MAX = 20;
  var END_READS = 5;                                   // continuous version only (see controller)

  /* ---------- Motor model ----------
     Linear above a deadband, fitted so both calibrated pairs drive straight:
     24 000 R = 27 000 L (cruise) and 35 000 R = 41 500 L (turns). */
  var K_R, K_L, DEAD_R, DEAD_L;
  function motorFit(deadR, cruise) {
    DEAD_R = deadR;
    K_R = cruise / (SPEED_A - deadR);                 // right motor at cruise duty -> cruise cm/s
    K_L = K_R * (TURN_A - SPEED_A) / (TURN_B - SPEED_B);
    DEAD_L = TURN_B - (TURN_A - deadR) * K_R / K_L;
  }
  motorFit(14000, 17);                               // deadband and cruise speed (cm/s): estimates
  function wheelSpeed(duty, left) {
    var mag = Math.abs(duty);
    var v = left ? Math.max(0, mag - DEAD_L) * K_L : Math.max(0, mag - DEAD_R) * K_R;
    return duty < 0 ? -v : v;
  }
  var TAU_UP = 0.07, TAU_DOWN = 0.05;                 // motor spin-up / coast-down (s)

  /* ---------- HC-SR04 model (ElecFreaks datasheet) ---------- */
  var BEAM = 15 * Math.PI / 180;      // measuring angle
  var MAX_RANGE = 400, MIN_RANGE = 2;
  var MISS_P = 0.02;                  // occasional missed echo (modelled)
  var ECHO_A0 = 30, ECHO_A1 = 50;     // echo returns below 30° incidence, never above 50° (modelled)
  var CORNER_P = 0.6;                 // chance a wall end inside the cone echoes (modelled)
  function sigma(d) { return Math.hypot(0.3, 0.01 * d); }   // 3 mm accuracy + 1 % of range

  /* ---------- Seeded RNG ---------- */
  var seed = 1;
  function rng() {
    seed |= 0; seed = seed + 0x6D2B79F5 | 0;
    var t = Math.imul(seed ^ seed >>> 15, 1 | seed);
    t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t;
    return ((t ^ t >>> 14) >>> 0) / 4294967296;
  }
  function gauss() { return Math.sqrt(-2 * Math.log(1 - rng())) * Math.cos(2 * Math.PI * rng()); }

  /* ---------- Geometry helpers ---------- */
  function cast(ox, oy, a) {
    var dx = Math.cos(a), dy = Math.sin(a), best = Infinity, inc = 0;
    for (var i = 0; i < WALLS.length; i++) {
      var w = WALLS[i], ex = w.bx - w.ax, ey = w.by - w.ay;
      var den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-9) continue;
      var qx = w.ax - ox, qy = w.ay - oy;
      var t = (qx * ey - qy * ex) / den, u = (qx * dy - qy * dx) / den;
      if (t > 0 && u >= 0 && u <= 1 && t < best) {
        best = t; inc = Math.acos(Math.min(1, Math.abs(dx * w.nx + dy * w.ny)));
      }
    }
    return { d: best, inc: inc };
  }
  function hits(x, y, th) {
    var c = Math.cos(th), s = Math.sin(th);
    for (var i = 0; i < WALLS.length; i++) {
      var w = WALLS[i];
      // wall endpoints in the body frame
      var ax = (w.ax - x) * c + (w.ay - y) * s, ay = -(w.ax - x) * s + (w.ay - y) * c;
      var bx = (w.bx - x) * c + (w.by - y) * s, by = -(w.bx - x) * s + (w.by - y) * c;
      for (var b = 0; b < BOXES.length; b++) if (clips(ax, ay, bx, by, BOXES[b])) return true;
    }
    return false;
  }
  // Liang-Barsky: does segment (ax,ay)-(bx,by) cross the box?
  function clips(ax, ay, bx, by, box) {
    var t0 = 0, t1 = 1, dx = bx - ax, dy = by - ay;
    var p = [-dx, dx, -dy, dy], q = [ax - box[0], box[1] - ax, ay + box[2], box[2] - ay];
    for (var k = 0; k < 4; k++) {
      if (p[k] === 0) { if (q[k] < 0) return false; continue; }
      var r = q[k] / p[k];
      if (p[k] < 0) { if (r > t1) return false; if (r > t0) t0 = r; }
      else { if (r < t0) return false; if (r < t1) t1 = r; }
    }
    return true;
  }
  function sensorPose(sn) {
    var c = Math.cos(S.th), s = Math.sin(S.th);
    return { x: S.x + sn.x * c - sn.y * s, y: S.y + sn.x * s + sn.y * c, a: S.th + sn.a };
  }

  /* One HC-SR04 ping: returns what get_distance() would return (-1 on timeout). */
  function ping(sn) {
    var o = sensorPose(sn), truth = cast(o.x, o.y, o.a).d, best = Infinity;
    for (var i = 0; i < 11; i++) {
      var h = cast(o.x, o.y, o.a + (i / 10 - 0.5) * BEAM);
      if (h.d === Infinity) continue;
      var deg = h.inc * 180 / Math.PI;
      var pEcho = deg < ECHO_A0 ? 1 : deg > ECHO_A1 ? 0 : (ECHO_A1 - deg) / (ECHO_A1 - ECHO_A0);   // oblique cardboard scatters the echo away
      if (h.d < best && rng() < pEcho) best = h.d;
    }
    // wall ends and corners scatter sound in every direction, so they echo from any angle
    for (var j = 0; j < CORNERS.length; j++) {
      var cx0 = CORNERS[j].x - o.x, cy0 = CORNERS[j].y - o.y, dc = Math.hypot(cx0, cy0);
      if (dc >= best) continue;
      var off = Math.atan2(cy0, cx0) - o.a;
      off = Math.atan2(Math.sin(off), Math.cos(off));
      if (Math.abs(off) > BEAM / 2) continue;
      if (cast(o.x, o.y, o.a + off).d < dc - 0.5) continue;    // hidden behind another wall
      if (rng() < CORNER_P) best = dc;
    }
    var raw;
    if (best > MAX_RANGE || rng() < MISS_P) raw = -1;
    else if (best < MIN_RANGE) raw = MIN_RANGE + rng() * 3;
    else raw = Math.max(MIN_RANGE, best + gauss() * sigma(best));
    return { raw: raw, truth: truth, o: o, hit: best };
  }

  /* ---------- Kalman filter (display only) ---------- */
  function KF() { return { x: 0, P: 1e4, init: false, rej: 0, K: 0 }; }
  function kfStep(f, z, u, q, reset) {
    // predict
    f.x += u; f.P += q;
    if (reset) f.P = 1e4;
    var R = sigma(z) * sigma(z);
    if (!f.init) { f.x = z; f.P = R; f.init = true; f.K = 1; return false; }
    var innov = z - f.x, gate = Math.max(2, 3 * Math.sqrt(f.P + R));
    if (Math.abs(innov) > gate && f.rej < 2) { f.rej++; f.K = 0; return true; }
    if (f.rej >= 2) f.P = 1e4;     // three in a row: the wall really changed
    f.rej = 0;
    f.K = f.P / (f.P + R);
    f.x += f.K * innov;
    f.P *= 1 - f.K;
    return false;
  }

  /* ---------- Simulation state ---------- */
  var S;
  var HIST = 100;
  function startPose() {
    // Top of the start lane, heading down it, side sensor ~8 cm from the divider.
    return { x: 73 + 8 + SENSORS.side.y, y: 14, th: Math.PI / 2 };
  }
  function reset() {
    var p = startPose();
    S = {
      x: p.x, y: p.y, th: p.th, vL: 0, vR: 0, dutyL: 0, dutyR: 0,
      gL: 1 + 0.02 * gauss(), gR: 1 + 0.02 * gauss(),   // run-to-run motor variation
      t: 0, queue: [], action: null, left: 0,
      state: "READY", codeState: "EXPLORING",
      reading: null, touches: 0, touching: false, lastTouch: -9,
      trail: [{ x: p.x, y: p.y }], trailT: 0, log: [],
      odo: 0, odoAbs: 0, pivoted: false,
      kf: { front: KF(), side: KF() }, hist: [], nRead: 0, nTimeout: 0, nRej: 0,
      err: { raw: 0, est: 0, n: 0 },
      done: false, result: null, falseEnds: 0, acc: 0, endRun: 0
    };
  }

  function act(cmdL, cmdR, d, state, pivot) { S.queue.push({ L: cmdL, R: cmdR, d: d, state: state, pivot: !!pivot }); }
  function stopFor(d, state) { act(0, 0, d, state); }
  function hold(d) { S.queue.push({ hold: true, d: d }); }

  function log(line, cls) {
    S.log.push({ t: line, c: cls });
    if (S.log.length > 6) S.log.shift();
  }

  function record(f, s) {
    S.nRead++;
    var u = -S.odo, qF = Math.pow(0.15 * S.odoAbs, 2) + 0.05, qS = Math.pow(0.10 * S.odoAbs, 2) + 0.05;
    var e = { n: S.nRead };
    [["front", f, u, qF], ["side", s, 0, qS]].forEach(function (r) {
      var key = r[0], p = r[1], z = p.raw < 0 ? 100 : p.raw;
      if (p.raw < 0) S.nTimeout++;
      var rej = kfStep(S.kf[key], z, r[2], r[3], S.pivoted);
      if (rej) S.nRej++;
      e[key] = { z: z, to: p.raw < 0, truth: p.truth, x: S.kf[key].x, rej: rej, K: S.kf[key].K, sd: Math.sqrt(S.kf[key].P) };
      if (p.truth < 60) {
        S.err.raw += Math.pow(z - p.truth, 2);
        S.err.est += Math.pow(S.kf[key].x - p.truth, 2);
        S.err.n++;
      }
    });
    S.hist.push(e);
    if (S.hist.length > HIST) S.hist.shift();
    S.odo = 0; S.odoAbs = 0; S.pivoted = false;
  }

  function outOfMaze() {
    var o = sensorPose(SENSORS.side);
    return o.x > EXIT_X && o.y > EXIT_Y;
  }

  /* One pass of autonomous_navigation()'s while loop, queued as timed actions. */
  function controller() {
    var f = ping(SENSORS.front), s = ping(SENSORS.side);
    var front = f.raw < 0 ? 100 : f.raw, side = s.raw < 0 ? 100 : s.raw;
    S.reading = { f: f, s: s, front: front, side: side };
    record(f, s);
    // get_distance() waits for the echo; a timeout costs ~30 ms
    var senseT = (f.raw < 0 ? 0.03 : 2 * front / 34300) + (s.raw < 0 ? 0.03 : 2 * side / 34300) + 0.001;
    hold(senseT);
    log("State: " + S.codeState + " | Front: " + front.toFixed(1) + "cm | Side: " + side.toFixed(1) + "cm");

    // END needs five open readings in a row (0.5 s). Reading ten times a second,
    // a single stray timeout would otherwise stop the robot for 8 s.
    S.endRun = side > 50 && front > 50 ? S.endRun + 1 : 0;
    if (S.endRun >= END_READS) {
      log("end", "st");
      if (outOfMaze()) { finish("out"); return; }
      S.falseEnds++; S.endRun = 0;
      stopFor(8, "END");
    }
    // Same rules, thresholds and duty pairs as the real file, but steering
    // continuously: no stop-and-re-measure pause after each move.
    if (front < FRONT_DANGER) {
      S.codeState = "AVOIDING";
      if (side < SIDE_MAX) {
        log("Turning left (away from wall)", "st");
        act(-TURN_B, TURN_A, 0.175, "AVOIDING", true);     // turn_left()
      } else {
        log("Turning right (toward open space)", "st");
        act(TURN_B, -TURN_A, 0.18, "AVOIDING", true);      // turn_right()
      }
      act(SPEED_B, SPEED_A, 0, "AVOIDING");                 // drive on straight away
      S.codeState = "EXPLORING";
    } else if (side < SIDE_MIN) {
      S.codeState = "AWAY_FROM_WALL";
      act(SPEED_B >> 1, SPEED_A, 0, "AWAY_FROM_WALL");
    } else if (side > SIDE_OPTIMAL) {
      S.codeState = "TOWARD_WALL";
      act(SPEED_B_TURN, SPEED_A_TURN, 0, "TOWARD_WALL");
    } else if (side > SIDE_MIN && side < SIDE_MAX) {
      S.codeState = "WALL_FOLLOWING";
      act(SPEED_B, SPEED_A, 0, "WALL_FOLLOWING");
    } else {
      S.codeState = "EXPLORING";
      act(SPEED_B, SPEED_A, 0, "EXPLORING");
    }
    hold(0.1);                                              // utime.sleep(0.1): motors keep running
  }

  function finish(kind) {
    S.done = true; S.result = kind; S.queue = []; S.action = null;
    S.dutyL = S.dutyR = 0; S.state = kind === "out" ? "END" : S.state;
  }

  function nextAction() {
    if (!S.queue.length) controller();
    if (S.done) return;
    var a = S.queue.shift();
    S.action = a; S.left = a.d;
    if (!a.hold) { S.dutyL = a.L; S.dutyR = a.R; S.state = a.state; }
  }

  function physics(h) {
    var tL = wheelSpeed(S.dutyL, true) * S.gL, tR = wheelSpeed(S.dutyR, false) * S.gR;
    S.vL += (tL - S.vL) * (1 - Math.exp(-h / (Math.abs(tL) > Math.abs(S.vL) ? TAU_UP : TAU_DOWN)));
    S.vR += (tR - S.vR) * (1 - Math.exp(-h / (Math.abs(tR) > Math.abs(S.vR) ? TAU_UP : TAU_DOWN)));
    // nominal odometry (what the commands alone predict) for the filter
    var nL = wheelSpeed(S.dutyL, true), nR = wheelSpeed(S.dutyR, false);
    S.odo += (nL + nR) / 2 * h; S.odoAbs += Math.abs(nL + nR) / 2 * h;
    if (nL * nR < 0) S.pivoted = true;

    var v = (S.vL + S.vR) / 2, w = (S.vL - S.vR) / TRACK;   // y-down: +w turns right
    var th = S.th + w * h, x = S.x + v * Math.cos(S.th + w * h / 2) * h, y = S.y + v * Math.sin(S.th + w * h / 2) * h;
    if (!hits(x, y, th)) { S.touching = false; S.x = x; S.y = y; S.th = th; return; }
    // contact: let it scrape along the wall (keep whichever part of the motion is free)
    if (!S.touching && S.t - S.lastTouch > 0.5) S.touches++;
    S.touching = true; S.lastTouch = S.t;
    if (tryPose(S.x, S.y, th)) return;                       // turn in place
    for (var k = 0; k < 8; k++) {                            // turn while the wall shoves it
      var a = k * Math.PI / 4;
      if (tryPose(x + 0.15 * Math.cos(a), y + 0.15 * Math.sin(a), th)) return;
    }
    if (tryPose(x, y, S.th)) return;                         // slide without turning
    S.vL *= 0.5; S.vR *= 0.5;
  }

  function tryPose(x, y, th) {
    if (hits(x, y, th)) return false;
    S.x = x; S.y = y; S.th = th;
    return true;
  }

  var MAX_T = 360;
  var FIRST_SEED = 1;
  // Fixed 4 ms physics ticks, so a run plays out the same at any speed or frame rate.
  var TICK = 0.004;
  function advance(dt) {
    S.acc += dt;
    while (S.acc >= TICK && !S.done) { S.acc -= TICK; tick(TICK); }
  }
  function tick(h) {
    while (h > 1e-12 && !S.done) {
      if (!S.action || S.left <= 1e-9) {
        nextAction();
        if (S.done) return;
        if (S.left <= 1e-9) { S.action = null; continue; }
      }
      var k = Math.min(h, S.left);
      physics(k); S.t += k; S.left -= k; h -= k;
      S.trailT += k;
      if (S.trailT > 0.1) { S.trailT = 0; S.trail.push({ x: S.x, y: S.y }); }
      if (S.t > MAX_T) finish("stuck");
      else if (S.y < -12) finish("lost");             // wandered back out of the open start
    }
  }

  /* ---------- Drawing: maze canvas ---------- */
  var cv = root.querySelector(".maze-canvas"), ctx = cv.getContext("2d");
  var col = {};
  function readColors() {
    var cs = getComputedStyle(root);
    ["--text", "--text-2", "--text-3", "--accent", "--warn", "--ok", "--surface", "--surface-2", "--border-strong"].forEach(function (k) {
      col[k] = cs.getPropertyValue(k).trim() || "#888";
    });
  }
  var scale = 1, W = 0, H = 0;
  function sizeCanvas() {
    var dpr = window.devicePixelRatio || 1, cw = cv.clientWidth;
    W = cw; H = cw * (VIEW.y1 - VIEW.y0) / (VIEW.x1 - VIEW.x0);
    cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr);
    scale = W / (VIEW.x1 - VIEW.x0);
    ctx.setTransform(dpr * scale, 0, 0, dpr * scale, -VIEW.x0 * dpr * scale, -VIEW.y0 * dpr * scale);
  }
  function wedge(o, len, color, alpha) {
    ctx.globalAlpha = alpha;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(o.x, o.y);
    ctx.arc(o.x, o.y, len, o.a - BEAM / 2, o.a + BEAM / 2);
    ctx.closePath();
    ctx.fill();
    ctx.globalAlpha = 1;
  }
  function draw() {
    readColors();
    ctx.save();
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.clearRect(0, 0, cv.width, cv.height);
    ctx.restore();
    var px = 1 / scale;

    // labels
    ctx.fillStyle = col["--text-3"];
    ctx.font = "500 " + (11 * px) + "px 'IBM Plex Mono', monospace";
    ctx.textAlign = "center";
    ctx.fillText("START ↓", 89, -4);
    ctx.fillText("EXIT", 117, 133);
    ctx.fillText("→", 117, 133 + 14 * px);
    ctx.textAlign = "left";
    ctx.fillText("≈ 105 × 150 cm", 0, -4);

    // trail
    if (S.trail.length > 1) {
      ctx.strokeStyle = col["--accent"]; ctx.globalAlpha = 0.45; ctx.lineWidth = 1.6 * px * 1.2;
      ctx.beginPath(); ctx.moveTo(S.trail[0].x, S.trail[0].y);
      for (var i = 1; i < S.trail.length; i++) ctx.lineTo(S.trail[i].x, S.trail[i].y);
      ctx.lineTo(S.x, S.y); ctx.stroke(); ctx.globalAlpha = 1;
    }

    // walls
    ctx.strokeStyle = col["--text-2"]; ctx.lineWidth = Math.max(1.2, 2.6 * px); ctx.lineCap = "round";
    ctx.beginPath();
    WALLS.forEach(function (w) { ctx.moveTo(w.ax, w.ay); ctx.lineTo(w.bx, w.by); });
    ctx.stroke();

    // sensor beams (last reading)
    if (S.reading) {
      [["f", "front"], ["s", "side"]].forEach(function (k) {
        var r = S.reading[k[0]], o = sensorPose(SENSORS[k[1]]);
        var len = r.raw < 0 ? 45 : Math.min(r.raw, 120);
        wedge(o, len, r.raw < 0 ? col["--text-3"] : col["--warn"], r.raw < 0 ? 0.12 : 0.22);
        if (r.raw >= 0) {
          ctx.fillStyle = col["--warn"];
          ctx.beginPath(); ctx.arc(o.x + Math.cos(o.a) * r.raw, o.y + Math.sin(o.a) * r.raw, 1.3, 0, 7); ctx.fill();
        }
      });
    }

    // robot
    ctx.save();
    ctx.translate(S.x, S.y); ctx.rotate(S.th);
    ctx.fillStyle = col["--surface"]; ctx.strokeStyle = col["--text"]; ctx.lineWidth = 1.4 * px;
    ctx.beginPath(); ctx.rect(BODY.rear, -BODY.half, BODY.front - BODY.rear, 2 * BODY.half); ctx.fill(); ctx.stroke();
    ctx.fillStyle = col["--text"];
    ctx.fillRect(-WHEEL.len, -WHEEL.half, 2 * WHEEL.len, 1.5);
    ctx.fillRect(-WHEEL.len, WHEEL.half - 1.5, 2 * WHEEL.len, 1.5);
    ctx.fillStyle = col["--warn"];
    ctx.fillRect(SENSORS.front.x - 1.6, SENSORS.front.y - 2.6, 1.6, 5.2);
    ctx.fillRect(SENSORS.side.x - 2.6, SENSORS.side.y - 1.6, 5.2, 1.6);
    ctx.fillStyle = col["--accent"];
    ctx.beginPath(); ctx.moveTo(BODY.front - 1, 0); ctx.lineTo(BODY.front - 5, -2.4); ctx.lineTo(BODY.front - 5, 2.4); ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  /* ---------- Drawing: sensor chart ---------- */
  var NS = "http://www.w3.org/2000/svg";
  var chart = root.querySelector(".maze-chart");
  var CW = 640, CH = 210, M = { l: 40, r: 12, t: 26, b: 24 }, YMAX = 60;
  var phoneMQ = window.matchMedia("(max-width: 600px)");
  var which = "side";
  function el(tag, attrs, parent) {
    var n = document.createElementNS(NS, tag);
    for (var k in attrs) n.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(n);
    return n;
  }
  function cy(v) { return M.t + (CH - M.t - M.b) * (1 - Math.min(v, YMAX) / YMAX); }
  function cx(i) { return M.l + (CW - M.l - M.r) * (i / (HIST - 1)); }
  function drawChart() {
    var phone = phoneMQ.matches;
    CW = phone ? 400 : 640; CH = phone ? 270 : 210; M.l = phone ? 34 : 40;
    chart.setAttribute("viewBox", "0 0 " + CW + " " + CH);
    while (chart.firstChild) chart.removeChild(chart.firstChild);
    var g = el("g", {}, chart);
    // threshold markers from the controller
    if (which === "side") {
      el("rect", { x: M.l, y: cy(SIDE_OPTIMAL), width: CW - M.l - M.r, height: cy(SIDE_MIN) - cy(SIDE_OPTIMAL), "class": "k-band", fill: "currentColor", opacity: 0.12 }, g);
      thr(SIDE_MAX, "SIDE_MAX 20"); thr(50, "END > 50");
      el("text", { x: CW - M.r - 4, y: cy(SIDE_OPTIMAL) - 4, "class": "k-thr-label", "text-anchor": "end" }, g).textContent = "target 7–10";
    } else {
      thr(FRONT_DANGER, "FRONT_DANGER 15"); thr(50, "END > 50");
    }
    function thr(v, label) {
      el("line", { x1: M.l, x2: CW - M.r, y1: cy(v), y2: cy(v), "class": "k-thr", fill: "none" }, g);
      el("text", { x: CW - M.r - 4, y: cy(v) - 4, "class": "k-thr-label", "text-anchor": "end" }, g).textContent = label;
    }
    // axes + ticks
    [0, 20, 40, 60].forEach(function (v) {
      el("line", { x1: M.l, x2: CW - M.r, y1: cy(v), y2: cy(v), "class": "k-grid", fill: "none" }, g);
      el("text", { x: M.l - 6, y: cy(v) + 4, "class": "k-tick", "text-anchor": "end" }, g).textContent = v;
    });
    el("text", { x: M.l - 6, y: 15, "class": "k-tick", "text-anchor": "end" }, g).textContent = "100";
    el("line", { x1: M.l, x2: CW - M.r, y1: 12, y2: 12, "class": "k-grid", fill: "none" }, g);
    el("text", { x: M.l, y: CH - 6, "class": "k-tick" }, g).textContent = phone ? "cm · top row: timeout (= 100) or > 60" : "cm · last " + HIST + " readings · top row: timeout (read as 100) or over 60 cm";

    var hs = S.hist, off = HIST - hs.length;
    if (!hs.length) return;
    function yv(v) { return v > YMAX ? 12 : cy(v); }
    // true distance
    var dT = "", dE = "";
    hs.forEach(function (h, i) {
      var r = h[which];
      dT += (i ? "L" : "M") + cx(i + off).toFixed(1) + " " + yv(r.truth).toFixed(1);
      dE += (i ? "L" : "M") + cx(i + off).toFixed(1) + " " + yv(r.x).toFixed(1);
    });
    el("path", { d: dT, "class": "k-truth", fill: "none" }, g);
    el("path", { d: dE, "class": "k-est", fill: "none" }, g);
    hs.forEach(function (h, i) {
      var r = h[which], x = cx(i + off), y = yv(r.z);
      if (r.rej) {
        el("path", { d: "M" + (x - 4) + " " + (y - 4) + "L" + (x + 4) + " " + (y + 4) + "M" + (x - 4) + " " + (y + 4) + "L" + (x + 4) + " " + (y - 4), "class": "k-rej", fill: "none" }, g);
      } else {
        el("circle", { cx: x, cy: y, r: 2.4, "class": "k-raw" }, g);
      }
    });
  }

  /* ---------- Readouts ---------- */
  function $(id) { return document.getElementById(id); }
  function fmtDuty(d) {
    if (!d) return "0 · stop";
    return Math.abs(d).toLocaleString("en-US").replace(",", " ") + (d < 0 ? " rev" : " fwd");
  }
  function fmtT(t) { var m = Math.floor(t / 60), s = Math.floor(t % 60); return m + ":" + (s < 10 ? "0" : "") + s; }
  var STATES = ["AVOIDING", "AWAY_FROM_WALL", "TOWARD_WALL", "WALL_FOLLOWING", "END"];
  function readouts() {
    var r = S.reading;
    $("z-front").textContent = r ? (r.f.raw < 0 ? "timeout → 100" : r.front.toFixed(1) + " cm") : "–";
    $("z-side").textContent = r ? (r.s.raw < 0 ? "timeout → 100" : r.side.toFixed(1) + " cm") : "–";
    $("z-left").textContent = fmtDuty(S.dutyL);
    $("z-right").textContent = fmtDuty(S.dutyR);
    $("z-time").textContent = fmtT(S.t);
    $("z-touch").textContent = S.touches;
    root.querySelectorAll(".maze-states span").forEach(function (n) {
      n.classList.toggle("on", n.getAttribute("data-s") === S.state);
    });
    $("z-serial").innerHTML = S.log.map(function (l) {
      return l.c ? '<span class="st">' + l.t + "</span>" : l.t;
    }).join("<br>");
    // filter readout
    var h = S.hist[S.hist.length - 1];
    if (h) {
      var k = h[which];
      $("k-last").textContent = (k.to ? "timeout → 100" : k.z.toFixed(1) + " cm") + (k.rej ? " (rejected)" : "");
      $("k-est").textContent = k.x.toFixed(1) + " ± " + k.sd.toFixed(1) + " cm";
      $("k-trust").textContent = k.rej ? "0 %" : Math.round(k.K * 100) + " %";
    } else {
      $("k-last").textContent = $("k-est").textContent = $("k-trust").textContent = "–";
    }
    $("k-counts").textContent = S.nRead + " readings · " + S.nTimeout + " timeouts · " + S.nRej + " rejected by the gate";
    if (S.err.n) {
      $("k-rms").textContent = "RMS error vs true distance: raw " + Math.sqrt(S.err.raw / S.err.n).toFixed(1) +
        " cm · filtered " + Math.sqrt(S.err.est / S.err.n).toFixed(1) + " cm";
    } else $("k-rms").textContent = "";
    status();
  }

  var running = false, visible = true, last = 0, speed = 1;
  var runBtn = $("z-run");
  function status() {
    var t;
    if (S.done && S.result === "out") t = "Out of the maze in " + fmtT(S.t) + " robot time · " + S.touches + (S.touches === 1 ? " wall touch" : " wall touches");
    else if (S.done && S.result === "lost") t = "Turned around and left through the start · try another run";
    else if (S.done) t = "Stuck · the robot didn't get out in " + fmtT(MAX_T);
    else if (!S.t) t = "Ready · press Run the maze";
    else if (!running) t = "Paused";
    else t = "Running · " + speed + "× speed";
    $("z-status").textContent = t;
    runBtn.textContent = S.done ? "▶ Run again" : running ? "❚❚ Pause" : S.t ? "▶ Resume" : "▶ Run the maze";
  }

  /* ---------- Loop + controls ---------- */
  function frame(ts) {
    var dt = Math.min(0.05, (ts - last) / 1000 || 0);
    last = ts;
    if (running && visible) {
      advance(dt * speed);
      if (S.done) running = false;
      draw(); drawChart(); readouts();
    }
    requestAnimationFrame(frame);
  }
  function fullRedraw() { draw(); drawChart(); readouts(); }

  runBtn.addEventListener("click", function () {
    if (S.done) { seed = (Math.random() * 1e9) | 0; reset(); running = true; }
    else running = !running;
    fullRedraw();
  });
  $("z-reset").addEventListener("click", function () {
    running = false; seed = (Math.random() * 1e9) | 0; reset(); fullRedraw();
  });
  root.querySelectorAll("[data-speed]").forEach(function (b) {
    b.addEventListener("click", function () {
      speed = +b.getAttribute("data-speed");
      root.querySelectorAll("[data-speed]").forEach(function (o) { o.setAttribute("aria-pressed", o === b ? "true" : "false"); });
      status();
    });
  });
  root.querySelectorAll("[data-sensor]").forEach(function (b) {
    b.addEventListener("click", function () {
      which = b.getAttribute("data-sensor");
      root.querySelectorAll("[data-sensor]").forEach(function (o) { o.setAttribute("aria-pressed", o === b ? "true" : "false"); });
      drawChart(); readouts();
    });
  });
  if ("IntersectionObserver" in window) {
    new IntersectionObserver(function (es) { visible = es[0].isIntersecting; }).observe(root);
  }
  window.addEventListener("resize", function () { sizeCanvas(); draw(); });
  var mq = window.matchMedia("(prefers-color-scheme: dark)");
  if (mq.addEventListener) mq.addEventListener("change", draw);
  new MutationObserver(function () { draw(); }).observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });

  seed = FIRST_SEED;   // first run: a fixed seed so the page looks the same on load
  reset();
  sizeCanvas();
  fullRedraw();
  requestAnimationFrame(frame);

  /* For testing: run whole mazes without drawing. */
  window.__maze = {
    S: function () { return S; },
    headless: function (sd, maxT) {
      seed = sd; reset();
      var lim = maxT || MAX_T;
      while (!S.done && S.t < lim) advance(0.05);
      var out = { seed: sd, result: S.result, t: +S.t.toFixed(1), touches: S.touches, falseEnds: S.falseEnds, reads: S.nRead, timeouts: S.nTimeout, rej: S.nRej };
      seed = FIRST_SEED; reset(); fullRedraw();
      return out;
    },
    runTo: function (sd, t) {
      seed = sd; reset();
      while (!S.done && S.t < t) advance(0.05);
      fullRedraw();
      return { x: S.x, y: S.y, th: S.th * 180 / Math.PI, touches: S.touches, log: S.log.map(function (l) { return l.t; }) };
    }
  };
})();
