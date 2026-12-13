"use strict";
/* Sextant Protocol — in-browser simulation.
   Mirrors the Python core rules at a smaller scale (bearing sights,
   weighted least-squares line-of-position fix, 95% error ellipse,
   dead reckoning between fixes). Not byte-identical to the core;
   numbers here are illustrative, the benchmark is authoritative. */

var WORLD = { w: 100, h: 78 };
var SPEED = 0.55;               // units per tick
var WAYPOINTS = [[20, 20], [80, 25], [75, 58], [30, 60]];
var OUTAGE = { start: 90, end: 280 };   // gps/directory unreachable window
var ELLIPSE_95 = Math.sqrt(5.991);      // 95% region, 2 dof

function mulberry32(seed) {
  var a = seed >>> 0;
  return function () {
    a |= 0; a = (a + 0x6D2B79F5) | 0;
    var t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
function gauss(rng) {           // Box-Muller, seeded via rng
  var u = Math.max(rng(), 1e-12), v = rng();
  return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
}
function landmarksFor(scenario) {
  if (scenario === "collinear") {
    // Near one line along the north edge: poor geometry by design.
    return [[8, 70], [26, 71.5], [44, 69.5], [62, 71], [80, 70], [93, 71.5]]
      .map(function (p, i) { return { name: "L" + (i + 1), x: p[0], y: p[1] }; });
  }
  return [[8, 68], [92, 70], [90, 10], [10, 8], [50, 74], [52, 6]]
    .map(function (p, i) { return { name: "L" + (i + 1), x: p[0], y: p[1] }; });
}
function visibleLandmarks(state) {
  if (state.scenario !== "landmark-loss") return state.landmarks.slice();
  var lost = Math.min(state.landmarks.length - 1,
    Math.floor(Math.max(0, state.tick - 60) / 55));
  return state.landmarks.slice(0, state.landmarks.length - lost);
}

/* Weighted least-squares intersection of lines of position.
   Each sight: bearing from observer toward landmark (deg, 0 = +x, CCW).
   Line of position passes through the landmark along the bearing;
   its normal n gives n . p = n . landmark. Weight ~ 1/(sigma*range)^2.
   Returns null (honest no-fix) for <2 sights or singular geometry. */
function fixFromSights(sights, sigmaDeg) {
  if (sights.length < 2) return null;
  var sigma = Math.max(sigmaDeg, 0.05) * Math.PI / 180;
  var a00 = 0, a01 = 0, a11 = 0, b0 = 0, b1 = 0;
  sights.forEach(function (s) {
    var th = s.bearingDeg * Math.PI / 180;
    var nx = -Math.sin(th), ny = Math.cos(th);
    var range = Math.max(s.range, 1);
    var w = 1 / Math.pow(sigma * range, 2);
    a00 += w * nx * nx; a01 += w * nx * ny; a11 += w * ny * ny;
    var d = nx * s.landmark.x + ny * s.landmark.y;
    b0 += w * nx * d; b1 += w * ny * d;
  });
  var det = a00 * a11 - a01 * a01;
  var trace = a00 + a11;
  if (!isFinite(det) || Math.abs(det) < 1e-12 * trace * trace) return null;
  var x = (a11 * b0 - a01 * b1) / det;
  var y = (a00 * b1 - a01 * b0) / det;
  // Covariance = inverse of the weighted normal matrix.
  var cxx = a11 / det, cxy = -a01 / det, cyy = a00 / det;
  var half = (cxx - cyy) / 2;
  var disc = Math.sqrt(half * half + cxy * cxy);
  var lamMax = Math.max((cxx + cyy) / 2 + disc, 0);
  var lamMin = Math.max((cxx + cyy) / 2 - disc, 0);
  return {
    x: x, y: y, covXx: cxx, covXy: cxy, covYy: cyy,
    ellipseMajor: ELLIPSE_95 * Math.sqrt(lamMax),
    ellipseMinor: ELLIPSE_95 * Math.sqrt(lamMin),
    ellipseAngleDeg: 0.5 * Math.atan2(2 * cxy, cxx - cyy) * 180 / Math.PI,
    nSights: sights.length
  };
}
function takeSights(truePos, landmarks, sigmaDeg, rng) {
  return landmarks.map(function (lm) {
    var dx = lm.x - truePos.x, dy = lm.y - truePos.y;
    return {
      landmark: lm,
      bearingDeg: Math.atan2(dy, dx) * 180 / Math.PI + gauss(rng) * sigmaDeg,
      range: Math.hypot(dx, dy)
    };
  });
}

function newState(policy, scenario) {
  return {
    policy: policy, scenario: scenario, tick: 0,
    rng: mulberry32(20261213),           // same seeded trace per reset
    landmarks: landmarksFor(scenario),
    truth: { x: WAYPOINTS[0][0], y: WAYPOINTS[0][1] }, wp: 1,
    est: { x: WAYPOINTS[0][0], y: WAYPOINTS[0][1] },
    sigma: 0.5, ellipseMajor: 1.2, ellipseMinor: 1.2, ellipseAngleDeg: 0,
    distSinceFix: 0, fixesOk: 0, fixesTried: 0,
    sumSqErr: 0, errNow: 0, lastSights: [], status: "Status: ready",
    trueTrack: [], estTrack: []
  };
}

function step(state, fixInterval, noiseDeg) {
  state.tick += 1;
  // Truth advances toward the next waypoint (caller-side, exact).
  var target = WAYPOINTS[state.wp];
  var dx = target[0] - state.truth.x, dy = target[1] - state.truth.y;
  var dist = Math.hypot(dx, dy);
  if (dist < SPEED) { state.wp = (state.wp + 1) % WAYPOINTS.length; }
  var heading = Math.atan2(dy, dx);
  state.truth.x += Math.cos(heading) * SPEED;
  state.truth.y += Math.sin(heading) * SPEED;

  var inOutage = state.scenario === "outage" &&
    state.tick >= OUTAGE.start && state.tick <= OUTAGE.end;
  var visible = visibleLandmarks(state);
  var gotFix = false, note = "";

  function applyFix(x, y, major, minor, angle, sigma) {
    state.est.x = x; state.est.y = y;
    state.ellipseMajor = major; state.ellipseMinor = minor;
    state.ellipseAngleDeg = angle; state.sigma = sigma;
    state.distSinceFix = 0; gotFix = true;
  }
  function deadReckon() {
    // Estimate advances on noisy heading/speed; uncertainty grows.
    var h = heading + gauss(state.rng) * 2.5 * Math.PI / 180;
    var v = SPEED * (1 + gauss(state.rng) * 0.04);
    state.est.x += Math.cos(h) * v;
    state.est.y += Math.sin(h) * v;
    state.sigma = Math.sqrt(state.sigma * state.sigma +
      Math.pow(0.05 * SPEED, 2) + 0.0004);
    state.ellipseMajor = ELLIPSE_95 * state.sigma;
    state.ellipseMinor = ELLIPSE_95 * state.sigma;
    state.ellipseAngleDeg = 0;
    state.distSinceFix += SPEED;
  }

  if (state.policy === "sextant") {
    if (state.tick % fixInterval === 0) {
      state.fixesTried += 1;
      var sights = takeSights(state.truth, visible, noiseDeg, state.rng);
      state.lastSights = sights;
      var fix = fixFromSights(sights, noiseDeg);
      if (fix) {
        state.fixesOk += 1;
        applyFix(fix.x, fix.y, fix.ellipseMajor, fix.ellipseMinor,
          fix.ellipseAngleDeg, Math.max(fix.ellipseMajor / ELLIPSE_95, 0.05));
        note = "fix from " + fix.nSights + " sights";
      } else {
        note = "no fix (" + visible.length +
          " visible landmark(s), geometry singular or too few sights)";
        deadReckon();
      }
    } else { deadReckon(); note = "dead reckoning between fixes"; }
  } else if (state.policy === "gps") {
    state.lastSights = [];
    if (inOutage) {
      deadReckon();
      note = "GPS outage — dead reckoning, no fix";
    } else {
      state.fixesTried += 1; state.fixesOk += 1;
      applyFix(state.truth.x + gauss(state.rng) * 0.15,
        state.truth.y + gauss(state.rng) * 0.15,
        ELLIPSE_95 * 0.15, ELLIPSE_95 * 0.15, 0, 0.15);
      note = "GPS fix";
    }
  } else { // directory: exact lookup, stale hold when unreachable, no DR
    state.lastSights = [];
    if (inOutage) {
      state.sigma = Math.sqrt(state.sigma * state.sigma +
        Math.pow(SPEED, 2));               // truth walks away from stale fix
      state.ellipseMajor = ELLIPSE_95 * state.sigma;
      state.ellipseMinor = ELLIPSE_95 * state.sigma;
      state.distSinceFix += SPEED;
      note = "directory unreachable — holding stale last-known position, no fix, no dead reckoning";
    } else {
      state.fixesTried += 1; state.fixesOk += 1;
      applyFix(state.truth.x, state.truth.y, 0.25, 0.25, 0, 0.1);
      note = "directory lookup (exact)";
    }
  }

  state.errNow = Math.hypot(state.est.x - state.truth.x,
    state.est.y - state.truth.y);
  state.sumSqErr += state.errNow * state.errNow;
  state.trueTrack.push([state.truth.x, state.truth.y]);
  state.estTrack.push([state.est.x, state.est.y]);
  if (state.trueTrack.length > 2400) {
    state.trueTrack.shift(); state.estTrack.shift();
  }
  state.visibleCount = visible.length;
  state.status = "Status: " + (gotFix ? "fix" :
    (note.indexOf("no fix") >= 0 || note.indexOf("unreachable") >= 0
      ? "no fix" : "dead reckoning")) + " — " + note +
    " (tick " + state.tick + ")";
  return state;
}

/* ---------------- drawing ---------------- */
function draw(ctx, canvas, state) {
  var W = canvas.width, H = canvas.height, pad = 34;
  var sx = (W - 2 * pad) / WORLD.w, sy = (H - 2 * pad) / WORLD.h;
  var s = Math.min(sx, sy);
  function X(x) { return pad + x * s; }
  function Y(y) { return H - pad - y * s; }
  ctx.clearRect(0, 0, W, H);
  ctx.fillStyle = "#eaf2f2"; ctx.fillRect(0, 0, W, H);
  // Grid + axis labels in words/numbers, not colour alone.
  ctx.strokeStyle = "#c3d2d2"; ctx.fillStyle = "#52636c";
  ctx.font = "11px system-ui, sans-serif"; ctx.lineWidth = 1;
  for (var gx = 0; gx <= WORLD.w; gx += 20) {
    ctx.beginPath(); ctx.moveTo(X(gx), Y(0)); ctx.lineTo(X(gx), Y(WORLD.h)); ctx.stroke();
    ctx.fillText(String(gx), X(gx) - 6, H - pad + 16);
  }
  for (var gy = 0; gy <= WORLD.h; gy += 20) {
    ctx.beginPath(); ctx.moveTo(X(0), Y(gy)); ctx.lineTo(X(WORLD.w), Y(gy)); ctx.stroke();
    ctx.fillText(String(gy), 8, Y(gy) + 4);
  }
  ctx.fillText("x (units)", W - 70, H - 8);
  ctx.fillText("y", 8, 16);

  // Sight lines (lines of position) from the last fix moment.
  ctx.strokeStyle = "rgba(138,59,18,0.55)"; ctx.lineWidth = 1;
  state.lastSights.forEach(function (sight) {
    var th = sight.bearingDeg * Math.PI / 180;
    var lx = sight.landmark.x, ly = sight.landmark.y;
    ctx.beginPath();
    ctx.moveTo(X(lx - Math.cos(th) * 130), Y(ly - Math.sin(th) * 130));
    ctx.lineTo(X(lx + Math.cos(th) * 130), Y(ly + Math.sin(th) * 130));
    ctx.stroke();
  });

  // Tracks: solid = true, dashed = estimated (dash, not colour alone).
  function track(points, style, dash) {
    if (points.length < 2) return;
    ctx.strokeStyle = style; ctx.lineWidth = 2; ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(X(points[0][0]), Y(points[0][1]));
    points.forEach(function (p) { ctx.lineTo(X(p[0]), Y(p[1])); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  track(state.trueTrack, "#14586e", []);
  track(state.estTrack, "#b03a2e", [6, 4]);

  // Error ellipse around the estimate.
  ctx.strokeStyle = "#b03a2e"; ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.ellipse(X(state.est.x), Y(state.est.y),
    Math.max(state.ellipseMajor * s, 2), Math.max(state.ellipseMinor * s, 2),
    -state.ellipseAngleDeg * Math.PI / 180, 0, 2 * Math.PI);
  ctx.stroke();

  // Landmarks: filled triangle = visible, hollow = lost.
  var visibleNames = {};
  visibleLandmarks(state).forEach(function (lm) { visibleNames[lm.name] = true; });
  state.landmarks.forEach(function (lm) {
    var cx = X(lm.x), cy = Y(lm.y);
    ctx.beginPath();
    ctx.moveTo(cx, cy - 8); ctx.lineTo(cx - 7, cy + 6); ctx.lineTo(cx + 7, cy + 6);
    ctx.closePath();
    if (visibleNames[lm.name]) { ctx.fillStyle = "#17242b"; ctx.fill(); }
    else { ctx.strokeStyle = "#17242b"; ctx.stroke(); }
    ctx.fillStyle = "#17242b";
    ctx.fillText(lm.name + (visibleNames[lm.name] ? "" : " (lost)"), cx + 9, cy + 4);
  });

  // Vessel markers with word labels.
  ctx.fillStyle = "#14586e";
  ctx.beginPath(); ctx.arc(X(state.truth.x), Y(state.truth.y), 5, 0, 2 * Math.PI); ctx.fill();
  ctx.fillText("true", X(state.truth.x) + 8, Y(state.truth.y) - 6);
  ctx.strokeStyle = "#b03a2e"; ctx.lineWidth = 2;
  var ex = X(state.est.x), ey = Y(state.est.y);
  ctx.beginPath();
  ctx.moveTo(ex - 6, ey - 6); ctx.lineTo(ex + 6, ey + 6);
  ctx.moveTo(ex + 6, ey - 6); ctx.lineTo(ex - 6, ey + 6); ctx.stroke();
  ctx.fillStyle = "#b03a2e"; ctx.fillText("est", ex + 8, ey + 12);
}

/* ---------------- page wiring ---------------- */
function init() {
  var canvas = document.getElementById("chart");
  var ctx = canvas.getContext("2d");
  var reduced = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  var playing = !reduced;
  var state;

  function policy() {
    return document.querySelector("input[name=policy]:checked").value;
  }
  function scenario() { return document.getElementById("scenario").value; }
  function fixInterval() {
    return parseInt(document.getElementById("fixInterval").value, 10);
  }
  function noise() { return parseFloat(document.getElementById("noise").value); }

  function render() {
    draw(ctx, canvas, state);
    document.getElementById("status").textContent = state.status;
    document.getElementById("cTick").textContent = String(state.tick);
    var rms = state.tick ? Math.sqrt(state.sumSqErr / state.tick) : 0;
    document.getElementById("cRms").textContent = rms.toFixed(2) + " units";
    document.getElementById("cErr").textContent =
      state.errNow.toFixed(2) + " units";
    document.getElementById("cFixes").textContent =
      state.fixesOk + " succeeded of " + state.fixesTried + " attempted";
    document.getElementById("cEllipse").textContent =
      "95% ellipse major " + state.ellipseMajor.toFixed(2) +
      " units, minor " + state.ellipseMinor.toFixed(2) + " units";
    document.getElementById("cSigma").textContent =
      state.sigma.toFixed(2) + " units";
    document.getElementById("cDist").textContent =
      state.distSinceFix.toFixed(1) + " units";
    document.getElementById("cVisible").textContent =
      String(state.visibleCount == null
        ? visibleLandmarks(state).length : state.visibleCount) +
      " of " + state.landmarks.length;
    document.getElementById("playBtn").textContent = playing ? "Pause" : "Play";
  }
  function reset() {
    state = newState(policy(), scenario());
    state.status = "Status: ready — " + policy() + " policy, " +
      scenario() + " scenario" +
      (reduced ? " (reduced motion: paused, use Step)" : "");
    render();
  }
  function tickOnce() { step(state, fixInterval(), noise()); render(); }

  document.getElementById("playBtn").addEventListener("click", function () {
    playing = !playing; render();
  });
  document.getElementById("stepBtn").addEventListener("click", function () {
    playing = false; tickOnce();
  });
  document.getElementById("resetBtn").addEventListener("click", reset);
  document.querySelectorAll("input[name=policy]").forEach(function (el) {
    el.addEventListener("change", reset);
  });
  document.getElementById("scenario").addEventListener("change", reset);
  ["fixInterval", "noise"].forEach(function (id) {
    document.getElementById(id).addEventListener("input", function (e) {
      document.getElementById(id + "Out").textContent = e.target.value;
    });
  });
  document.addEventListener("keydown", function (e) {
    var tag = (e.target && e.target.tagName) || "";
    if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA") return;
    var k = e.key.toLowerCase();
    if (k === "p") { playing = !playing; render(); }
    else if (k === "s") { playing = false; tickOnce(); }
    else if (k === "r") { reset(); }
    else if (k === "1" || k === "2" || k === "3") {
      var vals = ["sextant", "gps", "directory"];
      document.querySelector(
        "input[name=policy][value=" + vals[Number(k) - 1] + "]").checked = true;
      reset();
    }
  });

  reset();
  document.getElementById("loading").classList.add("hidden");
  document.getElementById("app").classList.remove("hidden");

  var last = 0;
  function frame(ts) {
    if (playing && ts - last >= 90) { last = ts; tickOnce(); }
    window.requestAnimationFrame(frame);
  }
  window.requestAnimationFrame(frame);
}
if (typeof document !== "undefined") {
  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else { init(); }
}
