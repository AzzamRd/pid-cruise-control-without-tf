/**
 * Black-Box PID Cruise Control Simulator (1500 RPM)
 * Proyek UAS Sistem Pengaturan I (FIE 308) — Kelompok Topik 3
 * Program Studi S1 Fisika, FST Universitas Airlangga
 *
 * Arsitektur:
 *   1. Hidden Black-Box Plant (dinamika non-linear, dead time 0.20s, actuator lag 0.25s,
 *      tanjakan, beban, gesekan, & noise encoder) — terpisah dari PID.
 *   2. Model-Free Discrete PID Controller (Ts = 0.02 s) — 100% tanpa G(s).
 */

(() => {
  'use strict';

  const DT = 0.02;            // Sampling period 20 ms (50 Hz)
  const DEAD_TIME_STEPS = 10; // 0.20 s dead time
  const WINDOW_SEC = 24.0;    // Rolling chart window (seconds)
  const MAX_POINTS = Math.ceil(WINDOW_SEC / DT);

  // --- Hidden Black-Box Plant State ---
  const plant = {
    rpm: 0.0,
    actuator: 0.0,
    delayBuf: new Array(DEAD_TIME_STEPS).fill(0.0),
    wheelAngle: 0.0,
    roadOffset: 0.0,
  };

  // --- Model-Free PID Controller State ---
  const ctrl = {
    setpoint: 1500.0,
    kp: 0.20,
    ki: 0.15,
    kd: 0.06,
    pidActive: true,
    antiWindup: true,
    encoderNoise: true,
    manualThrottle: 50.0,
    integral: 0.0,
    prevYf: null,
    lastP: 0.0,
    lastI: 0.0,
    lastD: 0.0,
    lastU: 0.0,
    lastMeasRpm: 0.0,
  };

  // --- External Disturbance State ---
  const dist = {
    slopeDeg: 0.0,
    loadMult: 1.0,
    frictionMult: 1.0,
    autoProfile: false,
    autoStartTime: 0.0,
  };

  // --- Simulation Runtime ---
  let simTime = 0.0;
  let isRunning = true;
  let lastFrameMs = 0;
  let accumulator = 0.0;
  const history = []; // { t, rpm, sp, u, iTerm, slope }

  // --- DOM Bindings ---
  const el = (id) => document.getElementById(id);

  const sliderSp = el('slider-sp');
  const sliderKp = el('slider-kp');
  const sliderKi = el('slider-ki');
  const sliderKd = el('slider-kd');
  const sliderManualU = el('slider-manual-u');
  const manualThrottleBox = el('manual-throttle-box');

  const sliderSlope = el('slider-slope');
  const sliderLoad = el('slider-load');
  const sliderFriction = el('slider-friction');

  const chkPidActive = el('chk-pid-active');
  const chkAntiWindup = el('chk-anti-windup');
  const chkNoise = el('chk-noise');

  const valSp = el('val-sp');
  const valKp = el('val-kp');
  const valKi = el('val-ki');
  const valKd = el('val-kd');
  const valManualU = el('val-manual-u');
  const valSlope = el('val-slope');
  const valLoad = el('val-load');
  const valFriction = el('val-friction');

  const statusMode = el('status-mode');
  const liveRpm = el('live-rpm');
  const liveErr = el('live-err');
  const liveP = el('live-p');
  const liveI = el('live-i');
  const liveD = el('live-d');
  const liveU = el('live-u');

  const hudTime = el('hud-time');
  const hudProfileLabel = el('hud-profile-label');
  const hudSatBadge = el('hud-sat-badge');

  const btnPlayPause = el('btn-play-pause');
  const btnRestart = el('btn-restart');
  const btnAutoProfile = el('btn-auto-profile');

  const vehicleCanvas = el('vehicle-canvas');
  const ctxVeh = vehicleCanvas.getContext('2d');
  const chartRpmCanvas = el('chart-rpm');
  const ctxRpm = chartRpmCanvas.getContext('2d');
  const chartUCanvas = el('chart-u');
  const ctxU = chartUCanvas.getContext('2d');

  // --- Simple Gaussian Noise (Box-Muller) ---
  function randn() {
    let u = 0;
    let v = 0;
    while (u === 0) u = Math.random();
    while (v === 0) v = Math.random();
    return Math.sqrt(-2.0 * Math.log(u)) * Math.cos(2.0 * Math.PI * v);
  }

  // --- Auto Road Profile (Matches Skenario 4: 45s) ---
  function applyAutoProfile() {
    if (!dist.autoProfile) return;
    const elapsed = simTime - dist.autoStartTime;
    let label = 'Auto: Jalan Datar (0°)';

    if (elapsed < 10.0) {
      dist.slopeDeg = 0; dist.loadMult = 1.0; dist.frictionMult = 1.0;
      label = 'Auto (0–10s): Start Jalan Datar (0°)';
    } else if (elapsed < 20.0) {
      dist.slopeDeg = 8; dist.loadMult = 1.0; dist.frictionMult = 1.0;
      label = 'Auto (10–20s): Tanjakan Sedang (+8°)';
    } else if (elapsed < 30.0) {
      dist.slopeDeg = 5; dist.loadMult = 1.4; dist.frictionMult = 1.5;
      label = 'Auto (20–30s): Beban +40% & Gesekan +50%';
    } else if (elapsed < 38.0) {
      dist.slopeDeg = -6; dist.loadMult = 1.0; dist.frictionMult = 1.0;
      label = 'Auto (30–38s): Turunan Jalan (-6°)';
    } else if (elapsed < 45.0) {
      dist.slopeDeg = 0; dist.loadMult = 1.0; dist.frictionMult = 1.0;
      label = 'Auto (38–45s): Kembali Datar (0°)';
    } else {
      dist.autoProfile = false;
      btnAutoProfile.classList.remove('running');
      btnAutoProfile.textContent = '🛣️ Jalankan Profil Jalan Otomatis (45s)';
      label = 'Selesai Profil Otomatis (Datar 0°)';
    }

    syncDisturbanceSliders();
    hudProfileLabel.textContent = label;
  }

  // --- One Fixed Simulation Step (DT = 0.02s) ---
  function stepSimulation() {
    applyAutoProfile();

    // 1. Sensor Rotary Encoder reading (with optional lightweight noise)
    const measRpm = Math.max(0.0, plant.rpm + (ctrl.encoderNoise ? randn() * 3.0 : 0.0));
    ctrl.lastMeasRpm = measRpm;

    // 2. Compute Control Signal u(t) (Model-Free PID or Manual Open-Loop)
    let uCmd = ctrl.manualThrottle;
    if (ctrl.pidActive) {
      const err = ctrl.setpoint - measRpm;
      const pTerm = ctrl.kp * err;

      let dTerm = 0.0;
      if (ctrl.prevYf === null) {
        ctrl.prevYf = measRpm;
      } else {
        const alpha = 0.25;
        const yf = alpha * measRpm + (1.0 - alpha) * ctrl.prevYf;
        dTerm = -ctrl.kd * (yf - ctrl.prevYf) / DT;
        ctrl.prevYf = yf;
      }

      const candI = ctrl.integral + ctrl.ki * err * DT;
      const uUnsat = pTerm + candI + dTerm;
      if (ctrl.antiWindup) {
        const satHigh = uUnsat > 100.0 && err > 0.0;
        const satLow = uUnsat < 0.0 && err < 0.0;
        if (!satHigh && !satLow) {
          ctrl.integral = candI;
        }
      } else {
        ctrl.integral = candI;
      }

      ctrl.lastP = pTerm;
      ctrl.lastI = ctrl.integral;
      ctrl.lastD = dTerm;
      uCmd = Math.max(0.0, Math.min(100.0, pTerm + ctrl.integral + dTerm));
    } else {
      ctrl.lastP = 0.0;
      ctrl.lastI = 0.0;
      ctrl.lastD = 0.0;
      ctrl.integral = 0.0;
      ctrl.prevYf = measRpm;
      uCmd = Math.max(0.0, Math.min(100.0, ctrl.manualThrottle));
    }
    ctrl.lastU = uCmd;

    // 3. Step Hidden Black-Box Plant Physics
    plant.delayBuf.push(uCmd);
    const uDelayed = plant.delayBuf.shift();
    const tauAct = 0.25;
    plant.actuator += (DT / tauAct) * (uDelayed - plant.actuator);

    const drive = 36.0 * plant.actuator;
    const viscousDrag = 0.85 * dist.frictionMult * plant.rpm;
    const aeroDrag = 0.000233333 * plant.rpm * plant.rpm;
    const gradeLoad = 4200.0 * dist.loadMult * Math.sin((dist.slopeDeg * Math.PI) / 180.0);
    const jEff = 2.0 * dist.loadMult;

    const drpmDt = (drive - viscousDrag - aeroDrag - gradeLoad) / jEff;
    plant.rpm = Math.max(0.0, plant.rpm + drpmDt * DT);

    // Visual animation kinematics
    const omegaRad = (plant.rpm * 2.0 * Math.PI) / 60.0;
    plant.wheelAngle += omegaRad * DT * 0.14;
    plant.roadOffset = (plant.roadOffset + plant.rpm * DT * 0.11) % 60;

    simTime += DT;

    history.push({
      t: simTime,
      rpm: plant.rpm,
      sp: ctrl.setpoint,
      u: uCmd,
      iTerm: ctrl.lastI,
      slope: dist.slopeDeg,
    });
    if (history.length > MAX_POINTS) {
      history.shift();
    }
  }

  // --- Update Numeric Readouts ---
  function updateReadouts() {
    const err = ctrl.setpoint - ctrl.lastMeasRpm;
    liveRpm.textContent = `${plant.rpm.toFixed(0)} RPM`;
    liveErr.textContent = `${err >= 0 ? '+' : ''}${err.toFixed(0)} RPM`;
    liveP.textContent = `${ctrl.lastP.toFixed(1)} %`;
    liveI.textContent = `${ctrl.lastI.toFixed(1)} %`;
    liveD.textContent = `${ctrl.lastD.toFixed(1)} %`;
    const pwm8 = Math.round((ctrl.lastU / 100.0) * 255);
    liveU.textContent = `${ctrl.lastU.toFixed(1)} % (PWM ${pwm8})`;

    hudTime.textContent = simTime.toFixed(1);
    hudSatBadge.hidden = ctrl.lastU < 99.5;

    if (!dist.autoProfile) {
      const slopeDesc = dist.slopeDeg > 0
        ? `Tanjakan +${dist.slopeDeg}°`
        : dist.slopeDeg < 0
          ? `Turunan ${dist.slopeDeg}°`
          : 'Jalan Datar (0°)';
      hudProfileLabel.textContent = `${slopeDesc} | Beban ${dist.loadMult.toFixed(1)}x | Gesekan ${dist.frictionMult.toFixed(1)}x`;
    }
  }

  // --- Render Vehicle, Tilted Road, & Analog Tachometer ---
  function drawVehicleScene() {
    const w = vehicleCanvas.width;
    const h = vehicleCanvas.height;
    ctxVeh.clearRect(0, 0, w, h);

    // Subtle grid
    ctxVeh.strokeStyle = 'rgba(255,255,255,0.03)';
    ctxVeh.lineWidth = 1;
    for (let x = 0; x < w; x += 36) {
      ctxVeh.beginPath(); ctxVeh.moveTo(x, 0); ctxVeh.lineTo(x, h); ctxVeh.stroke();
    }

    // Left zone: Tilted road & vehicle animation
    const roadCenterX = 330;
    const roadCenterY = 175;
    const visualTilt = -(dist.slopeDeg * 0.65) * (Math.PI / 180.0);

    ctxVeh.save();
    ctxVeh.translate(roadCenterX, roadCenterY);
    ctxVeh.rotate(visualTilt);

    // Road surface
    ctxVeh.fillStyle = '#0f172a';
    ctxVeh.fillRect(-380, 0, 760, 120);
    ctxVeh.strokeStyle = dist.slopeDeg > 10 ? '#f43f5e' : dist.slopeDeg > 0 ? '#f59e0b' : '#22d3ee';
    ctxVeh.lineWidth = 3;
    ctxVeh.beginPath(); ctxVeh.moveTo(-380, 0); ctxVeh.lineTo(380, 0); ctxVeh.stroke();

    // Moving asphalt dashes
    ctxVeh.strokeStyle = 'rgba(148, 163, 184, 0.35)';
    ctxVeh.lineWidth = 2;
    for (let dx = -360 - plant.roadOffset; dx < 380; dx += 60) {
      ctxVeh.beginPath(); ctxVeh.moveTo(dx, 14); ctxVeh.lineTo(dx + 28, 14); ctxVeh.stroke();
    }

    // Car body
    const carY = -18;
    const bodyGrad = ctxVeh.createLinearGradient(-95, carY - 52, 95, carY);
    bodyGrad.addColorStop(0, '#38bdf8');
    bodyGrad.addColorStop(1, '#1d4ed8');
    ctxVeh.fillStyle = bodyGrad;
    ctxVeh.strokeStyle = '#7dd3fc';
    ctxVeh.lineWidth = 2;

    // Lower chassis
    ctxVeh.beginPath();
    ctxVeh.roundRect(-95, carY - 30, 190, 30, 8);
    ctxVeh.fill();
    ctxVeh.stroke();

    // Cabin
    ctxVeh.fillStyle = 'rgba(30, 58, 138, 0.9)';
    ctxVeh.beginPath();
    ctxVeh.moveTo(-58, carY - 30);
    ctxVeh.lineTo(-34, carY - 62);
    ctxVeh.lineTo(36, carY - 62);
    ctxVeh.lineTo(64, carY - 30);
    ctxVeh.closePath();
    ctxVeh.fill();
    ctxVeh.stroke();

    // Extra cargo indicator if loadMult > 1.05
    if (dist.loadMult > 1.05) {
      const boxH = 14 + (dist.loadMult - 1.0) * 18;
      ctxVeh.fillStyle = '#f59e0b';
      ctxVeh.strokeStyle = '#fde68a';
      ctxVeh.fillRect(-30, carY - 62 - boxH, 54, boxH);
      ctxVeh.strokeRect(-30, carY - 62 - boxH, 54, boxH);
      ctxVeh.fillStyle = '#0f172a';
      ctxVeh.font = 'bold 10px sans-serif';
      ctxVeh.textAlign = 'center';
      ctxVeh.fillText(`${dist.loadMult.toFixed(1)}x`, -3, carY - 66);
    }

    // Exhaust / Drive flame proportional to throttle
    if (ctrl.lastU > 5) {
      const fLen = 8 + ctrl.lastU * 0.45;
      ctxVeh.fillStyle = ctrl.lastU > 90 ? 'rgba(244,63,94,0.85)' : 'rgba(245,158,11,0.75)';
      ctxVeh.beginPath();
      ctxVeh.moveTo(-96, carY - 12);
      ctxVeh.lineTo(-96 - fLen, carY - 8);
      ctxVeh.lineTo(-96, carY - 4);
      ctxVeh.closePath();
      ctxVeh.fill();
    }

    // Spinning Wheels (with Rotary Encoder visual indicator)
    drawWheel(ctxVeh, -56, -16, 16, plant.wheelAngle);
    drawWheel(ctxVeh, 56, -16, 16, plant.wheelAngle);

    ctxVeh.restore();

    // Right zone: Analog Tachometer Gauge (0 - 2500 RPM) + Throttle Bar
    drawTachometer(ctxVeh, 735, 138, 86, plant.rpm, ctrl.setpoint);
    drawThrottleBar(ctxVeh, 855, 52, 26, 168, ctrl.lastU);
  }

  function drawWheel(ctx, x, y, r, angle) {
    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(angle);
    ctx.fillStyle = '#0f172a';
    ctx.strokeStyle = '#94a3b8';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.arc(0, 0, r, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    // Encoder spokes
    ctx.strokeStyle = '#22d3ee';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-r + 3, 0); ctx.lineTo(r - 3, 0);
    ctx.moveTo(0, -r + 3); ctx.lineTo(0, r - 3);
    ctx.stroke();
    ctx.restore();
  }

  function drawTachometer(ctx, cx, cy, r, rpm, setpoint) {
    const startA = 0.75 * Math.PI;
    const endA = 2.25 * Math.PI;
    const maxRpm = 2500.0;

    // Outer dial
    ctx.fillStyle = 'rgba(15, 23, 42, 0.92)';
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.3)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(cx, cy, r, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    // Arc track
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.2)';
    ctx.lineWidth = 8;
    ctx.beginPath();
    ctx.arc(cx, cy, r - 12, startA, endA);
    ctx.stroke();

    // Target +-2% zone arc
    const spLowA = startA + ((setpoint * 0.98) / maxRpm) * (endA - startA);
    const spHighA = startA + ((setpoint * 1.02) / maxRpm) * (endA - startA);
    ctx.strokeStyle = '#10b981';
    ctx.lineWidth = 10;
    ctx.beginPath();
    ctx.arc(cx, cy, r - 12, spLowA, spHighA);
    ctx.stroke();

    // Ticks
    ctx.font = '10px monospace';
    ctx.fillStyle = '#94a3b8';
    ctx.textAlign = 'center';
    for (let val = 0; val <= maxRpm; val += 500) {
      const a = startA + (val / maxRpm) * (endA - startA);
      const tx = cx + Math.cos(a) * (r - 27);
      const ty = cy + Math.sin(a) * (r - 27) + 3;
      ctx.fillText(`${val}`, tx, ty);
    }

    // Needle
    const clampedRpm = Math.min(maxRpm, Math.max(0, rpm));
    const needleA = startA + (clampedRpm / maxRpm) * (endA - startA);
    ctx.strokeStyle = '#22d3ee';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(needleA) * (r - 18), cy + Math.sin(needleA) * (r - 18));
    ctx.stroke();

    ctx.fillStyle = '#f8fafc';
    ctx.beginPath();
    ctx.arc(cx, cy, 5, 0, Math.PI * 2);
    ctx.fill();

    // Center digital readout
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 16px monospace';
    ctx.fillText(`${rpm.toFixed(0)}`, cx, cy + 36);
    ctx.fillStyle = '#94a3b8';
    ctx.font = '10px sans-serif';
    ctx.fillText('RPM (Encoder)', cx, cy + 50);
  }

  function drawThrottleBar(ctx, x, y, w, h, uPct) {
    ctx.fillStyle = '#0f172a';
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
    ctx.lineWidth = 1.5;
    ctx.fillRect(x, y, w, h);
    ctx.strokeRect(x, y, w, h);

    const fillH = (Math.max(0, Math.min(100, uPct)) / 100.0) * h;
    ctx.fillStyle = uPct > 95 ? '#f43f5e' : '#3b82f6';
    ctx.fillRect(x + 2, y + h - fillH + 2, w - 4, Math.max(0, fillH - 4));

    ctx.fillStyle = '#e2e8f0';
    ctx.font = 'bold 10px monospace';
    ctx.textAlign = 'center';
    ctx.fillText(`${uPct.toFixed(0)}%`, x + w / 2, y - 8);
    ctx.fillStyle = '#94a3b8';
    ctx.font = '9px sans-serif';
    ctx.fillText('GAS', x + w / 2, y + h + 14);
  }

  // --- Render Dual Real-Time Charts ---
  function drawCharts() {
    drawRpmChart();
    drawThrottleChart();
  }

  function drawRpmChart() {
    const w = chartRpmCanvas.width;
    const h = chartRpmCanvas.height;
    ctxRpm.clearRect(0, 0, w, h);

    const padL = 54, padR = 16, padT = 14, padB = 22;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    const yMax = 2500.0;

    const tEnd = Math.max(WINDOW_SEC, simTime);
    const tStart = tEnd - WINDOW_SEC;
    const toX = (t) => padL + ((t - tStart) / WINDOW_SEC) * plotW;
    const toY = (v) => padT + plotH - (Math.min(yMax, Math.max(0, v)) / yMax) * plotH;

    // Grid
    ctxRpm.strokeStyle = 'rgba(255,255,255,0.06)';
    ctxRpm.lineWidth = 1;
    ctxRpm.font = '10px monospace';
    ctxRpm.fillStyle = '#94a3b8';
    ctxRpm.textAlign = 'right';
    for (let v = 0; v <= yMax; v += 500) {
      const py = toY(v);
      ctxRpm.beginPath(); ctxRpm.moveTo(padL, py); ctxRpm.lineTo(padL + plotW, py); ctxRpm.stroke();
      ctxRpm.fillText(`${v}`, padL - 6, py + 3);
    }

    // Tolerance band (+-2% around setpoint)
    const yUp = toY(ctrl.setpoint * 1.02);
    const yLo = toY(ctrl.setpoint * 0.98);
    ctxRpm.fillStyle = 'rgba(16, 185, 129, 0.14)';
    ctxRpm.fillRect(padL, yUp, plotW, yLo - yUp);

    // Target Set Point line
    ctxRpm.strokeStyle = 'rgba(255,255,255,0.65)';
    ctxRpm.setLineDash([5, 4]);
    ctxRpm.lineWidth = 1.3;
    ctxRpm.beginPath();
    ctxRpm.moveTo(padL, toY(ctrl.setpoint));
    ctxRpm.lineTo(padL + plotW, toY(ctrl.setpoint));
    ctxRpm.stroke();
    ctxRpm.setLineDash([]);

    // Slope shading from history
    for (let i = 1; i < history.length; i += 4) {
      const pt = history[i];
      if (pt.slope > 0.5) {
        ctxRpm.fillStyle = pt.slope > 15 ? 'rgba(244,63,94,0.16)' : 'rgba(245,158,11,0.10)';
        const x1 = toX(history[i - 1].t);
        const x2 = toX(pt.t) + 2;
        ctxRpm.fillRect(x1, padT, x2 - x1, plotH);
      } else if (pt.slope < -0.5) {
        ctxRpm.fillStyle = 'rgba(59,130,246,0.10)';
        const x1 = toX(history[i - 1].t);
        const x2 = toX(pt.t) + 2;
        ctxRpm.fillRect(x1, padT, x2 - x1, plotH);
      }
    }

    // RPM curve
    if (history.length > 1) {
      ctxRpm.strokeStyle = '#22d3ee';
      ctxRpm.lineWidth = 2.4;
      ctxRpm.beginPath();
      for (let i = 0; i < history.length; i++) {
        const px = toX(history[i].t);
        const py = toY(history[i].rpm);
        if (i === 0) ctxRpm.moveTo(px, py);
        else ctxRpm.lineTo(px, py);
      }
      ctxRpm.stroke();
    }

    ctxRpm.textAlign = 'left';
    ctxRpm.fillStyle = '#94a3b8';
    ctxRpm.fillText('RPM', 8, 16);
  }

  function drawThrottleChart() {
    const w = chartUCanvas.width;
    const h = chartUCanvas.height;
    ctxU.clearRect(0, 0, w, h);

    const padL = 54, padR = 16, padT = 10, padB = 22;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;
    const tEnd = Math.max(WINDOW_SEC, simTime);
    const tStart = tEnd - WINDOW_SEC;

    const toX = (t) => padL + ((t - tStart) / WINDOW_SEC) * plotW;
    const toY = (v) => padT + plotH - (Math.min(100, Math.max(0, v)) / 100.0) * plotH;

    ctxU.strokeStyle = 'rgba(255,255,255,0.06)';
    ctxU.lineWidth = 1;
    ctxU.font = '10px monospace';
    ctxU.fillStyle = '#94a3b8';
    ctxU.textAlign = 'right';
    for (const v of [0, 50, 100]) {
      const py = toY(v);
      ctxU.beginPath(); ctxU.moveTo(padL, py); ctxU.lineTo(padL + plotW, py); ctxU.stroke();
      ctxU.fillText(`${v}%`, padL - 6, py + 3);
    }

    if (history.length > 1) {
      // Integral contribution curve
      ctxU.strokeStyle = '#f59e0b';
      ctxU.setLineDash([4, 3]);
      ctxU.lineWidth = 1.7;
      ctxU.beginPath();
      for (let i = 0; i < history.length; i++) {
        const px = toX(history[i].t);
        const py = toY(history[i].iTerm);
        if (i === 0) ctxU.moveTo(px, py);
        else ctxU.lineTo(px, py);
      }
      ctxU.stroke();
      ctxU.setLineDash([]);

      // Total Throttle curve
      ctxU.strokeStyle = '#3b82f6';
      ctxU.lineWidth = 2.1;
      ctxU.beginPath();
      for (let i = 0; i < history.length; i++) {
        const px = toX(history[i].t);
        const py = toY(history[i].u);
        if (i === 0) ctxU.moveTo(px, py);
        else ctxU.lineTo(px, py);
      }
      ctxU.stroke();
    }

    ctxU.textAlign = 'center';
    ctxU.fillStyle = '#94a3b8';
    ctxU.fillText(`Jendela Waktu Real-Time (${tStart.toFixed(0)}s – ${tEnd.toFixed(0)}s)`, padL + plotW / 2, h - 5);
  }

  // --- Animation Loop ---
  function animate(nowMs) {
    if (!lastFrameMs) lastFrameMs = nowMs;
    const elapsedSec = Math.min(0.08, (nowMs - lastFrameMs) / 1000.0);
    lastFrameMs = nowMs;

    if (isRunning) {
      accumulator += elapsedSec;
      while (accumulator >= DT) {
        stepSimulation();
        accumulator -= DT;
      }
    }

    updateReadouts();
    drawVehicleScene();
    drawCharts();
    requestAnimationFrame(animate);
  }

  // --- Helpers & Presets ---
  function resetSimulationState() {
    simTime = 0.0;
    accumulator = 0.0;
    history.length = 0;
    plant.rpm = 0.0;
    plant.actuator = 0.0;
    plant.delayBuf.fill(0.0);
    ctrl.integral = 0.0;
    ctrl.prevYf = null;
    ctrl.lastP = 0.0;
    ctrl.lastI = 0.0;
    ctrl.lastD = 0.0;
    ctrl.lastU = 0.0;
  }

  function syncPidSliders() {
    sliderSp.value = ctrl.setpoint; valSp.textContent = ctrl.setpoint.toFixed(0);
    sliderKp.value = ctrl.kp;       valKp.textContent = ctrl.kp.toFixed(3);
    sliderKi.value = ctrl.ki;       valKi.textContent = ctrl.ki.toFixed(3);
    sliderKd.value = ctrl.kd;       valKd.textContent = ctrl.kd.toFixed(3);
    sliderManualU.value = ctrl.manualThrottle; valManualU.textContent = ctrl.manualThrottle.toFixed(0);
    chkPidActive.checked = ctrl.pidActive;
    chkAntiWindup.checked = ctrl.antiWindup;
    chkNoise.checked = ctrl.encoderNoise;
    manualThrottleBox.hidden = ctrl.pidActive;
    statusMode.textContent = ctrl.pidActive ? 'CLOSED-LOOP PID' : 'OPEN-LOOP MANUAL';
    statusMode.classList.toggle('openloop', !ctrl.pidActive);
  }

  function syncDisturbanceSliders() {
    sliderSlope.value = dist.slopeDeg;       valSlope.textContent = dist.slopeDeg.toFixed(0);
    sliderLoad.value = dist.loadMult;        valLoad.textContent = dist.loadMult.toFixed(1);
    sliderFriction.value = dist.frictionMult; valFriction.textContent = dist.frictionMult.toFixed(1);
  }

  function setActivePreset(btnId) {
    document.querySelectorAll('.preset-btn').forEach((b) => b.classList.remove('active'));
    const target = el(btnId);
    if (target) target.classList.add('active');
  }

  function applyPreset({ btnId, pidActive, kp, ki, kd, manualU = 50, antiWindup = true, noise = true, restart = true }) {
    setActivePreset(btnId);
    ctrl.pidActive = pidActive;
    ctrl.kp = kp;
    ctrl.ki = ki;
    ctrl.kd = kd;
    ctrl.manualThrottle = manualU;
    ctrl.antiWindup = antiWindup;
    ctrl.encoderNoise = noise;
    syncPidSliders();
    if (restart) resetSimulationState();
  }

  // --- Accessible Tabs (with keyboard + beforematch support) ---
  function setupTabs() {
    const tablist = document.querySelector('[role="tablist"]');
    const tabs = Array.from(tablist.querySelectorAll('[role="tab"]'));
    const panels = tabs.map((tab) => document.querySelector(`[role="tabpanel"][aria-labelledby="${tab.id}"]`));

    function selectTab(index, focusTab = false) {
      tabs.forEach((tab, i) => {
        const active = i === index;
        tab.setAttribute('aria-selected', String(active));
        tab.tabIndex = active ? 0 : -1;
        if (active) {
          panels[i].removeAttribute('hidden');
          panels[i].tabIndex = 0;
        } else {
          panels[i].setAttribute('hidden', 'until-found');
          panels[i].removeAttribute('tabindex');
        }
      });
      if (focusTab) tabs[index].focus();
    }

    tabs.forEach((tab, i) => {
      tab.tabIndex = i === 0 ? 0 : -1;
      tab.addEventListener('click', () => selectTab(i, false));
      tab.addEventListener('keydown', (e) => {
        if (e.key === 'ArrowRight') { e.preventDefault(); selectTab((i + 1) % tabs.length, true); }
        else if (e.key === 'ArrowLeft') { e.preventDefault(); selectTab((i - 1 + tabs.length) % tabs.length, true); }
        else if (e.key === 'Home') { e.preventDefault(); selectTab(0, true); }
        else if (e.key === 'End') { e.preventDefault(); selectTab(tabs.length - 1, true); }
      });
      panels[i].addEventListener('beforematch', () => selectTab(i, false));
    });
  }

  // --- Event Listeners ---
  function setupEvents() {
    sliderSp.addEventListener('input', () => { ctrl.setpoint = parseFloat(sliderSp.value); syncPidSliders(); });
    sliderKp.addEventListener('input', () => { ctrl.kp = parseFloat(sliderKp.value); syncPidSliders(); });
    sliderKi.addEventListener('input', () => { ctrl.ki = parseFloat(sliderKi.value); syncPidSliders(); });
    sliderKd.addEventListener('input', () => { ctrl.kd = parseFloat(sliderKd.value); syncPidSliders(); });
    sliderManualU.addEventListener('input', () => { ctrl.manualThrottle = parseFloat(sliderManualU.value); syncPidSliders(); });

    chkPidActive.addEventListener('change', () => { ctrl.pidActive = chkPidActive.checked; syncPidSliders(); });
    chkAntiWindup.addEventListener('change', () => { ctrl.antiWindup = chkAntiWindup.checked; });
    chkNoise.addEventListener('change', () => { ctrl.encoderNoise = chkNoise.checked; });

    const cancelAuto = () => {
      if (dist.autoProfile) {
        dist.autoProfile = false;
        btnAutoProfile.classList.remove('running');
        btnAutoProfile.textContent = '🛣️ Jalankan Profil Jalan Otomatis (45s)';
      }
    };

    sliderSlope.addEventListener('input', () => { cancelAuto(); dist.slopeDeg = parseFloat(sliderSlope.value); syncDisturbanceSliders(); });
    sliderLoad.addEventListener('input', () => { cancelAuto(); dist.loadMult = parseFloat(sliderLoad.value); syncDisturbanceSliders(); });
    sliderFriction.addEventListener('input', () => { cancelAuto(); dist.frictionMult = parseFloat(sliderFriction.value); syncDisturbanceSliders(); });

    el('btn-clear-dist').addEventListener('click', () => {
      cancelAuto();
      dist.slopeDeg = 0; dist.loadMult = 1.0; dist.frictionMult = 1.0;
      syncDisturbanceSliders();
    });

    el('btn-hill-8').addEventListener('click', () => { cancelAuto(); dist.slopeDeg = 8; syncDisturbanceSliders(); });
    el('btn-hill-32').addEventListener('click', () => { cancelAuto(); dist.slopeDeg = 32; dist.loadMult = 1.2; syncDisturbanceSliders(); });
    el('btn-downhill').addEventListener('click', () => { cancelAuto(); dist.slopeDeg = -6; syncDisturbanceSliders(); });
    el('btn-heavy').addEventListener('click', () => { cancelAuto(); dist.slopeDeg = 5; dist.loadMult = 1.4; dist.frictionMult = 1.5; syncDisturbanceSliders(); });

    btnAutoProfile.addEventListener('click', () => {
      if (dist.autoProfile) {
        cancelAuto();
      } else {
        resetSimulationState();
        dist.autoProfile = true;
        dist.autoStartTime = simTime;
        btnAutoProfile.classList.add('running');
        btnAutoProfile.textContent = '⏹ Hentikan Profil Otomatis';
      }
    });

    btnPlayPause.addEventListener('click', () => {
      isRunning = !isRunning;
      btnPlayPause.textContent = isRunning ? '⏸ Pause' : '▶ Play';
    });

    btnRestart.addEventListener('click', () => {
      cancelAuto();
      resetSimulationState();
    });

    el('btn-reset-pid').addEventListener('click', () => {
      applyPreset({ btnId: 'preset-optimal', pidActive: true, kp: 0.20, ki: 0.15, kd: 0.06, restart: true });
    });

    // Experiment Presets
    el('preset-openloop').addEventListener('click', () => {
      applyPreset({ btnId: 'preset-openloop', pidActive: false, kp: 0, ki: 0, kd: 0, manualU: 50, noise: false, restart: true });
    });
    el('preset-ponly').addEventListener('click', () => {
      applyPreset({ btnId: 'preset-ponly', pidActive: true, kp: 0.28, ki: 0.0, kd: 0.0, restart: false });
    });
    el('preset-pi').addEventListener('click', () => {
      applyPreset({ btnId: 'preset-pi', pidActive: true, kp: 0.14, ki: 0.24, kd: 0.0, restart: false });
    });
    el('preset-ku').addEventListener('click', () => {
      cancelAuto();
      dist.slopeDeg = 0; dist.loadMult = 1.0; dist.frictionMult = 1.0;
      syncDisturbanceSliders();
      applyPreset({ btnId: 'preset-ku', pidActive: true, kp: 0.415, ki: 0.0, kd: 0.0, antiWindup: false, noise: false, restart: true });
    });
    el('preset-optimal').addEventListener('click', () => {
      applyPreset({ btnId: 'preset-optimal', pidActive: true, kp: 0.20, ki: 0.15, kd: 0.06, antiWindup: true, noise: true, restart: false });
    });
  }

  window.addEventListener('DOMContentLoaded', () => {
    setupTabs();
    setupEvents();
    syncPidSliders();
    syncDisturbanceSliders();
    resetSimulationState();
    requestAnimationFrame(animate);
  });
})();
