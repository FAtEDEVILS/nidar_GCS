/**
 * Shared Frontend Simulation Engine for NIDAR Mandatory Hardware Modules.
 *
 * Maintains a single consistent observable state for:
 *  - Accelerometer 6-position & level calibration
 *  - RC Transmitter 8-channel PWM inputs & calibration ranges
 *  - ESC calibration workflows (All-at-Once & Manual, PWM vs DShot/CAN)
 *  - Flight Mode channel mapping & active mode resolution
 *  - Radio, GCS, Battery, EKF & Additional Failsafes
 *
 * Zero serial / MAVLink / physical hardware communication occurs here.
 */
(function (global) {
  'use strict';

  const ACCEL_POSITIONS = [
    { key: 'LEVEL', label: 'LEVEL', prompt: 'Please place vehicle LEVEL', gravity: [0.0, 0.0, 9.81] },
    { key: 'LEFT', label: 'LEFT', prompt: 'Please place vehicle LEFT', gravity: [0.0, -9.81, 0.0] },
    { key: 'RIGHT', label: 'RIGHT', prompt: 'Please place vehicle RIGHT', gravity: [0.0, 9.81, 0.0] },
    { key: 'NOSE_UP', label: 'NOSE UP', prompt: 'Please place vehicle NOSE UP', gravity: [9.81, 0.0, 0.0] },
    { key: 'NOSE_DOWN', label: 'NOSE DOWN', prompt: 'Please place vehicle NOSE DOWN', gravity: [-9.81, 0.0, 0.0] },
    { key: 'BACK', label: 'BACK', prompt: 'Please place vehicle BACK', gravity: [0.0, 0.0, -9.81] },
  ];

  const ARDUCOPTER_FLIGHT_MODES = [
    'Stabilize', 'Acro', 'AltHold', 'Auto', 'Guided', 'Loiter',
    'RTL', 'Circle', 'Drift', 'Sport', 'Flip', 'AutoTune',
    'PosHold', 'Brake', 'Land', 'Throw', 'Guided_NoGPS', 'SmartRTL',
    'FlowHold', 'Follow', 'ZigZag', 'SystemID',
  ];

  const FLIGHT_MODE_RANGES = [
    { pos: 1, param: 'FLTMODE1', min: 0, max: 1230, label: '0 – 1230 µs', samplePwm: 1165 },
    { pos: 2, param: 'FLTMODE2', min: 1231, max: 1360, label: '1231 – 1360 µs', samplePwm: 1295 },
    { pos: 3, param: 'FLTMODE3', min: 1361, max: 1490, label: '1361 – 1490 µs', samplePwm: 1425 },
    { pos: 4, param: 'FLTMODE4', min: 1491, max: 1620, label: '1491 – 1620 µs', samplePwm: 1555 },
    { pos: 5, param: 'FLTMODE5', min: 1621, max: 1749, label: '1621 – 1749 µs', samplePwm: 1685 },
    { pos: 6, param: 'FLTMODE6', min: 1750, max: 2200, label: '1750+ µs', samplePwm: 1815 },
  ];

  function createDefaultChannels() {
    return [
      { id: 1, name: 'Roll', pwm: 1490, min: 1070, max: 1918, trim: 1490, capMin: 1070, capMax: 1918, capTrim: 1490 },
      { id: 2, name: 'Pitch', pwm: 1493, min: 1070, max: 1914, trim: 1493, capMin: 1070, capMax: 1914, capTrim: 1493 },
      { id: 3, name: 'Throttle', pwm: 1070, min: 1069, max: 1919, trim: 1069, capMin: 1069, capMax: 1919, capTrim: 1069 },
      { id: 4, name: 'Yaw', pwm: 1498, min: 1070, max: 1914, trim: 1498, capMin: 1070, capMax: 1914, capTrim: 1498 },
      { id: 5, name: 'Radio 5', pwm: 1070, min: 1070, max: 1919, trim: 1500, capMin: 1070, capMax: 1919, capTrim: 1500 },
      { id: 6, name: 'Radio 6', pwm: 1494, min: 1494, max: 1494, trim: 1494, capMin: 1494, capMax: 1494, capTrim: 1494 },
      { id: 7, name: 'Radio 7', pwm: 1070, min: 1070, max: 1071, trim: 1500, capMin: 1070, capMax: 1071, capTrim: 1500 },
      { id: 8, name: 'Radio 8', pwm: 983, min: 983, max: 983, trim: 1500, capMin: 983, capMax: 983, capTrim: 1500 },
      { id: 9, name: 'Radio 9', pwm: 1500, min: 1500, max: 1500, trim: 1500, capMin: 1500, capMax: 1500, capTrim: 1500 },
      { id: 10, name: 'Radio 10', pwm: 1500, min: 1500, max: 1500, trim: 1500, capMin: 1500, capMax: 1500, capTrim: 1500 },
      { id: 11, name: 'Radio 11', pwm: 1500, min: 1500, max: 1500, trim: 1500, capMin: 1500, capMax: 1500, capTrim: 1500 },
      { id: 12, name: 'Radio 12', pwm: 1500, min: 1500, max: 1500, trim: 1500, capMin: 1500, capMax: 1500, capTrim: 1500 },
      { id: 13, name: 'Radio 13', pwm: 1500, min: 1500, max: 1500, trim: 1500, capMin: 1500, capMax: 1500, capTrim: 1500 },
      { id: 14, name: 'Radio 14', pwm: 1500, min: 1500, max: 1500, trim: 1500, capMin: 1500, capMax: 1500, capTrim: 1500 },
      { id: 15, name: 'Radio 15', pwm: 0, min: 0, max: 0, trim: 0, capMin: 0, capMax: 0, capTrim: 0 },
      { id: 16, name: 'Radio 16', pwm: 0, min: 0, max: 0, trim: 0, capMin: 0, capMax: 0, capTrim: 0 },
    ];
  }

  function createDefaultFlightModes() {
    return ['Stabilize', 'AltHold', 'Loiter', 'Auto', 'Guided', 'RTL'];
  }

  function createDefaultFailsafe() {
    return {
      radio: {
        enabled: true,
        thresholdPwm: 975,
        action: 'RTL',
        signalConnected: true,
      },
      gcs: {
        enabled: true,
        timeoutSec: 5,
        action: 'RTL',
        connected: true,
        lastHeartbeatSec: 0.2,
      },
      battery: {
        lowVolt: 10.5,
        critVolt: 10.0,
        lowMah: 800,
        critMah: 400,
        lowAction: 'RTL',
        critAction: 'Land',
        simVolt: 11.8,
        simMah: 2350,
        capacityTotalMah: 3000,
      },
      ekf: {
        enabled: true,
        threshold: 0.8,
        action: 'Land',
        simVariance: 0.16,
      },
      additional: {
        crash: { enabled: true, action: 'Disarm', simTriggered: false },
        terrain: { enabled: false, action: 'RTL', simTriggered: false },
        fence: { enabled: true, action: 'RTL_OR_LAND', maxAltM: 120, maxRadiusM: 300, simBreached: false },
      },
      savedAt: null,
    };
  }

  const state = {
    simulationEnabled: true,
    tickPhase: 0,

    accel: {
      connected: true,
      status: 'idle', // 'idle' | 'in_progress' | 'completed' | 'cancelled'
      stepIndex: 0,   // 0..5 during 6-pos workflow
      readings: { x: 0.0, y: 0.0, z: 9.81, norm: 9.81 },
      capturedSamples: [],
      levelOffset: { rollDeg: 0.0, pitchDeg: 0.0, calibrated: false, lastResult: null },
      result: null,
    },

    rc: {
      connected: true,
      autoAnimate: false,
      calStatus: 'idle', // 'idle' | 'calibrating' | 'calibrated'
      channels: createDefaultChannels(),
      savedAt: null,
    },

    esc: {
      method: 'all_at_once', // 'all_at_once' | 'manual'
      protocol: 'pwm',       // 'pwm' | 'dshot'
      status: 'idle',        // 'idle' | 'in_progress' | 'completed' | 'cancelled' | 'not_applicable'
      step: 1,               // 1..5
      propsRemovedAck: false,
      progress: 0,
      selectedChannel: 1,
      resultMessage: '',
      channels: [
        { id: 1, label: 'ESC 1 (Front Right)', status: 'Idle', pwm: 1000, calibrated: false },
        { id: 2, label: 'ESC 2 (Rear Left)', status: 'Idle', pwm: 1000, calibrated: false },
        { id: 3, label: 'ESC 3 (Front Left)', status: 'Idle', pwm: 1000, calibrated: false },
        { id: 4, label: 'ESC 4 (Rear Right)', status: 'Idle', pwm: 1000, calibrated: false },
      ],
    },

    flightModes: {
      fltmodeCh: 5,
      modes: createDefaultFlightModes(),
      activePosition: 1,
      activeMode: 'Stabilize',
      savedAt: null,
    },

    failsafe: createDefaultFailsafe(),
  };

  const listeners = new Set();
  let _tickTimer = null;

  function resolveFlightModePosition(pwm) {
    for (const r of FLIGHT_MODE_RANGES) {
      if (pwm >= r.min && pwm <= r.max) return r.pos;
    }
    return pwm < 1231 ? 1 : 6;
  }

  function recomputeFlightMode() {
    const chIdx = Math.max(0, Math.min(7, state.flightModes.fltmodeCh - 1));
    const pwm = state.rc.channels[chIdx].pwm;
    const pos = resolveFlightModePosition(pwm);
    state.flightModes.activePosition = pos;
    state.flightModes.activeMode = state.flightModes.modes[pos - 1] || 'Stabilize';
  }

  function computeFailsafeSummary() {
    const fs = state.failsafe;
    const thrPwm = state.rc.channels[2].pwm;

    // Radio failsafe state
    let radioState = { level: 'ok', text: 'OK (Signal Nominal)' };
    if (!fs.radio.enabled) {
      radioState = { level: 'muted', text: 'Disabled' };
    } else if (!fs.radio.signalConnected || thrPwm <= fs.radio.thresholdPwm) {
      radioState = {
        level: 'danger',
        text: `TRIGGERED → ${fs.radio.action} (${!fs.radio.signalConnected ? 'RC Signal Lost' : `Thr ${thrPwm} ≤ ${fs.radio.thresholdPwm} µs`})`,
      };
    }

    // GCS failsafe state
    let gcsState = { level: 'ok', text: 'OK (Heartbeat Active)' };
    if (!fs.gcs.enabled) {
      gcsState = { level: 'muted', text: 'Disabled' };
    } else if (!fs.gcs.connected && fs.gcs.lastHeartbeatSec >= fs.gcs.timeoutSec) {
      gcsState = {
        level: 'danger',
        text: `TRIGGERED → ${fs.gcs.action} (Lost ${fs.gcs.lastHeartbeatSec.toFixed(1)}s)`,
      };
    } else if (!fs.gcs.connected) {
      gcsState = {
        level: 'warn',
        text: `Heartbeat Delayed (${fs.gcs.lastHeartbeatSec.toFixed(1)}s / ${fs.gcs.timeoutSec}s)`,
      };
    }

    // Battery failsafe state
    const b = fs.battery;
    let battState = { level: 'ok', text: `Normal (${b.simVolt.toFixed(2)}V / ${Math.round(b.simMah)} mAh)` };
    if (b.simVolt <= b.critVolt || b.simMah <= b.critMah) {
      battState = {
        level: 'danger',
        text: `CRITICAL → ${b.critAction} (${b.simVolt.toFixed(2)}V, ${Math.round(b.simMah)} mAh)`,
      };
    } else if (b.simVolt <= b.lowVolt || b.simMah <= b.lowMah) {
      battState = {
        level: 'warn',
        text: `LOW → ${b.lowAction} (${b.simVolt.toFixed(2)}V, ${Math.round(b.simMah)} mAh)`,
      };
    }

    // EKF failsafe state
    let ekfState = { level: 'ok', text: `Healthy (Var ${fs.ekf.simVariance.toFixed(2)} < ${fs.ekf.threshold.toFixed(2)})` };
    if (!fs.ekf.enabled) {
      ekfState = { level: 'muted', text: 'Disabled' };
    } else if (fs.ekf.simVariance >= fs.ekf.threshold) {
      ekfState = {
        level: 'danger',
        text: `TRIGGERED → ${fs.ekf.action} (Var ${fs.ekf.simVariance.toFixed(2)})`,
      };
    } else if (fs.ekf.simVariance >= fs.ekf.threshold * 0.75) {
      ekfState = {
        level: 'warn',
        text: `Elevated Variance (${fs.ekf.simVariance.toFixed(2)})`,
      };
    }

    // Additional failsafes
    const add = fs.additional;
    const addTriggered =
      (add.crash.enabled && add.crash.simTriggered) ||
      (add.terrain.enabled && add.terrain.simTriggered) ||
      (add.fence.enabled && add.fence.simBreached);
    let addState = { level: 'ok', text: 'Nominal (Crash / Terrain / Fence)' };
    if (addTriggered) {
      const reasons = [];
      if (add.crash.enabled && add.crash.simTriggered) reasons.push(`Crash→${add.crash.action}`);
      if (add.terrain.enabled && add.terrain.simTriggered) reasons.push(`Terrain→${add.terrain.action}`);
      if (add.fence.enabled && add.fence.simBreached) reasons.push(`Fence→${add.fence.action}`);
      addState = { level: 'danger', text: `TRIGGERED (${reasons.join(', ')})` };
    } else if (!add.crash.enabled && !add.terrain.enabled && !add.fence.enabled) {
      addState = { level: 'muted', text: 'All Disabled' };
    }

    return { radio: radioState, gcs: gcsState, battery: battState, ekf: ekfState, additional: addState };
  }

  function notify() {
    recomputeFlightMode();
    const snapshot = getSnapshot();
    listeners.forEach((fn) => {
      try { fn(snapshot); } catch (e) { console.error('Sim listener error:', e); }
    });
  }

  function getSnapshot() {
    return {
      simulationEnabled: state.simulationEnabled,
      accel: {
        ...state.accel,
        readings: { ...state.accel.readings },
        capturedSamples: state.accel.capturedSamples.slice(),
        levelOffset: { ...state.accel.levelOffset },
        currentPosition: ACCEL_POSITIONS[state.accel.stepIndex] || ACCEL_POSITIONS[0],
      },
      rc: {
        ...state.rc,
        channels: state.rc.channels.map((c) => ({ ...c })),
      },
      esc: {
        ...state.esc,
        channels: state.esc.channels.map((c) => ({ ...c })),
      },
      flightModes: {
        ...state.flightModes,
        modes: state.flightModes.modes.slice(),
        activePwm: state.rc.channels[state.flightModes.fltmodeCh - 1].pwm,
      },
      failsafe: {
        radio: { ...state.failsafe.radio },
        gcs: { ...state.failsafe.gcs },
        battery: { ...state.failsafe.battery },
        ekf: { ...state.failsafe.ekf },
        additional: {
          crash: { ...state.failsafe.additional.crash },
          terrain: { ...state.failsafe.additional.terrain },
          fence: { ...state.failsafe.additional.fence },
        },
        savedAt: state.failsafe.savedAt,
        summary: computeFailsafeSummary(),
      },
    };
  }

  function tick() {
    if (!state.simulationEnabled) return;
    state.tickPhase += 0.05;

    // 1. Simulated Accelerometer readings oriented around active target pose
    const pose = state.accel.status === 'in_progress'
      ? ACCEL_POSITIONS[state.accel.stepIndex]
      : ACCEL_POSITIONS[0];
    const [gx, gy, gz] = pose.gravity;
    const noise = () => (Math.random() - 0.5) * 0.14;
    const ax = gx + (state.accel.status === 'in_progress' ? Math.sin(state.tickPhase * 3.1) * 0.05 : 0) + noise();
    const ay = gy + (state.accel.status === 'in_progress' ? Math.cos(state.tickPhase * 2.7) * 0.05 : 0) + noise();
    const az = gz + noise();
    state.accel.readings = {
      x: Number(ax.toFixed(3)),
      y: Number(ay.toFixed(3)),
      z: Number(az.toFixed(3)),
      norm: Number(Math.hypot(ax, ay, az).toFixed(3)),
    };

    // 2. Optional dynamic RC sweep when autoAnimate is enabled
    if (state.rc.autoAnimate) {
      const s1 = Math.sin(state.tickPhase * 1.4);
      const s2 = Math.cos(state.tickPhase * 1.1);
      setRcChannelPwmInternal(1, Math.round(1500 + s1 * 420));
      setRcChannelPwmInternal(2, Math.round(1500 + s2 * 420));
      setRcChannelPwmInternal(3, Math.round(1500 + Math.sin(state.tickPhase * 0.8) * 480));
      setRcChannelPwmInternal(4, Math.round(1500 + Math.cos(state.tickPhase * 1.7) * 380));
    }

    // 3. GCS simulated heartbeat age
    if (state.failsafe.gcs.connected) {
      state.failsafe.gcs.lastHeartbeatSec = 0.1 + Math.abs(Math.sin(state.tickPhase * 2)) * 0.25;
    } else {
      state.failsafe.gcs.lastHeartbeatSec = Math.min(99.9, state.failsafe.gcs.lastHeartbeatSec + 0.05);
    }

    notify();
  }

  function setRcChannelPwmInternal(channelId, rawPwm) {
    const ch = state.rc.channels[channelId - 1];
    if (!ch) return;
    const pwm = Math.max(850, Math.min(2150, Math.round(rawPwm)));
    ch.pwm = pwm;
    if (state.rc.calStatus === 'calibrating') {
      if (pwm < ch.capMin) ch.capMin = pwm;
      if (pwm > ch.capMax) ch.capMax = pwm;
      if (ch.id !== 3 && Math.abs(pwm - 1500) < 120) {
        ch.capTrim = pwm;
      }
    }
  }

  function ensureTicker() {
    if (_tickTimer) return;
    _tickTimer = setInterval(tick, 50);
  }

  ensureTicker();
  recomputeFlightMode();

  const SimEngine = {
    ACCEL_POSITIONS,
    ARDUPILOT_FLIGHT_MODES: ARDUCOPTER_FLIGHT_MODES,
    FLIGHT_MODE_RANGES,

    subscribe(fn) {
      listeners.add(fn);
      fn(getSnapshot());
      return () => listeners.delete(fn);
    },

    getState: getSnapshot,

    setSimulationEnabled(enabled) {
      state.simulationEnabled = Boolean(enabled);
      notify();
    },

    // ── Accel Controls (Static 6-stage workflow; endpoints ready for future backend) ──
    startAccelCalibration() {
      state.accel.status = 'in_progress';
      state.accel.stepIndex = 0;
      state.accel.capturedSamples = [];
      state.accel.result = null;
      notify();
      return getSnapshot().accel;
    },

    confirmAccelPosition(stepIndex) {
      if (state.accel.status !== 'in_progress') {
        return getSnapshot().accel;
      }
      const idx = typeof stepIndex === 'number' ? stepIndex : state.accel.stepIndex;
      const pose = ACCEL_POSITIONS[idx];
      state.accel.capturedSamples[idx] = { position: pose.label };
      if (idx + 1 < ACCEL_POSITIONS.length) {
        state.accel.stepIndex = idx + 1;
      } else {
        state.accel.status = 'completed';
        state.accel.result = {
          success: true,
          simulated: true,
          message: 'Calibration successful',
        };
      }
      notify();
      return getSnapshot().accel;
    },

    resetAccelCalibration() {
      state.accel.status = 'idle';
      state.accel.stepIndex = 0;
      state.accel.capturedSamples = [];
      state.accel.result = null;
      notify();
      return getSnapshot().accel;
    },

    calibrateAccelLevel() {
      state.accel.levelOffset = { rollDeg: 0, pitchDeg: 0, calibrated: true, lastResult: 'Static level acknowledged' };
      notify();
      return getSnapshot().accel;
    },

    cancelAccelCalibration() {
      return this.resetAccelCalibration();
    },

    // ── RC / Radio Controls ──
    setRcChannelPwm(channelId, pwm) {
      setRcChannelPwmInternal(channelId, pwm);
      notify();
    },

    setRcAutoAnimate(enabled) {
      state.rc.autoAnimate = Boolean(enabled);
      notify();
    },

    setRcTransmitterConnected(connected) {
      state.rc.connected = Boolean(connected);
      notify();
      return getSnapshot().rc;
    },

    startRadioCalibration() {
      state.rc.calStatus = 'calibrating';
      notify();
      return getSnapshot().rc;
    },

    captureRadioEndpoints() {
      state.rc.channels.forEach((ch) => {
        if (ch.pwm > 0) {
          if (ch.pwm < ch.capMin) ch.capMin = ch.pwm;
          if (ch.pwm > ch.capMax) ch.capMax = ch.pwm;
          if (ch.id !== 3) ch.capTrim = ch.pwm;
        }
      });
      notify();
      return getSnapshot().rc;
    },

    saveRadioCalibration() {
      state.rc.channels.forEach((ch) => {
        ch.min = ch.capMin;
        ch.max = ch.capMax;
        ch.trim = ch.id === 3 ? ch.min : ch.capTrim;
      });
      state.rc.calStatus = 'calibrated';
      state.rc.autoAnimate = false;
      state.rc.savedAt = new Date().toLocaleTimeString();
      notify();
      return getSnapshot().rc;
    },

    resetRadioCalibration() {
      state.rc.autoAnimate = false;
      state.rc.calStatus = 'idle';
      state.rc.channels = createDefaultChannels();
      state.rc.savedAt = null;
      notify();
      return getSnapshot().rc;
    },

    // ── ESC Controls ──
    setEscConfig(patch) {
      if (patch.method) state.esc.method = patch.method;
      if (patch.protocol) {
        state.esc.protocol = patch.protocol;
        if (patch.protocol === 'dshot') {
          state.esc.status = 'not_applicable';
          state.esc.progress = 0;
          state.esc.resultMessage = 'DShot / DroneCAN digital ESC protocols do not require analog PWM endpoint calibration.';
        } else if (state.esc.status === 'not_applicable') {
          state.esc.status = 'idle';
          state.esc.resultMessage = '';
        }
      }
      if (typeof patch.propsRemovedAck === 'boolean') state.esc.propsRemovedAck = patch.propsRemovedAck;
      if (typeof patch.selectedChannel === 'number') state.esc.selectedChannel = patch.selectedChannel;
      notify();
      return getSnapshot().esc;
    },

    startEscCalibration(method, protocol, propsAck) {
      state.esc.method = method || state.esc.method;
      state.esc.protocol = protocol || state.esc.protocol;
      state.esc.propsRemovedAck = Boolean(propsAck);
      if (state.esc.protocol === 'dshot') {
        state.esc.status = 'not_applicable';
        state.esc.resultMessage = 'DShot / CAN ESCs use digital framing — endpoint calibration skipped.';
        notify();
        return getSnapshot().esc;
      }
      state.esc.status = 'in_progress';
      state.esc.step = 2;
      state.esc.progress = 20;
      state.esc.resultMessage = 'Simulated high throttle armed (2000 µs). Ready for power-cycle.';
      state.esc.channels.forEach((c) => {
        c.status = 'High Throttle (Sim)';
        c.pwm = 2000;
      });
      notify();
      return getSnapshot().esc;
    },

    advanceEscStep(targetStep, payload) {
      if (state.esc.method === 'manual' && payload && payload.channelId) {
        const ch = state.esc.channels.find((c) => c.id === payload.channelId);
        if (ch) {
          ch.pwm = payload.pwm ?? ch.pwm;
          ch.status = payload.status || 'Calibrated (Sim)';
          if (payload.calibrated) ch.calibrated = true;
        }
        if (state.esc.channels.every((c) => c.calibrated)) {
          state.esc.status = 'completed';
          state.esc.progress = 100;
          state.esc.resultMessage = 'All 4 manual ESC channel simulations completed.';
        } else {
          state.esc.status = 'in_progress';
        }
        notify();
        return getSnapshot().esc;
      }

      const step = Math.max(1, Math.min(5, targetStep));
      state.esc.step = step;
      if (step === 2) {
        state.esc.progress = 25;
        state.esc.resultMessage = 'Simulated Max Throttle set (2000 µs).';
      } else if (step === 3) {
        state.esc.progress = 55;
        state.esc.resultMessage = 'Simulated ESC power-cycle: high-beep tone acknowledged.';
        state.esc.channels.forEach((c) => { c.status = 'Power-Cycle Init (Sim)'; c.pwm = 2000; });
      } else if (step === 4) {
        state.esc.progress = 80;
        state.esc.resultMessage = 'Simulated Min Throttle set (1000 µs) — capturing low endpoint.';
        state.esc.channels.forEach((c) => { c.status = 'Min Throttle (Sim)'; c.pwm = 1000; });
      } else if (step === 5) {
        state.esc.progress = 100;
        state.esc.status = 'completed';
        state.esc.resultMessage = 'Simulated All-at-Once ESC calibration completed successfully.';
        state.esc.channels.forEach((c) => { c.status = 'Calibrated (Sim)'; c.pwm = 1000; c.calibrated = true; });
      }
      notify();
      return getSnapshot().esc;
    },

    cancelEscCalibration() {
      state.esc.status = 'cancelled';
      state.esc.step = 1;
      state.esc.progress = 0;
      state.esc.propsRemovedAck = false;
      state.esc.resultMessage = 'Simulated ESC calibration cancelled.';
      state.esc.channels.forEach((c) => { c.status = 'Idle'; c.pwm = 1000; });
      notify();
      return getSnapshot().esc;
    },

    // ── Flight Modes Controls ──
    setFlightModesConfig(nextConfig) {
      if (typeof nextConfig.fltmodeCh === 'number') {
        state.flightModes.fltmodeCh = Math.max(5, Math.min(8, nextConfig.fltmodeCh));
      }
      if (Array.isArray(nextConfig.modes) && nextConfig.modes.length === 6) {
        state.flightModes.modes = nextConfig.modes.slice();
      }
      if (typeof nextConfig.savedAt === 'string') {
        state.flightModes.savedAt = nextConfig.savedAt;
      }
      notify();
      return getSnapshot().flightModes;
    },

    resetFlightModes() {
      state.flightModes.fltmodeCh = 5;
      state.flightModes.modes = createDefaultFlightModes();
      state.flightModes.savedAt = null;
      notify();
      return getSnapshot().flightModes;
    },

    // ── Failsafe Controls ──
    updateFailsafeConfig(updater) {
      updater(state.failsafe, state.rc);
      notify();
      return getSnapshot().failsafe;
    },

    resetFailsafeConfig() {
      state.failsafe = createDefaultFailsafe();
      state.rc.channels[2].pwm = 1000;
      notify();
      return getSnapshot().failsafe;
    },

    runFailsafeTest(scenario) {
      const fs = state.failsafe;
      if (scenario === 'normal') {
        fs.radio.signalConnected = true;
        state.rc.channels[2].pwm = 1000;
        fs.gcs.connected = true;
        fs.gcs.lastHeartbeatSec = 0.2;
        fs.battery.simVolt = 11.8;
        fs.battery.simMah = 2350;
        fs.ekf.simVariance = 0.16;
        fs.additional.crash.simTriggered = false;
        fs.additional.terrain.simTriggered = false;
        fs.additional.fence.simBreached = false;
      } else if (scenario === 'radio_loss') {
        fs.radio.signalConnected = false;
        state.rc.channels[2].pwm = 900;
      } else if (scenario === 'gcs_loss') {
        fs.gcs.connected = false;
        fs.gcs.lastHeartbeatSec = fs.gcs.timeoutSec + 2.0;
      } else if (scenario === 'batt_low') {
        fs.battery.simVolt = Number((fs.battery.lowVolt - 0.15).toFixed(2));
        fs.battery.simMah = Math.max(fs.battery.critMah + 50, fs.battery.lowMah - 50);
      } else if (scenario === 'batt_crit') {
        fs.battery.simVolt = Number((fs.battery.critVolt - 0.25).toFixed(2));
        fs.battery.simMah = Math.max(50, fs.battery.critMah - 100);
      } else if (scenario === 'ekf_fault') {
        fs.ekf.simVariance = Number((fs.ekf.threshold + 0.35).toFixed(2));
      } else if (scenario === 'fence_breach') {
        fs.additional.fence.simBreached = true;
      }
      notify();
      return getSnapshot().failsafe;
    },
  };

  global.NidarSimEngine = SimEngine;
})(window);
