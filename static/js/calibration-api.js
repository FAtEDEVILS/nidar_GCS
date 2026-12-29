/**
 * Centralized API Service Layer for NIDAR Mandatory Hardware Modules.
 *
 * UI components call these async service methods instead of mutating mock data directly.
 * When `NidarApiConfig.USE_MOCK_API` is `true`, calls resolve through `NidarSimEngine`
 * with simulated async latency. Setting `USE_MOCK_API` to `false` switches transparently
 * to real HTTP requests against `NidarApiConfig.BASE_URL + NidarApiConfig.ENDPOINTS`.
 */
(function (global) {
  'use strict';

  function delay(ms) {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  async function executeRequest(method, endpoint, body, mockFn) {
    const cfg = global.NidarApiConfig;
    const sim = global.NidarSimEngine;

    if (!cfg.USE_MOCK_API) {
      const opts = {
        method,
        headers: { 'Content-Type': 'application/json' },
        cache: 'no-store',
      };
      if (body !== undefined && method !== 'GET') {
        opts.body = JSON.stringify(body);
      }
      const res = await fetch(`${cfg.BASE_URL}${endpoint}`, opts);
      if (!res.ok) {
        throw new Error(`API ${method} ${endpoint} failed with HTTP ${res.status}`);
      }
      return res.json();
    }

    await delay(cfg.MOCK_LATENCY_MS);
    const data = mockFn(sim);
    return {
      simulated: true,
      endpoint: `${method} ${endpoint}`,
      timestamp: Date.now(),
      data,
    };
  }

  const E = global.NidarApiConfig.ENDPOINTS;

  const CalibrationApi = {
    accel: {
      getStatus: () => executeRequest('GET', E.accel.status, undefined, (sim) => sim.getState().accel),
      getReadings: () => executeRequest('GET', E.accel.readings, undefined, (sim) => sim.getState().accel.readings),
      start: () => executeRequest('POST', E.accel.start, {}, (sim) => sim.startAccelCalibration()),
      confirmPosition: (stepIndex) =>
        executeRequest('POST', E.accel.position, { stepIndex }, (sim) => sim.confirmAccelPosition(stepIndex)),
      calibrateLevel: () => executeRequest('POST', E.accel.level, {}, (sim) => sim.calibrateAccelLevel()),
      reset: () => executeRequest('POST', E.accel.reset, {}, (sim) => sim.resetAccelCalibration()),
      cancel: () => executeRequest('POST', E.accel.cancel, {}, (sim) => sim.cancelAccelCalibration()),
    },

    radio: {
      getChannels: () => executeRequest('GET', E.radio.channels, undefined, (sim) => sim.getState().rc.channels),
      getStatus: () => executeRequest('GET', E.radio.status, undefined, (sim) => sim.getState().rc),
      start: () => executeRequest('POST', E.radio.start, {}, (sim) => sim.startRadioCalibration()),
      capture: () => executeRequest('POST', E.radio.capture, {}, (sim) => sim.captureRadioEndpoints()),
      save: () => executeRequest('POST', E.radio.save, {}, (sim) => sim.saveRadioCalibration()),
      reset: () => executeRequest('POST', E.radio.reset, {}, (sim) => sim.resetRadioCalibration()),
    },

    esc: {
      getStatus: () => executeRequest('GET', E.esc.status, undefined, (sim) => sim.getState().esc),
      start: (method, protocol, propsAck) =>
        executeRequest('POST', E.esc.start, { method, protocol, propsAck }, (sim) =>
          sim.startEscCalibration(method, protocol, propsAck)
        ),
      step: (stepNumber, payload) =>
        executeRequest('POST', E.esc.step, { stepNumber, payload }, (sim) => sim.advanceEscStep(stepNumber, payload)),
      cancel: () => executeRequest('POST', E.esc.cancel, {}, (sim) => sim.cancelEscCalibration()),
    },

    flightModes: {
      getModes: () => executeRequest('GET', E.flightModes.list, undefined, (sim) => sim.getState().flightModes),
      saveModes: (config) =>
        executeRequest('POST', E.flightModes.save, config, (sim) =>
          sim.setFlightModesConfig({ ...config, savedAt: new Date().toLocaleTimeString() })
        ),
      getActiveMode: () =>
        executeRequest('GET', E.flightModes.active, undefined, (sim) => {
          const fm = sim.getState().flightModes;
          return {
            fltmodeCh: fm.fltmodeCh,
            activePosition: fm.activePosition,
            activeMode: fm.activeMode,
            activePwm: fm.activePwm,
          };
        }),
    },

    failsafe: {
      getConfig: () => executeRequest('GET', E.failsafe.get, undefined, (sim) => sim.getState().failsafe),
      saveConfig: (config) =>
        executeRequest('POST', E.failsafe.save, config, (sim) =>
          sim.updateFailsafeConfig((fs, rc) => {
            Object.assign(fs.radio, config.radio);
            Object.assign(fs.gcs, config.gcs);
            Object.assign(fs.battery, config.battery);
            Object.assign(fs.ekf, config.ekf);
            Object.assign(fs.additional.crash, config.additional.crash);
            Object.assign(fs.additional.terrain, config.additional.terrain);
            Object.assign(fs.additional.fence, config.additional.fence);
            if (typeof config.rcSignalConnected === 'boolean') {
              fs.radio.signalConnected = config.rcSignalConnected;
            }
            if (typeof config.throttlePwm === 'number') {
              rc.channels[2].pwm = config.throttlePwm;
            }
            fs.savedAt = new Date().toLocaleTimeString();
          })
        ),
      testSimulation: (scenario) =>
        executeRequest('POST', E.failsafe.test, { scenario }, (sim) => sim.runFailsafeTest(scenario)),
    },
  };

  global.NidarCalApi = CalibrationApi;
})(window);
