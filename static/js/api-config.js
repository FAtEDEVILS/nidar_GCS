/**
 * Centralized API Configuration for NIDAR Calibration & Setup Modules.
 *
 * Flip `USE_MOCK_API` to `false` and set `BASE_URL` when connecting the UI
 * to live backend endpoints without rewriting any UI components.
 */
(function (global) {
  'use strict';

  const API_CONFIG = {
    BASE_URL: '',
    USE_MOCK_API: true,
    MOCK_LATENCY_MS: 120,
    ENDPOINTS: {
      accel: {
        status: '/api/calibration/accel/status',
        readings: '/api/calibration/accel/readings',
        start: '/api/calibration/accel/start',
        position: '/api/calibration/accel/position',
        level: '/api/calibration/accel/level',
        reset: '/api/calibration/accel/reset',
        cancel: '/api/calibration/accel/cancel',
      },
      radio: {
        channels: '/api/calibration/radio/channels',
        status: '/api/calibration/radio/status',
        start: '/api/calibration/radio/start',
        capture: '/api/calibration/radio/capture',
        save: '/api/calibration/radio/save',
        reset: '/api/calibration/radio/reset',
      },
      esc: {
        status: '/api/calibration/esc/status',
        start: '/api/calibration/esc/start',
        step: '/api/calibration/esc/step',
        cancel: '/api/calibration/esc/cancel',
      },
      flightModes: {
        list: '/api/config/flight-modes',
        save: '/api/config/flight-modes',
        active: '/api/config/flight-modes/active',
      },
      failsafe: {
        get: '/api/config/failsafe',
        save: '/api/config/failsafe',
        test: '/api/config/failsafe/test',
      },
    },
  };

  global.NidarApiConfig = API_CONFIG;
})(window);
