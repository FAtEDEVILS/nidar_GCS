/**
 * NIDAR Calibration & Mandatory Hardware UI Controller.
 *
 * Manages the 5 subpages inside `#page-calibration`:
 *   1. Accel Calibration (6-position + Level)
 *   2. Radio Calibration (8 channels + virtual dual-stick RC transmitter)
 *   3. ESC Calibration (All-at-Once 5-step wizard + Manual + PWM vs DShot/CAN)
 *   4. Flight Modes (FLTMODE1..6 + FLTMODE_CH + synchronized PWM slider)
 *   5. FailSafe (Summary + Radio, GCS, Battery, EKF & Additional Failsafes)
 */
(function (global) {
  'use strict';

  const SUBPAGES = [
    {
      id: 'accel',
      label: 'Accel Calibration',
      icon: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M12 2v20M2 12h20"/><circle cx="12" cy="12" r="5"/></svg>',
    },
    {
      id: 'radio',
      label: 'Radio Calibration',
      icon: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="8" width="18" height="12" rx="2"/><path d="M8 8V4M16 8V4"/><circle cx="8.5" cy="14" r="2"/><circle cx="15.5" cy="14" r="2"/></svg>',
    },
    {
      id: 'esc',
      label: 'ESC Calibration',
      icon: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="3"/><path d="M12 3v3M12 18v3M3 12h3M18 12h3M5.6 5.6l2.1 2.1M16.3 16.3l2.1 2.1M18.4 5.6l-2.1 2.1M7.7 16.3l-2.1 2.1"/></svg>',
    },
    {
      id: 'flightmodes',
      label: 'Flight Modes',
      icon: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M4 6h16M4 12h16M4 18h16"/><circle cx="9" cy="6" r="2" fill="currentColor"/><circle cx="15" cy="12" r="2" fill="currentColor"/><circle cx="11" cy="18" r="2" fill="currentColor"/></svg>',
    },
    {
      id: 'failsafe',
      label: 'FailSafe',
      icon: '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M12 2l8 4v6c0 5-3.5 9.3-8 10-4.5-.7-8-5-8-10V6l8-4z"/><path d="M12 8v4M12 16h.01"/></svg>',
    },
  ];

  let activeSubpage = 'accel';
  let initialized = false;
  let unsubSim = null;

  // Draft editing state for Flight Modes so user can edit and Save/Reset
  let fmDraft = null;
  let fsTestScenario = 'batt_low';
  let modalConfirmCb = null;
  let lastEscChKey = '';
  let lastEscWizKey = '';
  let lastEscManKey = '';
  let lastAccelKey = '';

  function api() { return global.NidarCalApi; }
  function sim() { return global.NidarSimEngine; }
  function cfg() { return global.NidarApiConfig; }

  // ── Notifications & Modal Helpers ──
  function toast(message, level = 'info') {
    const stack = document.getElementById('cal-toasts');
    if (!stack) return;
    const item = document.createElement('div');
    item.className = `cal-toast ${level}`;
    item.textContent = message;
    stack.appendChild(item);
    setTimeout(() => {
      item.style.opacity = '0';
      item.style.transition = 'opacity .25s ease';
      setTimeout(() => item.remove(), 260);
    }, 3400);
  }

  function openConfirm(title, bodyHtml, confirmLabel, confirmBtnClass, onConfirm, showCancel = true) {
    const overlay = document.getElementById('cal-modal-overlay');
    document.getElementById('cal-modal-title').textContent = title;
    document.getElementById('cal-modal-body').innerHTML = bodyHtml;
    const cancelBtn = document.getElementById('cal-modal-cancel');
    if (cancelBtn) cancelBtn.style.display = showCancel ? '' : 'none';
    const btn = document.getElementById('cal-modal-confirm');
    btn.textContent = confirmLabel || 'Confirm';
    btn.className = confirmBtnClass || 'btn primary';
    modalConfirmCb = onConfirm;
    overlay.classList.add('show');
  }

  function closeConfirm() {
    const overlay = document.getElementById('cal-modal-overlay');
    if (overlay) overlay.classList.remove('show');
    modalConfirmCb = null;
  }

  // ── Shell Template ──
  function mountShell() {
    const root = document.getElementById('page-calibration');
    if (!root) return;

    const navHtml = SUBPAGES.map((sp) => `
      <button class="cal-subnav-btn ${sp.id === activeSubpage ? 'active' : ''}"
              data-subpage="${sp.id}"
              onclick="window.NidarCalUI.selectSubpage('${sp.id}')">
        ${sp.icon}
        <span>${sp.label}</span>
        <span class="cal-subnav-dot" id="subnav-dot-${sp.id}"></span>
      </button>
    `).join('');

    root.innerHTML = `
      <div class="cal-shell">
        <aside class="cal-subnav" aria-label="Mandatory Hardware Navigation">
          <div class="cal-subnav-title">Mandatory Hardware</div>
          ${navHtml}
          <div class="cal-subnav-foot">
            <strong>Simulated GCS Mode</strong><br/>
            All readings, RC inputs, ESC steps, flight modes, and failsafe states run through
            <code>NidarCalApi</code> &amp; <code>NidarSimEngine</code>.
          </div>
        </aside>

        <div class="cal-main">
          <div class="sim-banner">
            <div class="sim-banner-left">
              <span class="sim-pill" id="sim-mode-pill">SIMULATION MODE</span>
              <span class="sim-note">Simulated sensor, RC, ESC &amp; failsafe data only — no physical hardware, serial, or MAVLink commands are sent.</span>
            </div>
            <div class="sim-banner-right">
              <span class="sim-endpoint-pill" id="cal-last-endpoint">Mock API Ready</span>
              <label class="mp-switch" title="Toggle live background simulation loop">
                <input type="checkbox" id="sim-global-toggle" checked onchange="window.NidarCalUI.toggleSimulation(this.checked)" />
                <span>Sim Active</span>
              </label>
            </div>
          </div>

          <div class="cal-scroll">
            <section class="cal-subpage ${activeSubpage === 'accel' ? 'active' : ''}" id="cal-sub-accel"></section>
            <section class="cal-subpage ${activeSubpage === 'radio' ? 'active' : ''}" id="cal-sub-radio"></section>
            <section class="cal-subpage ${activeSubpage === 'esc' ? 'active' : ''}" id="cal-sub-esc"></section>
            <section class="cal-subpage ${activeSubpage === 'flightmodes' ? 'active' : ''}" id="cal-sub-flightmodes"></section>
            <section class="cal-subpage ${activeSubpage === 'failsafe' ? 'active' : ''}" id="cal-sub-failsafe"></section>
          </div>
        </div>
      </div>

      <div class="cal-modal-overlay" id="cal-modal-overlay" role="dialog" aria-modal="true">
        <div class="cal-modal">
          <div class="cal-modal-head">
            <div class="cal-modal-title" id="cal-modal-title">Confirm</div>
            <button class="cal-modal-close" type="button" aria-label="Close" onclick="window.NidarCalUI.closeConfirm()">&times;</button>
          </div>
          <div class="cal-modal-body" id="cal-modal-body"></div>
          <div class="btn-row" style="justify-content:flex-end">
            <button class="btn" id="cal-modal-cancel" type="button" onclick="window.NidarCalUI.closeConfirm()">Cancel</button>
            <button class="btn primary" type="button" id="cal-modal-confirm">Confirm</button>
          </div>
        </div>
      </div>
      <div class="cal-toasts" id="cal-toasts"></div>
    `;

    document.getElementById('cal-modal-confirm').addEventListener('click', () => {
      const cb = modalConfirmCb;
      closeConfirm();
      if (cb) cb();
    });

    buildAccelDom();
    buildRadioDom();
    buildEscDom();
    buildFlightModesDom();
    buildFailsafeDom();
  }

  function trackEndpoint(res) {
    const el = document.getElementById('cal-last-endpoint');
    if (el && res && res.endpoint) {
      el.textContent = `${res.endpoint} (Mock)`;
    }
  }

  // ══════════════════════════════════════════════════
  //  1. ACCEL CALIBRATION UI (Single static 6-stage box)
  // ══════════════════════════════════════════════════
  function buildAccelDom() {
    lastAccelKey = '';
    const el = document.getElementById('cal-sub-accel');
    el.innerHTML = `
      <div class="mp-panel accel-panel">
        <div class="mp-panel-head">
          <div class="mp-panel-title">Accelerometer Calibration</div>
          <button class="btn" id="btn-accel-reset" type="button" onclick="window.NidarCalUI.accelReset()">Reset Calibration</button>
        </div>
        <div id="accel-box-body" class="accel-body"></div>
      </div>
    `;
  }

  function updateAccelDom(snap) {
    const a = snap.accel;
    const renderKey = `${a.status}|${a.stepIndex}`;
    if (renderKey === lastAccelKey) return;
    lastAccelKey = renderKey;

    const body = document.getElementById('accel-box-body');
    if (!body) return;

    if (a.status === 'in_progress') {
      const pose = sim().ACCEL_POSITIONS[a.stepIndex] || sim().ACCEL_POSITIONS[0];
      body.innerHTML = `
        <div class="tag warn">Stage ${a.stepIndex + 1} / ${sim().ACCEL_POSITIONS.length}</div>
        <div class="mp-alert info accel-prompt">
          ${pose.prompt}
        </div>
        <button class="btn primary accel-action-btn" type="button" id="btn-accel-done" onclick="window.NidarCalUI.accelConfirmPosition()">Click when done</button>
      `;
    } else if (a.status === 'completed') {
      body.innerHTML = `
        <div class="mp-alert ok accel-prompt" style="font-size:13.5px;font-weight:700;">
          Calibration successful
        </div>
      `;
    } else {
      body.innerHTML = `
        <p class="accel-intro">
          Level your autopilot to set default accelerometer Min/Max (3 axis). This will ask you to place your autopilot on each edge.
        </p>
        <button class="btn primary accel-action-btn" type="button" id="btn-accel-start" onclick="window.NidarCalUI.accelStart()">Start Calibration</button>
      `;
    }
  }

  // ══════════════════════════════════════════════════
  //  2. RADIO CALIBRATION UI (Mission Planner Layout)
  // ══════════════════════════════════════════════════
  function renderRadioBarHtml(ch, orientationClass, labelText) {
    return `
      <div class="mp-bar ${orientationClass}" id="mp-rc-bar-${ch.id}">
        <div class="mp-bar-fill" id="mp-rc-fill-${ch.id}"></div>
        <div class="mp-red-line" id="mp-rc-rmin-${ch.id}"></div>
        <div class="mp-red-line" id="mp-rc-rmax-${ch.id}"></div>
        <div class="mp-red-val" id="mp-rc-vmin-${ch.id}"></div>
        <div class="mp-red-val" id="mp-rc-vmax-${ch.id}"></div>
        <div class="mp-bar-label" id="mp-rc-lbl-${ch.id}">${labelText}</div>
      </div>
    `;
  }

  function buildRadioDom() {
    const el = document.getElementById('cal-sub-radio');
    const chs = sim().getState().rc.channels;
    const chById = (id) => chs.find((c) => c.id === id);

    // Mission Planner auxiliary grid order (2 columns x 6 rows, column-first):
    // Col 1: Radio 5..9, Radio 15 | Col 2: Radio 10..14, Radio 16
    const auxOrder = [5, 6, 7, 8, 9, 15, 10, 11, 12, 13, 14, 16];
    const auxBarsHtml = auxOrder.map((id) => {
      const ch = chById(id);
      return renderRadioBarHtml(ch, 'aux', `Radio ${id} ${ch.pwm}`);
    }).join('');

    el.innerHTML = `
      <div class="mp-head">
        <div>
          <div class="mp-title">Radio Calibration <span class="tag warn">STATIC SIMULATION</span></div>
          <div class="mp-sub">Mission Planner RC channel display with static red min/max shift markers when transmitter is connected.</div>
        </div>
        <div class="btn-row">
          <label class="mp-switch" title="Show/hide red min/max shift bars">
            <input type="checkbox" id="rc-tx-conn-chk" checked onchange="window.NidarCalUI.radioSetConnected(this.checked)" />
            <span>Transmitter Connected</span>
          </label>
          <span class="tag" id="rc-cal-status-tag">Connected</span>
          <button class="btn" type="button" onclick="window.NidarCalUI.radioReset()">Reset</button>
        </div>
      </div>

      <div class="mp-radio-board">
        <!-- Left: Roll (top), Pitch & Throttle (vertical), Yaw (bottom) -->
        <div class="mp-radio-sticks">
          ${renderRadioBarHtml(chById(1), 'horiz', `Roll (ch1) ${chById(1).pwm}`)}
          <div class="mp-radio-verts">
            ${renderRadioBarHtml(chById(2), 'vert', `Pitch (ch2) ${chById(2).pwm}`)}
            ${renderRadioBarHtml(chById(3), 'vert', `Throttle (ch3) ${chById(3).pwm}`)}
          </div>
          ${renderRadioBarHtml(chById(4), 'horiz', `Yaw (ch4) ${chById(4).pwm}`)}
        </div>

        <!-- Right: Radio 5..16 + Calibrate Radio / Click when Done + Spektrum Bind -->
        <div class="mp-radio-right">
          <div class="mp-radio-aux-grid">${auxBarsHtml}</div>

          <div class="mp-radio-actions">
            <button class="mp-green-btn" id="btn-rc-action" type="button" onclick="window.NidarCalUI.radioPrimaryAction()">Calibrate Radio</button>
          </div>

          <fieldset class="mp-spektrum-box">
            <legend>Spektrum Bind</legend>
            <div class="mp-spektrum-row">
              <button class="mp-spektrum-btn" type="button" onclick="window.NidarCalUI.radioBindSpektrum('DSM2')">Bind DSM2</button>
              <button class="mp-spektrum-btn" type="button" onclick="window.NidarCalUI.radioBindSpektrum('DSMX')">Bind DSMX</button>
              <button class="mp-spektrum-btn" type="button" onclick="window.NidarCalUI.radioBindSpektrum('DSM8')">Bind DSM8</button>
            </div>
          </fieldset>
        </div>
      </div>
    `;
  }

  function pwmToBarPct(pwm) {
    if (!pwm || pwm <= 0) return 0;
    return Math.max(0, Math.min(100, ((pwm - 800) / 1400) * 100));
  }

  function updateRadioDom(snap) {
    const rc = snap.rc;
    const isCal = rc.calStatus === 'calibrating';
    const showRedBars = rc.connected;

    const connChk = document.getElementById('rc-tx-conn-chk');
    if (connChk && connChk.checked !== rc.connected) connChk.checked = rc.connected;

    rc.channels.forEach((ch) => {
      const pwm = rc.connected ? ch.pwm : 0;
      const minVal = isCal ? ch.capMin : ch.min;
      const maxVal = isCal ? ch.capMax : ch.max;

      const fillEl = document.getElementById(`mp-rc-fill-${ch.id}`);
      const lblEl = document.getElementById(`mp-rc-lbl-${ch.id}`);
      const rminEl = document.getElementById(`mp-rc-rmin-${ch.id}`);
      const rmaxEl = document.getElementById(`mp-rc-rmax-${ch.id}`);
      const vminEl = document.getElementById(`mp-rc-vmin-${ch.id}`);
      const vmaxEl = document.getElementById(`mp-rc-vmax-${ch.id}`);
      if (!fillEl || !lblEl) return;

      const isVert = ch.id === 2 || ch.id === 3;
      const pct = pwmToBarPct(pwm);
      const minPct = pwmToBarPct(minVal);
      const maxPct = pwmToBarPct(maxVal);

      if (ch.id === 1) lblEl.textContent = `Roll (ch1) ${pwm}`;
      else if (ch.id === 2) lblEl.textContent = `Pitch (ch2) ${pwm}`;
      else if (ch.id === 3) lblEl.textContent = `Throttle (ch3) ${pwm}`;
      else if (ch.id === 4) lblEl.textContent = `Yaw (ch4) ${pwm}`;
      else lblEl.textContent = `Radio ${ch.id} ${pwm}`;

      if (isVert) {
        fillEl.style.height = `${pct.toFixed(1)}%`;
      } else {
        fillEl.style.width = `${pct.toFixed(1)}%`;
      }

      const hasShift = showRedBars && pwm > 0 && (minVal !== maxVal || ch.id <= 8);
      rminEl.classList.toggle('show', hasShift);
      rmaxEl.classList.toggle('show', hasShift && maxVal !== minVal);
      vminEl.classList.toggle('show', hasShift && minVal > 0 && ch.id <= 5);
      vmaxEl.classList.toggle('show', hasShift && maxVal > 0 && maxVal !== minVal && ch.id <= 5);

      if (hasShift) {
        if (isVert) {
          rminEl.style.bottom = `${minPct.toFixed(1)}%`;
          rmaxEl.style.bottom = `${maxPct.toFixed(1)}%`;
          vminEl.style.bottom = `max(4px, calc(${minPct.toFixed(1)}% - 14px))`;
          vmaxEl.style.bottom = `min(calc(100% - 14px), calc(${maxPct.toFixed(1)}% + 5px))`;
          vminEl.textContent = String(minVal);
          vmaxEl.textContent = String(maxVal);
        } else {
          rminEl.style.left = `${minPct.toFixed(1)}%`;
          rmaxEl.style.left = `${maxPct.toFixed(1)}%`;
          vminEl.style.left = `max(4px, calc(${minPct.toFixed(1)}% - 30px))`;
          vmaxEl.style.left = `min(calc(100% - 34px), calc(${maxPct.toFixed(1)}% + 4px))`;
          vminEl.textContent = String(minVal);
          vmaxEl.textContent = String(maxVal);
        }
      }
    });

    const stTag = document.getElementById('rc-cal-status-tag');
    const actionBtn = document.getElementById('btn-rc-action');
    if (stTag) {
      if (!rc.connected) {
        stTag.textContent = 'Transmitter Disconnected';
        stTag.className = 'tag danger';
      } else if (isCal) {
        stTag.textContent = 'Calibrating (Move Sticks)';
        stTag.className = 'tag warn';
      } else if (rc.calStatus === 'calibrated') {
        stTag.textContent = 'Calibrated (Static)';
        stTag.className = 'tag ok';
      } else {
        stTag.textContent = 'Transmitter Connected';
        stTag.className = 'tag ok';
      }
    }
    if (actionBtn) {
      actionBtn.textContent = isCal ? 'Click when Done' : 'Calibrate Radio';
    }
  }

  // ══════════════════════════════════════════════════
  //  3. ESC CALIBRATION UI
  // ══════════════════════════════════════════════════
  function buildEscDom() {
    const el = document.getElementById('cal-sub-esc');
    const wizardSteps = [
      { n: 1, name: '1. Preparation' },
      { n: 2, name: '2. Max Throttle' },
      { n: 3, name: '3. Power-Cycle' },
      { n: 4, name: '4. Min Throttle' },
      { n: 5, name: '5. Completion' },
    ].map((s) => `
      <div class="esc-step-box" id="esc-step-box-${s.n}">
        <div class="esc-step-num">Step ${s.n}</div>
        <div class="esc-step-name">${s.name}</div>
      </div>
    `).join('');

    el.innerHTML = `
      <div class="mp-head">
        <div>
          <div class="mp-title">ESC Calibration <span class="tag warn">SIMULATED</span></div>
          <div class="mp-sub">Simulated All-at-Once &amp; Manual ESC endpoint calibration workflow. No real motor output is generated.</div>
        </div>
        <div class="btn-row">
          <span class="tag" id="esc-status-tag">Idle</span>
        </div>
      </div>

      <div class="mp-alert danger" style="margin-bottom:14px;">
        <strong>SAFETY WARNING — REMOVE ALL PROPELLERS:</strong> Before ever performing ESC calibration on physical hardware, always remove all propellers and secure the frame.
        <em>(Notice: This screen is a frontend simulation only and never sends commands to ESCs or spins motors.)</em>
      </div>

      <div class="mp-grid-2" style="margin-bottom:14px;">
        <div class="mp-panel">
          <div class="mp-panel-head">
            <div class="mp-panel-title">ESC Protocol &amp; Method</div>
            <span class="tag info" id="esc-proto-tag">PWM / OneShot</span>
          </div>
          <div class="mp-grid-2">
            <div class="mp-field">
              <label class="mp-label" for="esc-protocol-sel">ESC Signal Type</label>
              <select class="mp-select" id="esc-protocol-sel" onchange="window.NidarCalUI.escChangeProtocol(this.value)">
                <option value="pwm">PWM / OneShot (Analog Endpoints)</option>
                <option value="dshot">DShot / DroneCAN (Digital — No Calibration)</option>
              </select>
            </div>
            <div class="mp-field">
              <label class="mp-label" for="esc-method-sel">Calibration Method</label>
              <select class="mp-select" id="esc-method-sel" onchange="window.NidarCalUI.escChangeMethod(this.value)">
                <option value="all_at_once">A. All-at-Once ESC Calibration</option>
                <option value="manual">B. Manual ESC Calibration</option>
              </select>
            </div>
          </div>
          <div class="mp-alert info" id="esc-protocol-note">
            <strong>PWM / OneShot:</strong> Analog ESCs require high/low PWM endpoint calibration (typically 1000–2000 µs).
          </div>
        </div>

        <div class="mp-panel">
          <div class="mp-panel-head">
            <div class="mp-panel-title">Calibration Progress</div>
            <span class="tag" id="esc-pct-tag">0%</span>
          </div>
          <div class="progress-track">
            <div class="progress-fill" id="esc-progress-bar"></div>
          </div>
          <div class="mp-alert" id="esc-result-banner">Idle — select protocol/method and follow instructions below.</div>
        </div>
      </div>

      <!-- Motor/ESC Channel Indicators -->
      <div class="mp-panel" style="margin-bottom:14px;">
        <div class="mp-panel-head">
          <div class="mp-panel-title">Motor / ESC Channel Indicators (Simulated)</div>
          <span class="tag warn">No Hardware Output</span>
        </div>
        <div class="esc-channels-grid" id="esc-channels-grid"></div>
      </div>

      <!-- Method A: All-at-Once Wizard -->
      <div class="mp-panel" id="esc-panel-all">
        <div class="mp-panel-head">
          <div class="mp-panel-title">A. All-at-Once ESC Calibration Wizard</div>
          <button class="btn danger" id="btn-esc-cancel" onclick="window.NidarCalUI.escCancel()">Cancel / Reset</button>
        </div>
        <div class="esc-steps">${wizardSteps}</div>
        <div id="esc-wizard-body"></div>
      </div>

      <!-- Method B: Manual Calibration -->
      <div class="mp-panel" id="esc-panel-manual" style="display:none;">
        <div class="mp-panel-head">
          <div class="mp-panel-title">B. Manual Individual ESC Calibration</div>
          <button class="btn danger" onclick="window.NidarCalUI.escCancel()">Reset All ESCs</button>
        </div>
        <div id="esc-manual-body"></div>
      </div>
    `;
  }

  function updateEscDom(snap) {
    const e = snap.esc;
    const isDshot = e.protocol === 'dshot';

    document.getElementById('esc-protocol-sel').value = e.protocol;
    document.getElementById('esc-method-sel').value = e.method;

    const protoTag = document.getElementById('esc-proto-tag');
    const protoNote = document.getElementById('esc-protocol-note');
    if (isDshot) {
      protoTag.textContent = 'DShot / CAN';
      protoTag.className = 'tag warn';
      protoNote.className = 'mp-alert warn';
      protoNote.innerHTML = '<strong>DShot / DroneCAN Not Applicable:</strong> Digital ESC protocols transmit exact numeric throttle frames and do <strong>not</strong> use analog PWM endpoint calibration.';
    } else {
      protoTag.textContent = 'PWM / OneShot';
      protoTag.className = 'tag info';
      protoNote.className = 'mp-alert info';
      protoNote.innerHTML = '<strong>PWM / OneShot:</strong> Analog ESCs learn throttle endpoints (e.g. 2000 µs max → 1000 µs min) during calibration.';
    }

    const stTag = document.getElementById('esc-status-tag');
    const stMap = {
      idle: ['Idle', 'tag'],
      in_progress: ['Calibrating (Sim)', 'tag warn'],
      completed: ['Completed (Sim)', 'tag ok'],
      cancelled: ['Cancelled', 'tag danger'],
      not_applicable: ['N/A (DShot/CAN)', 'tag warn'],
    };
    const [stLbl, stCls] = stMap[e.status] || stMap.idle;
    stTag.textContent = stLbl;
    stTag.className = stCls;

    document.getElementById('esc-pct-tag').textContent = `${e.progress}%`;
    document.getElementById('esc-progress-bar').style.width = `${e.progress}%`;
    document.getElementById('esc-result-banner').textContent =
      e.resultMessage || 'Idle — acknowledge propeller removal to begin simulated ESC calibration.';

    // Motor/ESC channel indicators (only re-render on state change to avoid 20Hz DOM thrashing)
    const chKey = `${isDshot}|${e.method}|${e.selectedChannel}|` + e.channels.map((c) => `${c.status}:${c.pwm}:${c.calibrated}`).join(',');
    if (chKey !== lastEscChKey) {
      lastEscChKey = chKey;
      document.getElementById('esc-channels-grid').innerHTML = e.channels.map((ch) => `
        <div class="esc-ch-tile ${e.method === 'manual' && e.selectedChannel === ch.id ? 'selected' : ''}"
             onclick="window.NidarCalUI.escSelectChannel(${ch.id})">
          <div style="display:flex;justify-content:space-between;align-items:center;">
            <strong style="font-size:12px;color:#fff">${ch.label}</strong>
            <span class="tag ${ch.calibrated ? 'ok' : ''}">${isDshot ? 'DShot' : `${ch.pwm} µs`}</span>
          </div>
          <div style="font-size:11px;color:var(--muted)">Status: <strong style="color:var(--text)">${isDshot ? 'Digital Protocol (No Cal)' : ch.status}</strong></div>
        </div>
      `).join('');
    }

    // Show Method A or B
    document.getElementById('esc-panel-all').style.display = e.method === 'all_at_once' ? 'flex' : 'none';
    document.getElementById('esc-panel-manual').style.display = e.method === 'manual' ? 'flex' : 'none';

    for (let n = 1; n <= 5; n++) {
      const box = document.getElementById(`esc-step-box-${n}`);
      box.classList.remove('active', 'done');
      if (e.status === 'completed' || n < e.step) box.classList.add('done');
      else if (n === e.step && !isDshot) box.classList.add('active');
    }

    const wiz = document.getElementById('esc-wizard-body');
    const wizKey = `${isDshot}|${e.step}|${e.propsRemovedAck}|${e.status}`;
    if (wizKey !== lastEscWizKey) {
      lastEscWizKey = wizKey;
      if (isDshot) {
        wiz.innerHTML = `<div class="mp-alert warn">Switch <strong>ESC Signal Type</strong> back to <strong>PWM / OneShot</strong> to simulate analog endpoint calibration.</div>`;
      } else if (e.step === 1) {
        wiz.innerHTML = `
          <div class="mp-alert warn" style="margin-bottom:10px;">
            <strong>Step 1 — Preparation:</strong> Verify <strong>ALL PROPELLERS ARE REMOVED</strong>, transmitter is powered on with throttle stick ready, and flight battery is currently disconnected.
          </div>
          <label class="mp-switch" style="margin-bottom:12px;">
            <input type="checkbox" ${e.propsRemovedAck ? 'checked' : ''} onchange="window.NidarCalUI.escToggleAck(this.checked)" />
            <span>I confirm propellers are removed (safety acknowledgment for simulated workflow).</span>
          </label>
          <div class="btn-row">
            <button class="btn primary" ${e.propsRemovedAck ? '' : 'disabled'} onclick="window.NidarCalUI.escStartAll()">Start All-at-Once Calibration</button>
          </div>`;
      } else if (e.step === 2) {
        wiz.innerHTML = `
          <div class="mp-alert info" style="margin-bottom:10px;">
            <strong>Step 2 — Maximum Throttle:</strong> Simulated flight controller is armed in ESC-calibration mode outputting <strong>2000 µs (Max Throttle)</strong>.
          </div>
          <button class="btn primary" onclick="window.NidarCalUI.escWizardStep(3)">Continue to Power-Cycle</button>`;
      } else if (e.step === 3) {
        wiz.innerHTML = `
          <div class="mp-alert warn" style="margin-bottom:10px;">
            <strong>Step 3 — Power-Cycle Instructions:</strong> Disconnect and reconnect main battery power while throttle remains high. Wait for simulated ESC startup beeps + high-throttle confirmation tones.
          </div>
          <button class="btn primary" onclick="window.NidarCalUI.escWizardStep(4)">Simulate Battery Connected &amp; Beeps Heard</button>`;
      } else if (e.step === 4) {
        wiz.innerHTML = `
          <div class="mp-alert info" style="margin-bottom:10px;">
            <strong>Step 4 — Minimum Throttle:</strong> Lower throttle to minimum (<strong>1000 µs</strong>). ESCs will emit low-endpoint confirmation beeps and save range.
          </div>
          <button class="btn success" onclick="window.NidarCalUI.escWizardStep(5)">Simulate Min Throttle &amp; Complete</button>`;
      } else {
        wiz.innerHTML = `
          <div class="mp-alert ok" style="margin-bottom:10px;">
            <strong>Step 5 — Completion (Simulated):</strong> All 4 ESC channels completed simulated high/low endpoint calibration. Cycle power normally before flight.
          </div>
          <button class="btn" onclick="window.NidarCalUI.escCancel()">Run Again</button>`;
      }
    }

    const man = document.getElementById('esc-manual-body');
    const selCh = e.channels.find((c) => c.id === e.selectedChannel) || e.channels[0];
    const manKey = `${isDshot}|${e.selectedChannel}|${selCh.status}|${selCh.pwm}`;
    if (manKey !== lastEscManKey) {
      lastEscManKey = manKey;
      if (isDshot) {
        man.innerHTML = `<div class="mp-alert warn">Manual PWM endpoint calibration is not applicable for DShot / DroneCAN digital ESCs.</div>`;
      } else {
        man.innerHTML = `
          <div class="mp-alert info" style="margin-bottom:10px;">
            Select an individual ESC channel tile above (currently <strong>${selCh.label}</strong>) and follow direct receiver-channel calibration steps in simulation.
          </div>
          <div class="kv-grid two" style="margin-bottom:10px;">
            <div class="kv-box"><div class="kv-l">Selected Channel</div><div class="kv-v">${selCh.label}</div></div>
            <div class="kv-box"><div class="kv-l">Channel Status</div><div class="kv-v">${selCh.status} (${selCh.pwm} µs)</div></div>
          </div>
          <div class="btn-row">
            <button class="btn primary" onclick="window.NidarCalUI.escManualStep(${selCh.id}, 2000, 'Max Throttle (Sim)', false)">1. Apply Max (2000 µs)</button>
            <button class="btn success" onclick="window.NidarCalUI.escManualStep(${selCh.id}, 1000, 'Calibrated (Sim)', true)">2. Apply Min (1000 µs) &amp; Save</button>
          </div>`;
      }
    }
  }

  // ══════════════════════════════════════════════════
  //  4. FLIGHT MODES UI
  // ══════════════════════════════════════════════════
  function buildFlightModesDom() {
    const el = document.getElementById('cal-sub-flightmodes');
    const modeOptions = sim().ARDUPILOT_FLIGHT_MODES.map((m) => `<option value="${m}">${m}</option>`).join('');

    const rowsHtml = sim().FLIGHT_MODE_RANGES.map((r) => `
      <div class="fm-row" id="fm-row-${r.pos}">
        <strong style="font-size:12px;color:#fff">Flight Mode ${r.pos}</strong>
        <code style="font-size:11.5px;color:var(--accent)">${r.param}</code>
        <select class="mp-select" id="fm-sel-${r.pos}" onchange="window.NidarCalUI.fmEditMode(${r.pos - 1}, this.value)">
          ${modeOptions}
        </select>
        <span style="font-family:monospace;font-size:11.5px;color:var(--muted)">${r.label}</span>
        <span class="tag" id="fm-state-${r.pos}">Inactive</span>
      </div>
    `).join('');

    const visHtml = sim().FLIGHT_MODE_RANGES.map((r) => `
      <div class="fm-vis-card" id="fm-vis-${r.pos}" onclick="window.NidarCalUI.fmSetSliderPwm(${r.samplePwm})" style="cursor:pointer" title="Click to simulate PWM ${r.samplePwm} µs">
        <div class="fm-vis-pos">Pos ${r.pos} (${r.param})</div>
        <div class="fm-vis-mode" id="fm-vis-mode-${r.pos}">Stabilize</div>
        <div class="fm-vis-rng">${r.label}</div>
      </div>
    `).join('');

    el.innerHTML = `
      <div class="mp-head">
        <div>
          <div class="mp-title">Flight Modes <span class="tag warn">SIMULATED</span></div>
          <div class="mp-sub">Configure ArduCopter FLTMODE1–FLTMODE6 switch slots and FLTMODE_CH channel mapping.</div>
        </div>
        <div class="btn-row">
          <button class="btn" onclick="window.NidarCalUI.fmRead()">Read Modes</button>
          <button class="btn primary" onclick="window.NidarCalUI.fmSave()">Save Modes</button>
          <button class="btn danger" onclick="window.NidarCalUI.fmReset()">Reset</button>
        </div>
      </div>

      <div class="mp-panel">
        <div class="mp-panel-head">
          <div class="mp-panel-title">Flight Mode Channel &amp; Simulated Switch Visualization</div>
          <span class="tag ok" id="fm-active-badge">Active: Stabilize (Pos 1)</span>
        </div>

        <div class="mp-grid-2" style="align-items:end;">
          <div class="mp-field">
            <label class="mp-label" for="fm-ch-sel">FLTMODE_CH — Flight Mode Channel</label>
            <select class="mp-select" id="fm-ch-sel" onchange="window.NidarCalUI.fmChangeChannel(Number(this.value))">
              <option value="5">Channel 5 (Default)</option>
              <option value="6">Channel 6</option>
              <option value="7">Channel 7</option>
              <option value="8">Channel 8</option>
            </select>
          </div>
          <div class="mp-field">
            <div class="mp-label">
              Simulated RC Channel <span id="fm-ch-num-lbl">5</span> PWM
              <span style="margin-left:auto;font-family:monospace;color:var(--accent2)" id="fm-pwm-lbl">1165 µs</span>
            </div>
            <input type="range" class="mp-range" id="fm-pwm-slider" min="950" max="2050" step="5" value="1165"
              oninput="window.NidarCalUI.fmSetSliderPwm(Number(this.value))" />
          </div>
        </div>

        <div class="fm-visual-strip">${visHtml}</div>
      </div>

      <div class="mp-panel">
        <div class="mp-panel-head">
          <div class="mp-panel-title">Flight Mode Parameter Mapping (FLTMODE1 – FLTMODE6)</div>
          <span class="tag info" id="fm-saved-tag">Not saved yet</span>
        </div>
        <div class="fm-list">${rowsHtml}</div>
      </div>
    `;
  }

  function updateFlightModesDom(snap) {
    if (!fmDraft) {
      fmDraft = {
        fltmodeCh: snap.flightModes.fltmodeCh,
        modes: snap.flightModes.modes.slice(),
      };
    }

    const activePos = snap.flightModes.activePosition;
    const activePwm = snap.rc.channels[fmDraft.fltmodeCh - 1].pwm;

    // Resolve live mode preview from draft
    let draftPos = 1;
    for (const r of sim().FLIGHT_MODE_RANGES) {
      if (activePwm >= r.min && activePwm <= r.max) { draftPos = r.pos; break; }
    }
    const activeModeName = fmDraft.modes[draftPos - 1] || 'Stabilize';

    document.getElementById('fm-ch-sel').value = String(fmDraft.fltmodeCh);
    document.getElementById('fm-ch-num-lbl').textContent = String(fmDraft.fltmodeCh);
    document.getElementById('fm-pwm-lbl').textContent = `${activePwm} µs`;
    const slider = document.getElementById('fm-pwm-slider');
    if (document.activeElement !== slider) slider.value = activePwm;

    document.getElementById('fm-active-badge').textContent = `Active: ${activeModeName} (Pos ${draftPos} • ${activePwm} µs)`;
    document.getElementById('fm-saved-tag').textContent = snap.flightModes.savedAt
      ? `Saved ${snap.flightModes.savedAt} (Sim)`
      : 'Frontend Draft';

    sim().FLIGHT_MODE_RANGES.forEach((r, idx) => {
      const modeName = fmDraft.modes[idx];
      const isAct = r.pos === draftPos;
      const sel = document.getElementById(`fm-sel-${r.pos}`);
      if (document.activeElement !== sel) sel.value = modeName;

      document.getElementById(`fm-row-${r.pos}`).classList.toggle('active', isAct);
      const st = document.getElementById(`fm-state-${r.pos}`);
      st.textContent = isAct ? 'ACTIVE' : 'Inactive';
      st.className = `tag ${isAct ? 'ok' : ''}`;

      document.getElementById(`fm-vis-${r.pos}`).classList.toggle('active', isAct);
      document.getElementById(`fm-vis-mode-${r.pos}`).textContent = modeName;
    });
  }

  // ══════════════════════════════════════════════════
  //  5. FAILSAFE UI
  // ══════════════════════════════════════════════════
  function buildFailsafeDom() {
    const el = document.getElementById('cal-sub-failsafe');

    el.innerHTML = `
      <div class="mp-head">
        <div>
          <div class="mp-title">FailSafe Configuration <span class="tag warn">SIMULATED</span></div>
          <div class="mp-sub">Configure Radio, GCS, Battery, EKF, and Safety failsafes. Changes update frontend simulation state only.</div>
        </div>
        <div class="btn-row">
          <button class="btn" onclick="window.NidarCalUI.fsRead()">Read Parameters</button>
          <button class="btn primary" onclick="window.NidarCalUI.fsSave()">Save Changes</button>
          <button class="btn danger" onclick="window.NidarCalUI.fsReset()">Reset Changes</button>
          <select class="mp-select" id="fs-test-scenario" onchange="window.NidarCalUI.fsSelectScenario(this.value)" title="Select simulation test scenario">
            <option value="batt_low">Scenario: Low Battery</option>
            <option value="batt_crit">Scenario: Critical Battery</option>
            <option value="radio_loss">Scenario: RC Radio Loss</option>
            <option value="gcs_loss">Scenario: GCS Heartbeat Loss</option>
            <option value="ekf_fault">Scenario: EKF Fault</option>
            <option value="fence_breach">Scenario: Geofence Breach</option>
            <option value="normal">Scenario: All Nominal</option>
          </select>
          <button class="btn success" onclick="window.NidarCalUI.fsRunTest()">Test Simulation</button>
        </div>
      </div>

      <!-- F. FAILSAFE SUMMARY -->
      <div class="mp-panel">
        <div class="mp-panel-head">
          <div class="mp-panel-title">Failsafe Summary (Live Simulation State)</div>
          <span class="tag info" id="fs-saved-tag">Simulated State Only — Not Hardware</span>
        </div>
        <div class="fs-summary-grid">
          <div class="fs-sum-card" id="fs-sum-radio"><div class="fs-dot-row"><span class="fs-dot" id="fs-dot-radio"></span>Radio Failsafe</div><div class="card-desc" id="fs-txt-radio">--</div></div>
          <div class="fs-sum-card" id="fs-sum-gcs"><div class="fs-dot-row"><span class="fs-dot" id="fs-dot-gcs"></span>GCS Failsafe</div><div class="card-desc" id="fs-txt-gcs">--</div></div>
          <div class="fs-sum-card" id="fs-sum-battery"><div class="fs-dot-row"><span class="fs-dot" id="fs-dot-battery"></span>Battery Failsafe</div><div class="card-desc" id="fs-txt-battery">--</div></div>
          <div class="fs-sum-card" id="fs-sum-ekf"><div class="fs-dot-row"><span class="fs-dot" id="fs-dot-ekf"></span>EKF Failsafe</div><div class="card-desc" id="fs-txt-ekf">--</div></div>
          <div class="fs-sum-card" id="fs-sum-additional"><div class="fs-dot-row"><span class="fs-dot" id="fs-dot-additional"></span>Crash / Terrain / Fence</div><div class="card-desc" id="fs-txt-additional">--</div></div>
        </div>
      </div>

      <div class="mp-grid-2" style="margin-top:14px;">
        <!-- A. RADIO FAILSAFE -->
        <div class="mp-panel">
          <div class="mp-panel-head">
            <div class="mp-panel-title">A. Radio Failsafe</div>
            <span class="tag" id="fs-radio-badge">--</span>
          </div>
          <div class="mp-grid-2">
            <label class="mp-switch">
              <input type="checkbox" id="fs-radio-en" onchange="window.NidarCalUI.fsPatch('radio','enabled',this.checked)" />
              <span>Enable Radio Failsafe</span>
            </label>
            <label class="mp-switch">
              <input type="checkbox" id="fs-radio-sig" onchange="window.NidarCalUI.fsPatch('radio','signalConnected',this.checked)" />
              <span>Sim RC Signal Connected</span>
            </label>
          </div>
          <div class="mp-grid-2">
            <div class="mp-field">
              <label class="mp-label" for="fs-radio-thr">PWM Failsafe Threshold (FS_THR_VALUE)</label>
              <input type="number" class="mp-input" id="fs-radio-thr" min="800" max="1200"
                oninput="window.NidarCalUI.fsPatch('radio','thresholdPwm',Number(this.value))" />
            </div>
            <div class="mp-field">
              <label class="mp-label" for="fs-radio-act">Failsafe Action</label>
              <select class="mp-select" id="fs-radio-act" onchange="window.NidarCalUI.fsPatch('radio','action',this.value)">
                <option value="Disabled">Disabled</option>
                <option value="RTL">RTL</option>
                <option value="Land">Land</option>
                <option value="SmartRTL">SmartRTL</option>
                <option value="Continue with Auto">Continue with Auto</option>
              </select>
            </div>
          </div>
          <div class="mp-field">
            <div class="mp-label">Sim Throttle CH3 PWM <span style="margin-left:auto;font-family:monospace;color:var(--text)" id="fs-thr-cur">1000 µs</span></div>
            <input type="range" class="mp-range" id="fs-thr-slider" min="880" max="2000" step="5"
              oninput="window.NidarCalUI.radioSetChannel(3, Number(this.value))" />
          </div>
        </div>

        <!-- B. GCS FAILSAFE -->
        <div class="mp-panel">
          <div class="mp-panel-head">
            <div class="mp-panel-title">B. GCS Failsafe</div>
            <span class="tag" id="fs-gcs-badge">--</span>
          </div>
          <div class="mp-grid-2">
            <label class="mp-switch">
              <input type="checkbox" id="fs-gcs-en" onchange="window.NidarCalUI.fsPatch('gcs','enabled',this.checked)" />
              <span>Enable GCS Failsafe</span>
            </label>
            <label class="mp-switch">
              <input type="checkbox" id="fs-gcs-conn" onchange="window.NidarCalUI.fsPatch('gcs','connected',this.checked)" />
              <span>Sim GCS Heartbeat Active</span>
            </label>
          </div>
          <div class="mp-grid-2">
            <div class="mp-field">
              <label class="mp-label" for="fs-gcs-timeout">GCS Timeout (sec)</label>
              <input type="number" class="mp-input" id="fs-gcs-timeout" min="1" max="60" step="1"
                oninput="window.NidarCalUI.fsPatch('gcs','timeoutSec',Number(this.value))" />
            </div>
            <div class="mp-field">
              <label class="mp-label" for="fs-gcs-act">Failsafe Action</label>
              <select class="mp-select" id="fs-gcs-act" onchange="window.NidarCalUI.fsPatch('gcs','action',this.value)">
                <option value="Disabled">Disabled</option>
                <option value="RTL">RTL</option>
                <option value="Land">Land</option>
                <option value="SmartRTL">SmartRTL</option>
                <option value="Continue with Auto">Continue with Auto</option>
              </select>
            </div>
          </div>
          <div class="kv-grid two">
            <div class="kv-box"><div class="kv-l">Connection Status</div><div class="kv-v" id="fs-gcs-conn-txt">Connected (Sim)</div></div>
            <div class="kv-box"><div class="kv-l">Last Heartbeat Age</div><div class="kv-v" id="fs-gcs-hb-txt">0.2 s</div></div>
          </div>
        </div>
      </div>

      <!-- C. BATTERY FAILSAFE -->
      <div class="mp-panel" style="margin-top:14px;">
        <div class="mp-panel-head">
          <div class="mp-panel-title">C. Battery Failsafe</div>
          <span class="tag" id="fs-batt-badge">Normal</span>
        </div>
        <div class="mp-grid-3">
          <div class="mp-field">
            <label class="mp-label" for="fs-batt-lv">Low Voltage (V)</label>
            <input type="number" step="0.1" class="mp-input" id="fs-batt-lv" oninput="window.NidarCalUI.fsPatch('battery','lowVolt',Number(this.value))" />
          </div>
          <div class="mp-field">
            <label class="mp-label" for="fs-batt-lm">Low Capacity (mAh)</label>
            <input type="number" step="50" class="mp-input" id="fs-batt-lm" oninput="window.NidarCalUI.fsPatch('battery','lowMah',Number(this.value))" />
          </div>
          <div class="mp-field">
            <label class="mp-label" for="fs-batt-la">Low Battery Action</label>
            <select class="mp-select" id="fs-batt-la" onchange="window.NidarCalUI.fsPatch('battery','lowAction',this.value)">
              <option value="None">None</option><option value="RTL">RTL</option><option value="Land">Land</option><option value="SmartRTL">SmartRTL</option>
            </select>
          </div>
          <div class="mp-field">
            <label class="mp-label" for="fs-batt-cv">Critical Voltage (V)</label>
            <input type="number" step="0.1" class="mp-input" id="fs-batt-cv" oninput="window.NidarCalUI.fsPatch('battery','critVolt',Number(this.value))" />
          </div>
          <div class="mp-field">
            <label class="mp-label" for="fs-batt-cm">Critical Capacity (mAh)</label>
            <input type="number" step="50" class="mp-input" id="fs-batt-cm" oninput="window.NidarCalUI.fsPatch('battery','critMah',Number(this.value))" />
          </div>
          <div class="mp-field">
            <label class="mp-label" for="fs-batt-ca">Critical Battery Action</label>
            <select class="mp-select" id="fs-batt-ca" onchange="window.NidarCalUI.fsPatch('battery','critAction',this.value)">
              <option value="None">None</option><option value="Land">Land</option><option value="RTL">RTL</option><option value="Terminate">Terminate</option>
            </select>
          </div>
        </div>

        <div class="mp-grid-2" style="align-items:center;">
          <div class="mp-field">
            <div class="mp-label">Simulated Voltage <span style="margin-left:auto;font-family:monospace;color:var(--text)" id="fs-sim-v-lbl">11.80 V</span></div>
            <input type="range" class="mp-range" id="fs-sim-v-slider" min="9.0" max="12.6" step="0.05"
              oninput="window.NidarCalUI.fsPatch('battery','simVolt',Number(this.value))" />
          </div>
          <div class="mp-field">
            <div class="mp-label">Simulated Remaining Capacity <span style="margin-left:auto;font-family:monospace;color:var(--text)" id="fs-sim-m-lbl">2350 mAh</span></div>
            <input type="range" class="mp-range" id="fs-sim-m-slider" min="0" max="3000" step="25"
              oninput="window.NidarCalUI.fsPatch('battery','simMah',Number(this.value))" />
          </div>
        </div>
        <div class="btn-row">
          <span style="font-size:11.5px;color:var(--muted)">Quick Battery State Test:</span>
          <button class="btn success" onclick="window.NidarCalUI.fsRunQuickScenario('normal')">Normal</button>
          <button class="btn" onclick="window.NidarCalUI.fsRunQuickScenario('batt_low')">Low Battery Warning</button>
          <button class="btn danger" onclick="window.NidarCalUI.fsRunQuickScenario('batt_crit')">Critical Battery Warning</button>
        </div>
      </div>

      <div class="mp-grid-2" style="margin-top:14px;">
        <!-- D. EKF FAILSAFE -->
        <div class="mp-panel">
          <div class="mp-panel-head">
            <div class="mp-panel-title">D. EKF Failsafe</div>
            <span class="tag" id="fs-ekf-badge">Healthy</span>
          </div>
          <label class="mp-switch">
            <input type="checkbox" id="fs-ekf-en" onchange="window.NidarCalUI.fsPatch('ekf','enabled',this.checked)" />
            <span>Enable EKF Failsafe</span>
          </label>
          <div class="mp-grid-2">
            <div class="mp-field">
              <label class="mp-label" for="fs-ekf-thr">EKF Threshold (FS_EKF_THRESH)</label>
              <input type="number" step="0.05" min="0.2" max="2.0" class="mp-input" id="fs-ekf-thr"
                oninput="window.NidarCalUI.fsPatch('ekf','threshold',Number(this.value))" />
            </div>
            <div class="mp-field">
              <label class="mp-label" for="fs-ekf-act">EKF Failsafe Action</label>
              <select class="mp-select" id="fs-ekf-act" onchange="window.NidarCalUI.fsPatch('ekf','action',this.value)">
                <option value="Land">Land</option><option value="AltHold">AltHold</option><option value="Terminate">Terminate</option>
              </select>
            </div>
          </div>
          <div class="mp-field">
            <div class="mp-label">Simulated EKF Variance <span style="margin-left:auto;font-family:monospace;color:var(--text)" id="fs-ekf-var-lbl">0.16</span></div>
            <input type="range" class="mp-range" id="fs-ekf-var-slider" min="0.05" max="1.5" step="0.02"
              oninput="window.NidarCalUI.fsPatch('ekf','simVariance',Number(this.value))" />
          </div>
        </div>

        <!-- E. ADDITIONAL FAILSAFE OPTIONS -->
        <div class="mp-panel">
          <div class="mp-panel-head">
            <div class="mp-panel-title">E. Additional Failsafe Options</div>
            <span class="tag" id="fs-add-badge">Nominal</span>
          </div>
          <div class="mp-grid-2" style="align-items:center;">
            <label class="mp-switch"><input type="checkbox" id="fs-crash-en" onchange="window.NidarCalUI.fsPatchAdd('crash','enabled',this.checked)" /><span>Crash Failsafe</span></label>
            <label class="mp-switch"><input type="checkbox" id="fs-crash-trig" onchange="window.NidarCalUI.fsPatchAdd('crash','simTriggered',this.checked)" /><span>Sim Crash Detected</span></label>
          </div>
          <div class="mp-grid-2" style="align-items:center;">
            <label class="mp-switch"><input type="checkbox" id="fs-terr-en" onchange="window.NidarCalUI.fsPatchAdd('terrain','enabled',this.checked)" /><span>Terrain Failsafe</span></label>
            <label class="mp-switch"><input type="checkbox" id="fs-terr-trig" onchange="window.NidarCalUI.fsPatchAdd('terrain','simTriggered',this.checked)" /><span>Sim Terrain Fault</span></label>
          </div>
          <div class="mp-grid-2" style="align-items:center;">
            <label class="mp-switch"><input type="checkbox" id="fs-fence-en" onchange="window.NidarCalUI.fsPatchAdd('fence','enabled',this.checked)" /><span>Geofence Failsafe</span></label>
            <label class="mp-switch"><input type="checkbox" id="fs-fence-trig" onchange="window.NidarCalUI.fsPatchAdd('fence','simBreached',this.checked)" /><span>Sim Fence Breach</span></label>
          </div>
          <div class="mp-grid-3">
            <div class="mp-field">
              <label class="mp-label" for="fs-fence-act">Fence Action</label>
              <select class="mp-select" id="fs-fence-act" onchange="window.NidarCalUI.fsPatchAdd('fence','action',this.value)">
                <option value="RTL_OR_LAND">RTL or Land</option><option value="Report">Report Only</option><option value="Brake">Brake</option>
              </select>
            </div>
            <div class="mp-field">
              <label class="mp-label" for="fs-fence-alt">Max Alt (m)</label>
              <input type="number" class="mp-input" id="fs-fence-alt" oninput="window.NidarCalUI.fsPatchAdd('fence','maxAltM',Number(this.value))" />
            </div>
            <div class="mp-field">
              <label class="mp-label" for="fs-fence-rad">Max Radius (m)</label>
              <input type="number" class="mp-input" id="fs-fence-rad" oninput="window.NidarCalUI.fsPatchAdd('fence','maxRadiusM',Number(this.value))" />
            </div>
          </div>
        </div>
      </div>
    `;
  }

  function setInputVal(id, val) {
    const el = document.getElementById(id);
    if (el && document.activeElement !== el) el.value = val;
  }

  function updateFailsafeDom(snap) {
    const fs = snap.failsafe;
    const thrPwm = snap.rc.channels[2].pwm;
    const s = fs.summary;

    const mapCard = (key, st) => {
      const card = document.getElementById(`fs-sum-${key}`);
      const dot = document.getElementById(`fs-dot-${key}`);
      const txt = document.getElementById(`fs-txt-${key}`);
      if (card) card.className = `fs-sum-card ${st.level}`;
      if (dot) dot.className = `fs-dot ${st.level}`;
      if (txt) txt.textContent = st.text;
    };
    mapCard('radio', s.radio);
    mapCard('gcs', s.gcs);
    mapCard('battery', s.battery);
    mapCard('ekf', s.ekf);
    mapCard('additional', s.additional);

    document.getElementById('fs-saved-tag').textContent = fs.savedAt
      ? `Saved to Sim State (${fs.savedAt}) — Not Hardware`
      : 'Simulated State Only — Not Hardware';

    // Radio
    document.getElementById('fs-radio-en').checked = fs.radio.enabled;
    document.getElementById('fs-radio-sig').checked = fs.radio.signalConnected;
    setInputVal('fs-radio-thr', fs.radio.thresholdPwm);
    setInputVal('fs-radio-act', fs.radio.action);
    setInputVal('fs-thr-slider', thrPwm);
    document.getElementById('fs-thr-cur').textContent = `${thrPwm} µs`;
    const rBadge = document.getElementById('fs-radio-badge');
    rBadge.textContent = s.radio.level === 'danger' ? 'Triggered' : fs.radio.enabled ? 'Signal OK' : 'Disabled';
    rBadge.className = `tag ${s.radio.level === 'danger' ? 'danger' : fs.radio.enabled ? 'ok' : ''}`;

    // GCS
    document.getElementById('fs-gcs-en').checked = fs.gcs.enabled;
    document.getElementById('fs-gcs-conn').checked = fs.gcs.connected;
    setInputVal('fs-gcs-timeout', fs.gcs.timeoutSec);
    setInputVal('fs-gcs-act', fs.gcs.action);
    document.getElementById('fs-gcs-conn-txt').textContent = fs.gcs.connected ? 'Connected (Sim)' : 'Disconnected (Sim)';
    document.getElementById('fs-gcs-hb-txt').textContent = `${fs.gcs.lastHeartbeatSec.toFixed(1)} s`;
    const gBadge = document.getElementById('fs-gcs-badge');
    gBadge.textContent = s.gcs.level === 'danger' ? 'Triggered' : s.gcs.level === 'warn' ? 'Delayed' : fs.gcs.enabled ? 'Active' : 'Disabled';
    gBadge.className = `tag ${s.gcs.level === 'muted' ? '' : s.gcs.level}`;

    // Battery
    setInputVal('fs-batt-lv', fs.battery.lowVolt);
    setInputVal('fs-batt-lm', fs.battery.lowMah);
    setInputVal('fs-batt-la', fs.battery.lowAction);
    setInputVal('fs-batt-cv', fs.battery.critVolt);
    setInputVal('fs-batt-cm', fs.battery.critMah);
    setInputVal('fs-batt-ca', fs.battery.critAction);
    setInputVal('fs-sim-v-slider', fs.battery.simVolt);
    setInputVal('fs-sim-m-slider', fs.battery.simMah);
    document.getElementById('fs-sim-v-lbl').textContent = `${fs.battery.simVolt.toFixed(2)} V`;
    document.getElementById('fs-sim-m-lbl').textContent = `${Math.round(fs.battery.simMah)} mAh`;
    const bBadge = document.getElementById('fs-batt-badge');
    bBadge.textContent = s.battery.level === 'danger' ? 'Critical Warning' : s.battery.level === 'warn' ? 'Low Warning' : 'Normal';
    bBadge.className = `tag ${s.battery.level}`;

    // EKF
    document.getElementById('fs-ekf-en').checked = fs.ekf.enabled;
    setInputVal('fs-ekf-thr', fs.ekf.threshold);
    setInputVal('fs-ekf-act', fs.ekf.action);
    setInputVal('fs-ekf-var-slider', fs.ekf.simVariance);
    document.getElementById('fs-ekf-var-lbl').textContent = fs.ekf.simVariance.toFixed(2);
    const eBadge = document.getElementById('fs-ekf-badge');
    eBadge.textContent = s.ekf.level === 'danger' ? 'Fault Triggered' : s.ekf.level === 'warn' ? 'Elevated' : fs.ekf.enabled ? 'Healthy' : 'Disabled';
    eBadge.className = `tag ${s.ekf.level === 'muted' ? '' : s.ekf.level}`;

    // Additional
    document.getElementById('fs-crash-en').checked = fs.additional.crash.enabled;
    document.getElementById('fs-crash-trig').checked = fs.additional.crash.simTriggered;
    document.getElementById('fs-terr-en').checked = fs.additional.terrain.enabled;
    document.getElementById('fs-terr-trig').checked = fs.additional.terrain.simTriggered;
    document.getElementById('fs-fence-en').checked = fs.additional.fence.enabled;
    document.getElementById('fs-fence-trig').checked = fs.additional.fence.simBreached;
    setInputVal('fs-fence-act', fs.additional.fence.action);
    setInputVal('fs-fence-alt', fs.additional.fence.maxAltM);
    setInputVal('fs-fence-rad', fs.additional.fence.maxRadiusM);
    const aBadge = document.getElementById('fs-add-badge');
    aBadge.textContent = s.additional.level === 'danger' ? 'Triggered' : 'Nominal';
    aBadge.className = `tag ${s.additional.level === 'muted' ? '' : s.additional.level}`;
  }

  // ── Subnav Status Dots ──
  function updateSubnavDots(snap) {
    const dots = {
      accel: snap.accel.status === 'completed' ? 'ok' : snap.accel.status === 'in_progress' ? 'warn' : '',
      radio: snap.rc.calStatus === 'calibrated' ? 'ok' : snap.rc.calStatus === 'calibrating' ? 'warn' : '',
      esc: snap.esc.status === 'completed' ? 'ok' : snap.esc.status === 'in_progress' ? 'warn' : '',
      flightmodes: snap.flightModes.savedAt ? 'ok' : '',
      failsafe:
        Object.values(snap.failsafe.summary).some((x) => x.level === 'danger') ? 'danger' :
        Object.values(snap.failsafe.summary).some((x) => x.level === 'warn') ? 'warn' : 'ok',
    };
    Object.entries(dots).forEach(([k, cls]) => {
      const d = document.getElementById(`subnav-dot-${k}`);
      if (d) d.className = `cal-subnav-dot ${cls}`;
    });
  }

  function renderAll(snap) {
    if (!initialized) return;
    const pill = document.getElementById('sim-mode-pill');
    const toggle = document.getElementById('sim-global-toggle');
    if (pill) {
      pill.textContent = snap.simulationEnabled ? 'SIMULATION MODE' : 'SIM PAUSED';
      pill.classList.toggle('paused', !snap.simulationEnabled);
    }
    if (toggle) toggle.checked = snap.simulationEnabled;

    updateSubnavDots(snap);
    updateAccelDom(snap);
    updateRadioDom(snap);
    updateEscDom(snap);
    updateFlightModesDom(snap);
    updateFailsafeDom(snap);
  }

  // ── Public Controller API ──
  const CalUI = {
    onEnter() {
      if (!initialized) {
        mountShell();
        initialized = true;
        unsubSim = sim().subscribe(renderAll);
      } else {
        renderAll(sim().getState());
      }
    },

    selectSubpage(id) {
      activeSubpage = id;
      document.querySelectorAll('.cal-subnav-btn').forEach((b) => {
        b.classList.toggle('active', b.dataset.subpage === id);
      });
      document.querySelectorAll('.cal-subpage').forEach((p) => {
        p.classList.toggle('active', p.id === `cal-sub-${id}`);
      });
    },

    toggleSimulation(enabled) {
      sim().setSimulationEnabled(enabled);
      toast(enabled ? 'Simulation ticker resumed.' : 'Simulation ticker paused.', 'info');
    },

    closeConfirm,

    // Accel Actions
    async accelStart() {
      const res = await api().accel.start();
      trackEndpoint(res);
    },
    async accelConfirmPosition() {
      const cur = sim().getState().accel.stepIndex;
      const res = await api().accel.confirmPosition(cur);
      trackEndpoint(res);
      if (res.data.status === 'completed') {
        toast('Calibration successful', 'ok');
      }
    },
    async accelReset() {
      const res = await api().accel.reset();
      trackEndpoint(res);
      toast('Accelerometer calibration reset.', 'info');
    },

    // Radio Actions
    radioSetChannel(id, pwm) {
      sim().setRcChannelPwm(id, pwm);
    },
    radioSetConnected(connected) {
      sim().setRcTransmitterConnected(connected);
    },
    async radioPrimaryAction() {
      const rc = sim().getState().rc;
      if (rc.calStatus === 'calibrating') {
        const res = await api().radio.save();
        trackEndpoint(res);
        const chLines = res.data.channels
          .slice(0, 8)
          .map((c) => `CH${c.id} ${c.min} | ${c.max}`)
          .join('\n');
        const summaryText = [
          'Here are the detected radio options',
          'NOTE Channels not connected are displayed as 1500 +-2',
          'Normal values are around 1100 | 1900',
          'Channel:Min | Max',
          '--------------',
          chLines,
        ].join('\n');
        openConfirm(
          'Radio',
          `<pre class="mp-radio-summary">${summaryText}</pre>`,
          'OK',
          'mp-green-btn',
          () => {
            toast('Radio calibration completed (Static Simulation).', 'ok');
          },
          false
        );
      } else {
        openConfirm(
          'Radio Calibration',
          'Ensure your transmitter is on and receiver is powered and connected.<br/>Ensure your motor does not have power/no props!!!',
          'OK',
          'mp-green-btn',
          async () => {
            const res = await api().radio.start();
            trackEndpoint(res);
            toast('Radio calibration active — click "Click when Done" when finished.', 'info');
          },
          true
        );
      }
    },
    radioBindSpektrum(mode) {
      toast(`Spektrum ${mode} bind command (Static Simulation — no hardware connected).`, 'info');
    },
    async radioReset() {
      const res = await api().radio.reset();
      trackEndpoint(res);
      toast('Radio calibration reset to defaults.', 'info');
    },

    // ESC Actions
    escChangeProtocol(proto) {
      sim().setEscConfig({ protocol: proto });
    },
    escChangeMethod(method) {
      sim().setEscConfig({ method });
    },
    escToggleAck(ack) {
      sim().setEscConfig({ propsRemovedAck: ack });
    },
    escSelectChannel(id) {
      sim().setEscConfig({ selectedChannel: id });
    },
    async escStartAll() {
      const res = await api().esc.start('all_at_once', sim().getState().esc.protocol, true);
      trackEndpoint(res);
      toast('Simulated All-at-Once ESC calibration started (Step 2).', 'info');
    },
    async escWizardStep(nextStep) {
      const res = await api().esc.step(nextStep, {});
      trackEndpoint(res);
      if (nextStep === 5) toast('Simulated ESC calibration completed successfully.', 'ok');
    },
    async escManualStep(channelId, pwm, status, calibrated) {
      const res = await api().esc.step(0, { channelId, pwm, status, calibrated });
      trackEndpoint(res);
      toast(`ESC ${channelId} simulated: ${status}`, calibrated ? 'ok' : 'info');
    },
    async escCancel() {
      const res = await api().esc.cancel();
      trackEndpoint(res);
      toast('Simulated ESC calibration reset.', 'warn');
    },

    // Flight Modes Actions
    fmChangeChannel(ch) {
      fmDraft.fltmodeCh = ch;
      updateFlightModesDom(sim().getState());
    },
    fmEditMode(idx, modeName) {
      fmDraft.modes[idx] = modeName;
      updateFlightModesDom(sim().getState());
    },
    fmSetSliderPwm(pwm) {
      const ch = fmDraft ? fmDraft.fltmodeCh : sim().getState().flightModes.fltmodeCh;
      sim().setRcChannelPwm(ch, pwm);
    },
    async fmRead() {
      const res = await api().flightModes.getModes();
      trackEndpoint(res);
      fmDraft = { fltmodeCh: res.data.fltmodeCh, modes: res.data.modes.slice() };
      updateFlightModesDom(sim().getState());
      toast('Loaded mock flight modes configuration.', 'info');
    },
    async fmSave() {
      const res = await api().flightModes.saveModes({
        fltmodeCh: fmDraft.fltmodeCh,
        modes: fmDraft.modes.slice(),
      });
      trackEndpoint(res);
      toast('Flight modes saved to frontend simulation state.', 'ok');
    },
    fmReset() {
      const fm = sim().resetFlightModes();
      fmDraft = { fltmodeCh: fm.fltmodeCh, modes: fm.modes.slice() };
      toast('Flight modes reset to ArduCopter defaults.', 'warn');
    },

    // Failsafe Actions
    fsPatch(section, field, value) {
      sim().updateFailsafeConfig((fs) => {
        fs[section][field] = value;
      });
    },
    fsPatchAdd(section, field, value) {
      sim().updateFailsafeConfig((fs) => {
        fs.additional[section][field] = value;
      });
    },
    fsSelectScenario(val) {
      fsTestScenario = val;
    },
    async fsRead() {
      const res = await api().failsafe.getConfig();
      trackEndpoint(res);
      renderAll(sim().getState());
      toast('Loaded mock failsafe parameters into frontend state.', 'info');
    },
    async fsSave() {
      const s = sim().getState();
      const res = await api().failsafe.saveConfig({
        radio: s.failsafe.radio,
        gcs: s.failsafe.gcs,
        battery: s.failsafe.battery,
        ekf: s.failsafe.ekf,
        additional: s.failsafe.additional,
      });
      trackEndpoint(res);
      toast('Failsafe settings saved to frontend simulation state (not to hardware).', 'ok');
    },
    fsReset() {
      openConfirm(
        'Reset Failsafe Parameters',
        'Reset all simulated failsafe settings back to default mock values?',
        'Reset Changes',
        'btn danger',
        () => {
          sim().resetFailsafeConfig();
          toast('Failsafe configuration reset to simulated defaults.', 'warn');
        }
      );
    },
    async fsRunTest() {
      const res = await api().failsafe.testSimulation(fsTestScenario);
      trackEndpoint(res);
      toast(`Simulated failsafe scenario applied: ${fsTestScenario}`, 'warn');
    },
    async fsRunQuickScenario(scenario) {
      const res = await api().failsafe.testSimulation(scenario);
      trackEndpoint(res);
      toast(`Battery test state: ${scenario}`, scenario === 'normal' ? 'ok' : 'warn');
    },
  };

  global.NidarCalUI = CalUI;
})(window);
