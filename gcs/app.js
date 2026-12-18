/**
 * NIDAR 2026-27 — MISSION 2 : AIRMOUSE
 * Interactive Ground Control Station (GCS) Controller
 * Strictly driven by live WebSocket telemetry packets — zero hardcoded or
 * simulated dummy data.
 */

(() => {
  // =========================================================================
  // MISSION & TELEMETRY STATE
  // =========================================================================
  const createInitialTelemetryState = () => ({
    connected: false,
    wsUrl: 'ws://localhost:8765',
    wsSocket: null,
    phase: 'disconnected', // 'disconnected' | 'connecting' | 'preflight' | 'checking' | 'ready' | 'takeoff' | 'explore' | 'paused' | 'return' | 'landing' | 'landed' | 'emergency'
    phaseBeforeEmergency: 'preflight',
    armed: false,
    elapsedSeconds: null,
    estTimeLeftSeconds: null,
    selectedSurvivorId: null,
    batteryPct: null,
    voltage: null,
    batteryAh: null,
    altitude: null,
    speed: null,
    headingDeg: null,
    rssi: null,
    linkQuality: null,
    exploredArea: null,
    frontierCount: null,
    exitFound: null,
    cpuUsage: null,
    ramUsage: null,
    storageUsage: null,
    temperature: null,
    powerDraw: null,
    linkLatency: null,
    liveDronePose: null,
    mapGrid: null,
    mapCells: null,
    mapTrajectory: null,
    mapEntry: null,
    mapExit: null,
    frontCamUrl: '',
    frontCamMode: 'auto',
    frontCamUser: '',
    frontCamPass: '',
    frontCamStatus: null,
  });

  const state = createInitialTelemetryState();

  let survivors = [];
  let roadmapSteps = [];
  let systemModules = [];
  let missionLogs = [];

  function resetCollections() {
    survivors = [];
    roadmapSteps = [];
    systemModules = [];
    missionLogs = [];
  }

  // =========================================================================
  // FORMAT HELPERS
  // =========================================================================
  const pad2 = (n) => String(Math.floor(n)).padStart(2, '0');

  function formatHMS(totalSec) {
    if (typeof totalSec !== 'number' || Number.isNaN(totalSec)) return '--:--:--';
    const s = Math.max(0, Math.floor(totalSec));
    const h = Math.floor(s / 3600);
    const m = Math.floor((s % 3600) / 60);
    const sec = s % 60;
    return `${pad2(h)}:${pad2(m)}:${pad2(sec)}`;
  }

  function formatRealClock12h(date = new Date()) {
    const h24 = date.getHours();
    const m = date.getMinutes();
    const sec = date.getSeconds();
    const ampm = h24 >= 12 ? 'PM' : 'AM';
    const h12 = h24 % 12 || 12;
    return `${pad2(h12)}:${pad2(m)}:${pad2(sec)} ${ampm}`;
  }

  function formatRealTime24h(date = new Date()) {
    return `${pad2(date.getHours())}:${pad2(date.getMinutes())}:${pad2(date.getSeconds())}`;
  }

  function cardinalDirection(deg) {
    const dirs = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
    return dirs[Math.round((((deg % 360) + 360) % 360) / 45) % 8];
  }

  function updateSignalBars(containerId, activeCount) {
    const el = document.getElementById(containerId);
    if (!el) return;
    el.querySelectorAll('span').forEach((span, idx) => {
      span.classList.toggle('dim', idx >= activeCount);
    });
  }

  function escapeHtml(str) {
    return String(str)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;');
  }

  function getModuleIcon(name) {
    const upper = String(name || '').toUpperCase();
    if (upper.includes('MOTOR')) {
      return `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="3"/><path d="M12 2v4M12 18v4M2 12h4M18 12h4M4.9 4.9l2.8 2.8M16.3 16.3l2.8 2.8"/></svg>`;
    }
    if (upper.includes('CAMERA')) {
      return `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="2" y="6" width="14" height="12" rx="2"/><polygon points="22 8 16 12 22 16 22 8"/></svg>`;
    }
    if (upper.includes('LIDAR')) {
      return `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="9"/><line x1="12" y1="3" x2="12" y2="7"/><line x1="12" y1="17" x2="12" y2="21"/><line x1="3" y1="12" x2="7" y2="12"/><line x1="17" y1="12" x2="21" y2="12"/></svg>`;
    }
    if (upper.includes('BATTERY')) {
      return `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="2" y="7" width="18" height="10" rx="2"/><line x1="22" y1="11" x2="22" y2="13"/><line x1="6" y1="12" x2="10" y2="12"/></svg>`;
    }
    if (upper.includes('STORAGE')) {
      return `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><ellipse cx="12" cy="5" rx="9" ry="3"/><path d="M3 5v14c0 1.66 4 3 9 3s9-1.34 9-3V5"/><path d="M3 12c0 1.66 4 3 9 3s9-1.34 9-3"/></svg>`;
    }
    return `<svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="6" y="6" width="12" height="12" rx="2"/><path d="M9 1v3M15 1v3M9 20v3M15 20v3M1 9h3M1 15h3M20 9h3M20 15h3"/></svg>`;
  }

  // =========================================================================
  // RENDERERS FOR PANELS & GUIDED CONTROLS
  // =========================================================================
  function renderSurvivors() {
    const tbody = document.getElementById('survivorTableBody');
    tbody.innerHTML = '';

    if (survivors.length === 0) {
      const tr = document.createElement('tr');
      tr.innerHTML = `<td colspan="4" class="panel-empty-state" style="border-bottom:none; padding:18px 8px;">${
        state.connected ? 'No survivors detected yet' : 'Connect drone to receive survivor detections'
      }</td>`;
      tbody.appendChild(tr);
    } else {
      survivors.forEach((s) => {
        const tr = document.createElement('tr');
        if (state.selectedSurvivorId === s.id) tr.classList.add('selected');

        const isFound = Boolean(s.found);
        const statusLabel = escapeHtml(s.status || (isFound ? 'CONFIRMED' : 'SEARCHING'));
        const confHtml =
          typeof s.confidence === 'number'
            ? `<span class="conf-pill">${Math.round(s.confidence)}%</span>`
            : '<span style="color:var(--text-muted)">--</span>';
        const gridText = s.grid ? escapeHtml(s.grid) : '--';

        tr.innerHTML = `
          <td>
            <div class="surv-id-cell">
              <span class="surv-num ${isFound ? 'found' : 'missing'}">${escapeHtml(s.id)}</span>
              <span>${escapeHtml(s.name || `Survivor ${s.id}`)}</span>
            </div>
          </td>
          <td>${confHtml}</td>
          <td class="mono" style="color:${isFound ? 'var(--text-primary)' : 'var(--text-muted)'}">${gridText}</td>
          <td><span class="status-pill ${isFound ? 'confirmed' : 'not-found'}">${statusLabel}</span></td>
        `;

        tr.addEventListener('click', () => {
          if (!isFound || !state.connected) return;
          state.selectedSurvivorId = state.selectedSurvivorId === s.id ? null : s.id;
          renderSurvivors();
          if (window.mainMap) window.mainMap.selectSurvivor(state.selectedSurvivorId);
          if (window.fullMap) window.fullMap.selectSurvivor(state.selectedSurvivorId);
        });

        tbody.appendChild(tr);
      });
    }

    const foundCount = survivors.filter((s) => s.found).length;
    const statSurv = document.getElementById('statSurvivorsFound');
    statSurv.textContent = survivors.length > 0 ? `${foundCount}/${survivors.length}` : '0';
    statSurv.className = `map-stat-value mono ${foundCount > 0 ? 'amber' : ''}`;

    const fullContainer = document.getElementById('fullSurvivorsContent');
    if (fullContainer) {
      if (survivors.length === 0) {
        fullContainer.innerHTML = `<div class="panel-empty-state">${
          state.connected ? 'No survivor detections received from telemetry.' : 'Connect drone to view live survivor detections.'
        }</div>`;
      } else {
        fullContainer.innerHTML = `
          <table class="survivor-table" style="font-size: 13px;">
            <thead>
              <tr>
                <th>SURVIVOR ID</th>
                <th>CONFIDENCE</th>
                <th>GRID COORDINATES</th>
                <th>DETECTION METHOD</th>
                <th>STATUS</th>
              </tr>
            </thead>
            <tbody>
              ${survivors
                .map((s) => {
                  const isFound = Boolean(s.found);
                  const statusLabel = escapeHtml(s.status || (isFound ? 'CONFIRMED' : 'SEARCHING'));
                  return `
                    <tr>
                      <td>
                        <div class="surv-id-cell">
                          <span class="surv-num ${isFound ? 'found' : 'missing'}">${escapeHtml(s.id)}</span>
                          <span>${escapeHtml(s.name || `Survivor ${s.id}`)}</span>
                        </div>
                      </td>
                      <td>${typeof s.confidence === 'number' ? `<span class="conf-pill">${Math.round(s.confidence)}%</span>` : '--'}</td>
                      <td class="mono">${s.grid ? escapeHtml(s.grid) : '--'}</td>
                      <td style="color: var(--text-secondary)">${escapeHtml(s.method || '--')}</td>
                      <td><span class="status-pill ${isFound ? 'confirmed' : 'not-found'}">${statusLabel}</span></td>
                    </tr>`;
                })
                .join('')}
            </tbody>
          </table>
        `;
      }
    }
  }

  function renderRoadmap() {
    const container = document.getElementById('roadmapList');
    if (roadmapSteps.length === 0) {
      container.innerHTML = `<div class="panel-empty-state">${
        state.connected ? 'Awaiting mission roadmap from drone' : 'No active mission steps'
      }</div>`;
      return;
    }

    container.innerHTML = roadmapSteps
      .map(
        (step) => `
        <div class="roadmap-item">
          <div class="roadmap-step ${escapeHtml(step.cls || 'pending')}">
            <span class="step-num ${escapeHtml(step.cls || 'pending')}">${escapeHtml(step.num)}</span>
            <span>${escapeHtml(step.label)}</span>
          </div>
          <span class="step-status ${escapeHtml(step.cls || 'pending')}">${escapeHtml(step.status)}</span>
        </div>`
      )
      .join('');
  }

  function renderSystemStatus() {
    const grid = document.getElementById('sysStatusGrid');
    const fullGrid = document.getElementById('fullSystemContent');

    if (systemModules.length === 0) {
      const msg = `<div class="panel-empty-state" style="grid-column: 1 / -1;">${
        state.connected ? 'Awaiting hardware diagnostics' : 'Hardware offline — connect drone'
      }</div>`;
      grid.innerHTML = msg;
      if (fullGrid) fullGrid.innerHTML = `<div class="panel-empty-state">Awaiting hardware diagnostics from telemetry.</div>`;
      return;
    }

    const html = systemModules
      .map((m) => {
        const displayStatus = !state.connected
          ? 'OFFLINE'
          : state.phase === 'emergency' && String(m.name).toUpperCase().includes('MOTOR')
          ? 'HALTED'
          : String(m.status || 'UNKNOWN');
        const upper = displayStatus.toUpperCase();
        let statusCls = 'standby';
        if (upper === 'OK' || upper === 'NOMINAL') statusCls = '';
        else if (upper.includes('CHECK') || upper.includes('INIT')) statusCls = 'checking';
        else if (upper === 'WARN' || upper === 'DEGRADED') statusCls = 'warn';
        else if (upper === 'HALTED' || upper === 'OFFLINE' || upper === 'ERROR' || upper === 'FAIL') statusCls = 'err';

        return `
          <div class="sys-tile">
            <div class="sys-icon">${m.icon || getModuleIcon(m.name)}</div>
            <div class="sys-info">
              <span class="sys-name">${escapeHtml(m.name)}</span>
              <span class="sys-state ${statusCls}">${escapeHtml(displayStatus)}</span>
            </div>
          </div>`;
      })
      .join('');

    grid.innerHTML = html;
    if (fullGrid) {
      fullGrid.innerHTML = `<div class="sys-status-grid" style="grid-template-columns: repeat(4, 1fr); gap: 12px;">${html}</div>`;
    }
  }

  function renderTelemetry() {
    const live = state.connected;
    const definitions = [
      {
        key: 'cpuUsage',
        label: 'CPU USAGE',
        pct: (v) => Math.max(0, Math.min(100, v)),
        fmt: (v) => `${Math.round(v)}%`,
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="4" y="4" width="16" height="16" rx="2"/><rect x="9" y="9" width="6" height="6"/><path d="M9 1v3M15 1v3M9 20v3M15 20v3M1 9h3M1 15h3M20 9h3M20 15h3"/></svg>`,
      },
      {
        key: 'ramUsage',
        label: 'RAM USAGE',
        pct: (v) => Math.max(0, Math.min(100, v)),
        fmt: (v) => `${Math.round(v)}%`,
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="2" y="6" width="20" height="12" rx="2"/><line x1="6" y1="10" x2="6" y2="14"/><line x1="10" y1="10" x2="10" y2="14"/><line x1="14" y1="10" x2="14" y2="14"/><line x1="18" y1="10" x2="18" y2="14"/></svg>`,
      },
      {
        key: 'storageUsage',
        label: 'STORAGE',
        pct: (v) => Math.max(0, Math.min(100, v)),
        fmt: (v) => `${Math.round(v)}%`,
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><rect x="3" y="4" width="18" height="16" rx="2"/><line x1="7" y1="9" x2="17" y2="9"/><line x1="7" y1="13" x2="13" y2="13"/></svg>`,
      },
      {
        key: 'temperature',
        label: 'TEMPERATURE',
        pct: (v) => Math.max(0, Math.min(100, (v / 85) * 100)),
        fmt: (v) => `${Math.round(v)}°C`,
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M14 14.76V3.5a2.5 2.5 0 0 0-5 0v11.26a4.5 4.5 0 1 0 5 0z"/></svg>`,
      },
      {
        key: 'powerDraw',
        label: 'POWER DRAW',
        pct: (v) => Math.max(0, Math.min(100, (v / 60) * 100)),
        fmt: (v) => `${v.toFixed(1)} W`,
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><polygon points="13 2 3 14 12 14 11 22 21 10 12 10 13 2"/></svg>`,
      },
      {
        key: 'linkLatency',
        label: 'LINK LATENCY',
        pct: (v) => Math.max(0, Math.min(100, (v / 100) * 100)),
        fmt: (v) => `${Math.round(v)} ms`,
        icon: `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M5 12.55a11 11 0 0 1 14.08 0"/><path d="M8.53 16.11a6 6 0 0 1 6.95 0"/><circle cx="12" cy="20" r="1"/></svg>`,
      },
    ];

    const activeMetrics = live
      ? definitions
          .filter((d) => typeof state[d.key] === 'number')
          .map((d) => ({
            label: d.label,
            pct: d.pct(state[d.key]),
            val: d.fmt(state[d.key]),
            icon: d.icon,
          }))
      : [];

    const list = document.getElementById('telemetryList');
    const fullTel = document.getElementById('fullTelemetryContent');

    if (activeMetrics.length === 0) {
      const emptyMsg = `<div class="panel-empty-state">${
        live ? 'Awaiting onboard compute telemetry' : 'No live compute telemetry'
      }</div>`;
      list.innerHTML = emptyMsg;
      if (fullTel) fullTel.innerHTML = emptyMsg;
      return;
    }

    list.innerHTML = activeMetrics
      .map(
        (m) => `
        <div class="telem-row">
          <div class="telem-label">${m.icon}<span>${m.label}</span></div>
          <div class="telem-bar-track"><div class="telem-bar-fill" style="width:${m.pct.toFixed(1)}%"></div></div>
          <div class="telem-val">${m.val}</div>
        </div>`
      )
      .join('');

    if (fullTel) {
      fullTel.innerHTML = `
        <div class="kv-grid" style="margin-bottom: 18px;">
          ${activeMetrics
            .map(
              (m) => `
              <div class="kv-box">
                <div class="kv-k">${m.label}</div>
                <div class="kv-v">${m.val}</div>
                <div class="telem-bar-track" style="margin-top:8px;"><div class="telem-bar-fill" style="width:${m.pct.toFixed(1)}%"></div></div>
              </div>`
            )
            .join('')}
        </div>
      `;
    }
  }

  function renderLogs() {
    const logsBody = document.getElementById('logsBody');
    const fullLogs = document.getElementById('fullLogsBody');

    if (missionLogs.length === 0) {
      const emptyHtml = `<div class="panel-empty-state">No mission events logged</div>`;
      logsBody.innerHTML = emptyHtml;
      if (fullLogs) fullLogs.innerHTML = emptyHtml;
      return;
    }

    const formatEntries = (list) =>
      list
        .map(
          (entry) => `
        <div class="log-entry">
          <span class="log-time">${escapeHtml(entry.time)}</span>
          <span class="log-msg ${escapeHtml(entry.cls || '')}">${escapeHtml(entry.msg)}</span>
        </div>`
        )
        .join('');

    logsBody.innerHTML = formatEntries(missionLogs.slice(-10));
    if (fullLogs) {
      fullLogs.innerHTML = formatEntries(missionLogs.slice(-30));
    }
  }

  function appendLog(msg, cls = '', timeOverride = null) {
    const t = timeOverride || formatRealTime24h();
    missionLogs.push({ time: t, msg, cls });
    if (missionLogs.length > 100) missionLogs.shift();
    renderLogs();
  }

  // =========================================================================
  // MISSION CONTROL BAR, CONNECTION STATUS & UI SYNC
  // =========================================================================
  function updateMissionUI() {
    const badge = document.getElementById('missionBadge');
    const topSys = document.getElementById('topSystemState');
    const topRssi = document.getElementById('topRssi');
    const topLink = document.getElementById('topLinkQuality');
    const gcsDot = document.getElementById('gcsDot');
    const gcsText = document.getElementById('gcsStatusText');
    const armedBadge = document.getElementById('armedBadge');
    const armedText = document.getElementById('armedBadgeText');
    const droneVisual = document.getElementById('droneVisual');
    const modeSelect = document.getElementById('droneModeSelect');
    const btnPrimary = document.getElementById('btnMissionPrimary');
    const btnPrimaryText = document.getElementById('btnMissionPrimaryText');
    const btnReturnExit = document.getElementById('btnReturnExit');
    const btnDisconnect = document.getElementById('btnDisconnectLink');
    const btnLand = document.getElementById('btnLandDrone');
    const guideMsg = document.getElementById('missionGuideMsg');
    const mapBanner = document.getElementById('mapStandbyBanner');
    const mapBannerText = document.getElementById('mapStandbyText');
    const mapStatusEl = document.getElementById('statMapStatus');
    const exitEl = document.getElementById('statExitFound');
    const camBody = document.getElementById('cameraBody');
    const camView = document.getElementById('view-cameras');

    gcsDot.classList.toggle('offline', !state.connected);
    gcsText.classList.toggle('offline', !state.connected);
    gcsText.textContent = state.connected ? 'CONNECTED (LIVE WS)' : 'DISCONNECTED';

    if (camBody) camBody.classList.toggle('cameras-offline', !state.connected);
    if (camView) camView.classList.toggle('cameras-offline', !state.connected);

    droneVisual.classList.toggle('offline', !state.connected);
    droneVisual.classList.toggle('flying', state.connected && state.armed && state.phase !== 'emergency');
    armedBadge.classList.toggle('disarmed', !state.connected || !state.armed);
    armedText.textContent = !state.connected ? 'NO LINK' : state.armed ? 'ARMED' : 'DISARMED';

    btnDisconnect.disabled = !state.connected;

    const phaseOrder = ['connect', 'preflight', 'takeoff', 'explore', 'return', 'landed'];
    let activeIdx = 0;
    if (!state.connected || state.phase === 'disconnected' || state.phase === 'connecting') activeIdx = 0;
    else if (state.phase === 'preflight' || state.phase === 'checking' || state.phase === 'ready') activeIdx = 1;
    else if (state.phase === 'takeoff') activeIdx = 2;
    else if (state.phase === 'explore' || state.phase === 'paused') activeIdx = 3;
    else if (state.phase === 'return') activeIdx = 4;
    else if (state.phase === 'landing' || state.phase === 'landed' || state.phase === 'complete') activeIdx = 5;

    document.querySelectorAll('#mcStepper .mc-step').forEach((el) => {
      const idx = phaseOrder.indexOf(el.dataset.phase);
      const isDone =
        idx < activeIdx ||
        (state.phase === 'ready' && idx === 1) ||
        ((state.phase === 'landed' || state.phase === 'complete') && idx === 5);
      const isActive =
        (state.phase === 'ready' && idx === 2) ||
        (state.phase !== 'ready' && state.phase !== 'landed' && idx === activeIdx);
      el.classList.toggle('done', isDone);
      el.classList.toggle('active', isActive);
    });

    btnPrimary.className = 'btn-mc-primary';
    btnPrimary.disabled = false;

    const btnEmergency = document.getElementById('btnEmergency');

    switch (state.phase) {
      case 'disconnected':
        badge.textContent = 'DRONE OFFLINE';
        badge.className = 'mission-badge offline-state';
        topSys.textContent = 'OFFLINE';
        topSys.className = 'top-metric-value display-font offline';
        topSys.style.color = '';
        modeSelect.value = 'STANDBY - READY';
        btnPrimaryText.textContent = 'CONNECT DRONE';
        guideMsg.innerHTML = 'Click <strong>CONNECT DRONE</strong> to connect your WebSocket telemetry stream.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'NO TELEMETRY LINK • CLICK CONNECT DRONE TO STREAM LIVE DATA';
        mapStatusEl.textContent = 'OFFLINE';
        mapStatusEl.className = 'map-stat-value';
        break;

      case 'connecting':
        badge.textContent = 'CONNECTING LINK...';
        badge.className = 'mission-badge checking-state';
        topSys.textContent = 'LINKING';
        topSys.className = 'top-metric-value display-font';
        topSys.style.color = 'var(--accent-cyan)';
        btnPrimary.disabled = true;
        btnPrimaryText.textContent = 'CONNECTING...';
        guideMsg.innerHTML = `Connecting WebSocket bridge at <strong>${escapeHtml(state.wsUrl)}</strong>...`;
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.remove('hidden');
        mapBannerText.textContent = 'ESTABLISHING WEBSOCKET TELEMETRY LINK...';
        break;

      case 'preflight':
        badge.textContent = 'CONNECTED • STANDBY';
        badge.className = 'mission-badge standby-state';
        topSys.textContent = 'STANDBY';
        topSys.className = 'top-metric-value display-font';
        topSys.style.color = '#94a3b8';
        btnPrimaryText.textContent = 'REQUEST PRE-FLIGHT';
        guideMsg.innerHTML = 'WebSocket connected! Streaming live telemetry when packets arrive.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.toggle('hidden', Boolean(state.mapGrid || state.liveDronePose));
        mapBannerText.textContent = 'CONNECTED • AWAITING LIVE SLAM MAP PACKETS';
        mapStatusEl.textContent = state.mapGrid || state.liveDronePose ? 'ACTIVE' : 'WAITING';
        mapStatusEl.className = 'map-stat-value';
        break;

      case 'checking':
        badge.textContent = 'CHECKING SYSTEMS...';
        badge.className = 'mission-badge checking-state';
        topSys.textContent = 'TESTING';
        topSys.style.color = 'var(--accent-cyan)';
        btnPrimaryText.textContent = 'CHECKING...';
        btnPrimary.disabled = true;
        guideMsg.innerHTML = 'Running hardware diagnostics on drone subsystems...';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.toggle('hidden', Boolean(state.mapGrid || state.liveDronePose));
        mapBannerText.textContent = 'RUNNING PRE-FLIGHT DIAGNOSTICS...';
        break;

      case 'ready':
        badge.textContent = 'PRE-FLIGHT OK • READY';
        badge.className = 'mission-badge checking-state';
        topSys.textContent = 'READY';
        topSys.style.color = 'var(--accent-green-bright)';
        btnPrimary.classList.add('launch-ready');
        btnPrimaryText.textContent = 'START MISSION';
        guideMsg.innerHTML = 'Software checks report ready. Click <strong>START MISSION</strong> to start mission planning only; no takeoff or motor command is sent.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.toggle('hidden', Boolean(state.mapGrid || state.liveDronePose));
        mapBannerText.textContent = 'ALL SYSTEMS READY • AWAITING LAUNCH COMMAND';
        mapStatusEl.textContent = 'READY';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'takeoff':
        badge.textContent = 'MISSION ACTIVE';
        badge.className = 'mission-badge';
        topSys.textContent = 'NOMINAL';
        topSys.style.color = 'var(--accent-green-bright)';
        btnPrimary.classList.add('pause-state');
        btnPrimaryText.textContent = 'PAUSE PLANNING';
        guideMsg.innerHTML = 'Mission planning is active. This interface does not arm or take off a physical drone.';
        btnReturnExit.disabled = true;
        btnLand.disabled = false;
        mapBanner.classList.add('hidden');
        mapStatusEl.textContent = 'BUILDING';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'explore':
        badge.textContent = 'MISSION IN PROGRESS';
        badge.className = 'mission-badge';
        topSys.textContent = 'NOMINAL';
        topSys.style.color = 'var(--accent-green-bright)';
        btnPrimary.classList.add('pause-state');
        btnPrimaryText.textContent = 'PAUSE PLANNING';
        guideMsg.innerHTML = 'Live mapping &amp; survivor scan active.';
        btnReturnExit.disabled = false;
        btnLand.disabled = false;
        mapBanner.classList.add('hidden');
        mapStatusEl.textContent = 'BUILDING';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'paused':
        badge.textContent = 'PLANNING PAUSED';
        badge.className = 'mission-badge paused-state';
        topSys.textContent = 'PAUSED';
        topSys.style.color = '#fbbf24';
        btnPrimary.classList.add('launch-ready');
        btnPrimaryText.textContent = 'RESUME MISSION';
        guideMsg.innerHTML = 'Software mission planning is paused. Resume planning or request a return-to-entry path. No hover or motor command is sent.';
        btnReturnExit.disabled = false;
        btnLand.disabled = false;
        mapBanner.classList.add('hidden');
        break;

      case 'return':
        badge.textContent = 'RETURN PLANNING';
        badge.className = 'mission-badge landing-state';
        topSys.textContent = 'RETURNING';
        topSys.style.color = '#fbbf24';
        btnPrimary.classList.add('pause-state');
        btnPrimaryText.textContent = 'PAUSE PLANNING';
        guideMsg.innerHTML = 'Planning a route back to the recorded entry/exit point. Physical vehicle movement is not implemented.';
        btnReturnExit.disabled = true;
        btnLand.disabled = false;
        mapBanner.classList.add('hidden');
        break;

      case 'landing':
        badge.textContent = 'LANDING TELEMETRY';
        badge.className = 'mission-badge landing-state';
        topSys.textContent = 'TELEMETRY';
        topSys.style.color = '#fbbf24';
        btnPrimary.disabled = true;
        btnPrimaryText.textContent = 'DESCENDING...';
        guideMsg.innerHTML = 'External telemetry reports a landing phase. This GCS does not issue landing commands.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.add('hidden');
        break;

      case 'landed':
        badge.textContent = 'MISSION STATUS: COMPLETE';
        badge.className = 'mission-badge completed-state';
        topSys.textContent = 'LANDED (TELEMETRY)';
        topSys.style.color = 'var(--accent-green-bright)';
        btnPrimary.classList.add('launch-ready');
        btnPrimaryText.textContent = 'RESET SESSION';
        guideMsg.innerHTML = 'External telemetry reports mission completion/landing. Verify against the vehicle and operator.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.add('hidden');
        mapStatusEl.textContent = 'COMPLETE';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'complete':
        badge.textContent = 'MISSION PLANNING COMPLETE';
        badge.className = 'mission-badge completed-state';
        topSys.textContent = 'COMPLETE';
        topSys.style.color = 'var(--accent-green-bright)';
        btnPrimary.classList.add('launch-ready');
        btnPrimaryText.textContent = 'RESET SESSION';
        guideMsg.innerHTML = 'The software mission manager reports completion. This does not confirm that a physical drone has landed.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        mapBanner.classList.add('hidden');
        mapStatusEl.textContent = 'COMPLETE';
        mapStatusEl.className = 'map-stat-value green';
        break;

      case 'emergency':
        badge.textContent = 'SOFTWARE HOLD ACTIVE';
        badge.className = 'mission-badge emergency-state';
        topSys.textContent = 'OVERRIDE';
        topSys.style.color = '#f87171';
        btnPrimary.disabled = true;
        btnPrimaryText.textContent = 'EMERGENCY LOCKED';
        guideMsg.innerHTML = 'Software mission hold is active. This does not stop motors, disarm, or replace a hardware emergency stop.';
        btnReturnExit.disabled = true;
        btnLand.disabled = true;
        btnEmergency.classList.add('active');
        btnEmergency.textContent = 'RESET EMG';
        break;
    }

    if (state.phase !== 'emergency') {
      btnEmergency.classList.remove('active');
      btnEmergency.textContent = 'SOFTWARE HOLD';
    }

    // Landing is intentionally unavailable until a separately reviewed flight
    // controller interface and hardware failsafe exist.
    if (btnLand) btnLand.disabled = true;

    const dmVals = document.querySelectorAll('.dm-value');
    dmVals.forEach((el) => el.classList.toggle('offline', !state.connected));

    if (state.connected) {
      topRssi.className = typeof state.rssi === 'number' ? 'top-metric-value mono' : 'top-metric-value mono offline';
      topLink.className = typeof state.linkQuality === 'number' ? 'top-metric-value mono' : 'top-metric-value mono offline';
      topRssi.textContent = typeof state.rssi === 'number' ? `RSSI ${state.rssi} dBm` : '-- dBm';
      topLink.textContent = typeof state.linkQuality === 'number' ? `${Math.round(state.linkQuality)}%` : '--%';

      const rssiBars = typeof state.rssi === 'number' ? (state.rssi > -60 ? 4 : state.rssi > -72 ? 3 : state.rssi > -82 ? 2 : 1) : 0;
      const linkBars = typeof state.linkQuality === 'number' ? (state.linkQuality >= 90 ? 4 : state.linkQuality >= 70 ? 3 : state.linkQuality >= 45 ? 2 : 1) : 0;
      updateSignalBars('topRssiBars', rssiBars);
      updateSignalBars('topLinkBars', linkBars);

      document.getElementById('droneBatteryPct').textContent = typeof state.batteryPct === 'number' ? `${Math.round(state.batteryPct)}%` : '--%';
      const voltText = typeof state.voltage === 'number' ? `${state.voltage.toFixed(1)}V` : '-- V';
      const ahText = typeof state.batteryAh === 'number' ? `${state.batteryAh.toFixed(1)}Ah` : '-- Ah';
      document.getElementById('droneBatteryDetail').innerHTML = `${voltText} &nbsp;${ahText}`;
      document.getElementById('droneAltitude').textContent = typeof state.altitude === 'number' ? `${state.altitude.toFixed(2)} m` : '-- m';
      document.getElementById('droneSpeed').textContent = typeof state.speed === 'number' ? `${state.speed.toFixed(2)} m/s` : '-- m/s';
      document.getElementById('droneHeading').textContent =
        typeof state.headingDeg === 'number' ? `${Math.round(state.headingDeg)}° ${cardinalDirection(state.headingDeg)}` : '--';

      document.getElementById('statExploredArea').textContent = typeof state.exploredArea === 'number' ? `${state.exploredArea.toFixed(1)}%` : '--%';
      document.getElementById('statFrontiers').textContent = typeof state.frontierCount === 'number' ? String(state.frontierCount) : '--';
      exitEl.textContent = typeof state.exitFound === 'boolean' ? (state.exitFound ? 'YES' : 'NO') : '--';
      exitEl.className = `map-stat-value ${state.exitFound ? 'green' : ''}`;
      document.getElementById('statTimeLeft').textContent = formatHMS(state.estTimeLeftSeconds);
    } else {
      topRssi.className = 'top-metric-value mono offline';
      topLink.className = 'top-metric-value mono offline';
      topRssi.textContent = 'NO LINK';
      topLink.textContent = '--%';
      updateSignalBars('topRssiBars', 0);
      updateSignalBars('topLinkBars', 0);

      document.getElementById('droneBatteryPct').textContent = '--%';
      document.getElementById('droneBatteryDetail').innerHTML = '-- V &nbsp;-- Ah';
      document.getElementById('droneAltitude').textContent = '-- m';
      document.getElementById('droneSpeed').textContent = '-- m/s';
      document.getElementById('droneHeading').textContent = '--';
      document.getElementById('statExploredArea').textContent = '--%';
      document.getElementById('statFrontiers').textContent = '--';
      exitEl.textContent = '--';
      exitEl.className = 'map-stat-value';
      document.getElementById('statTimeLeft').textContent = '--:--:--';
    }

    document.getElementById('elapsedTimer').textContent =
      typeof state.elapsedSeconds === 'number' ? formatHMS(state.elapsedSeconds) : '00:00:00';
    document.getElementById('footerClock').textContent = formatRealClock12h();
  }

  function syncMapsAndCameras() {
    const discoveredIds = survivors.filter((s) => s.found).map((s) => s.id);
    const payload = {
      connected: state.connected,
      phase: state.phase,
      armed: state.armed,
      altitude: state.altitude,
      discoveredIds,
      exitFound: state.exitFound,
      dronePose: state.liveDronePose,
      grid: state.mapGrid,
      cells: state.mapCells,
      trajectory: state.mapTrajectory,
      survivors,
      entry: state.mapEntry,
      exit: state.mapExit,
    };

    if (window.mainMap) window.mainMap.setMissionState(payload);
    if (window.fullMap) window.fullMap.setMissionState(payload);

    // Clear one-shot incremental map updates after applying
    state.mapGrid = null;
    state.mapCells = null;
    state.mapTrajectory = null;

    if (state.connected && window.mainMap) {
      const mapStats = window.mainMap.getStats();
      if (mapStats.hasMapData) {
        if (state.exploredArea === null) state.exploredArea = mapStats.exploredPct;
        if (state.frontierCount === null) state.frontierCount = mapStats.frontierCount;
      }
      if (state.headingDeg === null && typeof mapStats.headingDeg === 'number') {
        state.headingDeg = mapStats.headingDeg;
      }
    }

    if (window.camSim) {
      window.camSim.updateState({
        connected: state.connected,
        phase: state.phase,
      });
    }
  }

  // =========================================================================
  // CONNECTION MANAGEMENT (WEBSOCKET BRIDGE ONLY)
  // =========================================================================
  function openConnectModal() {
    openModal({
      title: 'CONNECT TO AIRMOUSE DRONE',
      bodyHtml: `
        <p style="color: var(--text-secondary); margin-bottom: 12px; font-size: 12.5px;">
          Connect to your live companion computer / MAVLink / ROS2 WebSocket telemetry bridge:
        </p>
        <div style="display:flex; flex-direction:column; gap:8px;">
          <label for="modalWsUrl" style="font-size:11px; color:var(--text-secondary); font-weight:600;">WEBSOCKET ENDPOINT</label>
          <input type="text" id="modalWsUrl" class="ws-input" style="width:100%;" value="${escapeHtml(state.wsUrl)}" />
        </div>`,
      footerHtml: `
        <button class="btn-secondary" id="cancelConnect">CANCEL</button>
        <button class="btn-primary" id="confirmConnect" style="background:#0284c7; border-color:#38bdf8;">CONNECT NOW</button>`,
    });

    document.getElementById('cancelConnect').addEventListener('click', closeModal);
    document.getElementById('confirmConnect').addEventListener('click', () => {
      const wsInput = document.getElementById('modalWsUrl');
      if (wsInput) state.wsUrl = wsInput.value.trim() || state.wsUrl;
      closeModal();
      connectWebSocket(state.wsUrl);
    });
  }

  const ALLOWED_SOFTWARE_COMMANDS = new Set([
    'pre_flight', 'start_mission', 'pause', 'resume',
    'return_to_exit', 'emergency_stop', 'emergency_reset', 'reset_session',
  ]);

  function sendCommand(command, extra = {}) {
    if (!ALLOWED_SOFTWARE_COMMANDS.has(command)) {
      appendLog(`Blocked unsupported/actuator command: ${command}`, 'alert');
      return false;
    }
    if (state.wsSocket && state.wsSocket.readyState === WebSocket.OPEN) {
      try {
        state.wsSocket.send(JSON.stringify({ type: 'command', command, ...extra }));
        return true;
      } catch {
        appendLog(`Failed to send software mission request: ${command}`, 'alert');
      }
    } else {
      appendLog(`Cannot send ${command}: telemetry bridge is not connected`, 'alert');
    }
    return false;
  }

  function connectWebSocket(url) {
    closeSocket();
    state.wsUrl = url;
    const settingsInput = document.getElementById('wsUrlInput');
    if (settingsInput) settingsInput.value = url;

    state.phase = 'connecting';
    appendLog(`Connecting WebSocket to ${url}...`, 'info');
    updateMissionUI();

    try {
      const ws = new WebSocket(url);
      state.wsSocket = ws;

      ws.addEventListener('open', () => {
        state.connected = true;
        state.phase = 'preflight';
        appendLog(`WebSocket Connected (${url}) — Waiting for telemetry packets`, '');
        renderSurvivors();
        renderRoadmap();
        renderSystemStatus();
        renderTelemetry();
        syncMapsAndCameras();
        updateMissionUI();
      });

      ws.addEventListener('message', (evt) => {
        try {
          const pkt = JSON.parse(evt.data);
          ingestTelemetryPacket(pkt);
        } catch {
          // Ignore malformed JSON frames
        }
      });

      ws.addEventListener('error', () => {
        appendLog(`WebSocket error on ${url} — Check telemetry bridge server`, 'alert');
      });

      ws.addEventListener('close', () => {
        if (state.wsSocket === ws) {
          disconnectDrone('WebSocket link closed');
        }
      });
    } catch {
      appendLog(`Invalid WebSocket URL: ${url}`, 'alert');
      disconnectDrone('Invalid WebSocket URL');
    }
  }

  function closeSocket() {
    if (state.wsSocket) {
      const sock = state.wsSocket;
      state.wsSocket = null;
      try {
        sock.close();
      } catch {
        // Ignore close errors
      }
    }
  }

  function clearSessionData() {
    const wsUrl = state.wsUrl;
    const wsSocket = state.wsSocket;
    const connected = state.connected;
    Object.assign(state, createInitialTelemetryState(), {
      wsUrl,
      wsSocket,
      connected,
      phase: connected ? 'preflight' : 'disconnected',
    });
    resetCollections();
    if (window.camSim) window.camSim.clearFrames();
    if (window.mainMap) {
      window.mainMap.selectSurvivor(null);
      window.mainMap.resetMission(connected);
    }
    if (window.fullMap) {
      window.fullMap.selectSurvivor(null);
      window.fullMap.resetMission(connected);
    }
  }

  function disconnectDrone(reason = 'Operator disconnected drone link') {
    closeSocket();
    state.connected = false;
    clearSessionData();
    if (reason) appendLog(reason, 'warn');
    renderSurvivors();
    renderRoadmap();
    renderSystemStatus();
    renderTelemetry();
    syncMapsAndCameras();
    updateMissionUI();
  }

  /**
   * Public live telemetry packet handler for WebSocket / companion hardware streams.
   */
  function ingestTelemetryPacket(pkt) {
    if (!pkt || typeof pkt !== 'object') return;
    if (!state.connected) {
      state.connected = true;
      if (state.phase === 'disconnected' || state.phase === 'connecting') {
        state.phase = 'preflight';
      }
    }

    const numericKeys = [
      'batteryPct', 'voltage', 'batteryAh', 'altitude', 'speed', 'headingDeg',
      'rssi', 'linkQuality', 'exploredArea', 'frontierCount',
      'elapsedSeconds', 'estTimeLeftSeconds',
      'cpuUsage', 'ramUsage', 'storageUsage', 'temperature', 'powerDraw', 'linkLatency',
    ];
    numericKeys.forEach((k) => {
      if (typeof pkt[k] === 'number' && !Number.isNaN(pkt[k])) state[k] = pkt[k];
    });

    if (typeof pkt.armed === 'boolean') state.armed = pkt.armed;
    if (typeof pkt.exitFound === 'boolean') state.exitFound = pkt.exitFound;
    if (typeof pkt.phase === 'string') state.phase = pkt.phase;
    if (typeof pkt.mode === 'string') {
      const modeSelect = document.getElementById('droneModeSelect');
      if (modeSelect) modeSelect.value = pkt.mode;
    }

    if (typeof pkt.x === 'number' && typeof pkt.y === 'number') {
      state.liveDronePose = {
        x: pkt.x,
        y: pkt.y,
        headingRad:
          typeof pkt.headingRad === 'number'
            ? pkt.headingRad
            : typeof state.headingDeg === 'number'
            ? (state.headingDeg - 90) * (Math.PI / 180)
            : 0,
      };
    }

    if (Array.isArray(pkt.grid)) state.mapGrid = pkt.grid;
    if (Array.isArray(pkt.cells)) state.mapCells = pkt.cells;
    if (Array.isArray(pkt.trajectory)) state.mapTrajectory = pkt.trajectory;
    if (pkt.entry && typeof pkt.entry.x === 'number' && typeof pkt.entry.y === 'number') state.mapEntry = pkt.entry;
    if (pkt.exit && typeof pkt.exit.x === 'number' && typeof pkt.exit.y === 'number') state.mapExit = pkt.exit;

    if (Array.isArray(pkt.survivors)) {
      pkt.survivors.forEach((item) => {
        if (!item || item.id === undefined || item.id === null) return;
        const existing = survivors.find((s) => s.id === item.id);
        if (existing) {
          Object.assign(existing, item);
        } else {
          survivors.push({ ...item });
        }
      });
      renderSurvivors();
    }

    const modulesInput = Array.isArray(pkt.systemModules) ? pkt.systemModules : Array.isArray(pkt.hardware) ? pkt.hardware : null;
    if (modulesInput) {
      systemModules = modulesInput.map((m) => ({
        name: m.name || 'SUBSYSTEM',
        status: m.status || 'UNKNOWN',
        icon: getModuleIcon(m.name),
      }));
      renderSystemStatus();
    }

    const roadmapInput = Array.isArray(pkt.roadmap) ? pkt.roadmap : Array.isArray(pkt.missionSteps) ? pkt.missionSteps : null;
    if (roadmapInput) {
      roadmapSteps = roadmapInput.map((step, idx) => ({
        num: step.num ?? idx + 1,
        label: step.label || `Step ${idx + 1}`,
        status: step.status || 'PENDING',
        cls: step.cls || 'pending',
      }));
      renderRoadmap();
    }

    if (typeof pkt.log === 'string') {
      appendLog(pkt.log, pkt.logLevel || 'info');
    } else if (Array.isArray(pkt.logs)) {
      pkt.logs.forEach((entry) => {
        if (typeof entry === 'string') appendLog(entry, 'info');
        else if (entry && entry.msg) appendLog(entry.msg, entry.cls || '', entry.time || null);
      });
    }

    if (pkt.cameras && window.camSim) {
      window.camSim.updateFrames(pkt.cameras);
    }

    renderTelemetry();
    syncMapsAndCameras();
    updateMissionUI();
  }

  window.AIRMOUSE_GCS = {
    connectWebSocket,
    disconnect: () => disconnectDrone('Disconnected via API'),
    connectFrontCamera: (url, mode = 'auto', options = {}) => connectFrontPhoneCamera(url, mode, options),
    disconnectFrontCamera: () => disconnectFrontPhoneCamera(),
    ingestTelemetryPacket,
    getState: () => ({ ...state }),
  };

  // =========================================================================
  // GUIDED MISSION FLOW ACTIONS
  // =========================================================================
  function resetMission() {
    clearSessionData();
    appendLog(state.connected ? 'Session cleared — waiting for telemetry' : 'Session reset', 'info');
    renderSurvivors();
    renderRoadmap();
    renderSystemStatus();
    renderTelemetry();
    syncMapsAndCameras();
    updateMissionUI();
    if (state.connected) sendCommand('reset_session');
  }

  document.getElementById('btnMissionPrimary').addEventListener('click', () => {
    if (!state.connected && state.phase === 'disconnected') {
      openConnectModal();
    } else if (state.phase === 'preflight') {
      sendCommand('pre_flight');
      appendLog('Sent software pre-flight validation request.', 'info');
    } else if (state.phase === 'ready') {
      sendCommand('start_mission');
      appendLog('Sent software mission-planning start request. No takeoff command is sent.', 'info');
    } else if (state.phase === 'takeoff' || state.phase === 'explore' || state.phase === 'return') {
      sendCommand('pause');
      appendLog('Sent software mission-planning pause request. No hover or motor command is sent.', 'warn');
    } else if (state.phase === 'paused') {
      sendCommand('resume');
      appendLog('Sent software mission-planning resume request.', 'info');
    } else if (state.phase === 'landed' || state.phase === 'complete') {
      resetMission();
    }
  });

  document.getElementById('btnReturnExit').addEventListener('click', () => {
    if (!state.connected) return;
    sendCommand('return_to_exit');
    appendLog('Sent return-to-entry planning request. This does not command physical flight.', 'warn');
  });

  document.getElementById('btnDisconnectLink').addEventListener('click', () => {
    if (!state.connected) return;
    disconnectDrone('Drone link disconnected by operator');
  });

  document.getElementById('btnResetMission').addEventListener('click', resetMission);

  document.getElementById('btnSettingsConnect').addEventListener('click', () => {
    const url = document.getElementById('wsUrlInput').value.trim();
    if (url) connectWebSocket(url);
  });

  // =========================================================================
  // MODAL CONTROLLER
  // =========================================================================
  const modal = document.getElementById('appModal');
  const modalCard = document.getElementById('modalCard');
  const modalTitle = document.getElementById('modalTitle');
  const modalBody = document.getElementById('modalBody');
  const modalFooter = document.getElementById('modalFooter');

  function openModal({ title, bodyHtml, footerHtml = '', wide = false }) {
    modalTitle.textContent = title;
    modalBody.innerHTML = bodyHtml;
    modalFooter.innerHTML = footerHtml;
    modalCard.classList.toggle('wide', wide);
    modal.classList.add('open');
  }

  function closeModal() {
    modal.classList.remove('open');
    modalBody.innerHTML = '';
  }

  document.getElementById('modalCloseBtn').addEventListener('click', closeModal);
  modal.addEventListener('click', (e) => {
    if (e.target === modal) closeModal();
  });

  // =========================================================================
  // VIEW SWITCHING (SIDEBAR NAVIGATION)
  // =========================================================================
  function switchView(viewName) {
    document.querySelectorAll('.nav-item').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.view === viewName);
    });
    document.querySelectorAll('.view-section').forEach((sec) => {
      sec.classList.toggle('active', sec.id === `view-${viewName}`);
    });

    if (viewName === 'map' && window.fullMap) {
      setTimeout(() => window.fullMap.resize(), 30);
    } else if (viewName === 'dashboard' && window.mainMap) {
      setTimeout(() => window.mainMap.resize(), 30);
    }
  }

  document.querySelectorAll('.nav-item').forEach((btn) => {
    btn.addEventListener('click', () => switchView(btn.dataset.view));
  });

  document.querySelectorAll('[data-back-dashboard]').forEach((btn) => {
    btn.addEventListener('click', () => switchView('dashboard'));
  });

  document.getElementById('btnTopSettings').addEventListener('click', () => switchView('settings'));
  document.getElementById('btnExpandMap').addEventListener('click', () => switchView('map'));
  document.getElementById('btnCamExpand').addEventListener('click', () => switchView('cameras'));
  document.getElementById('btnOpenSurvivors').addEventListener('click', () => switchView('survivors'));
  document.getElementById('btnViewSurvivorList').addEventListener('click', () => switchView('survivors'));

  // =========================================================================
  // MAP CONTROLS & INTERACTIONS
  // =========================================================================
  const mainCanvas = document.getElementById('occupancyCanvas');
  const fullCanvas = document.getElementById('occupancyCanvasFull');
  window.mainMap = new OccupancyMapRenderer(mainCanvas, document.getElementById('mapCoordsTooltip'));
  window.fullMap = new OccupancyMapRenderer(fullCanvas, document.getElementById('mapCoordsTooltipFull'));
  window.camSim = new CameraFeedRenderer();

  function updatePhoneCamUI() {
    const isActive = Boolean(window.camSim && window.camSim.getStreamInfo('front'));
    const isLive = state.frontCamStatus === 'live';

    const btnDash = document.getElementById('btnPhoneCam');
    const btnDashTxt = document.getElementById('btnPhoneCamText');
    const btnView = document.getElementById('btnPhoneCamView');
    const btnViewTxt = document.getElementById('btnPhoneCamViewText');
    const btnSettings = document.getElementById('btnSettingsPhoneCam');
    const settingsInput = document.getElementById('phoneCamUrlInput');
    const settingsUser = document.getElementById('phoneCamUserInput');
    const settingsPass = document.getElementById('phoneCamPassInput');

    if (btnDash) btnDash.classList.toggle('connected', isLive);
    if (btnDashTxt) {
      btnDashTxt.textContent = isLive ? 'PHONE LIVE' : isActive ? 'CONNECTING...' : 'PHONE CAM';
    }
    if (btnView) btnView.classList.toggle('connected', isLive);
    if (btnViewTxt) {
      btnViewTxt.textContent = isLive
        ? 'PHONE CAM LIVE (MANAGE)'
        : isActive
        ? 'PHONE CAM CONNECTING...'
        : 'CONNECT FRONT PHONE CAM';
    }
    if (btnSettings) {
      btnSettings.textContent = isActive ? 'DISCONNECT' : 'CONNECT CAM';
    }
    if (settingsInput && state.frontCamUrl && document.activeElement !== settingsInput) {
      settingsInput.value = state.frontCamUrl;
    }
    if (settingsUser && state.frontCamUser && document.activeElement !== settingsUser) {
      settingsUser.value = state.frontCamUser;
    }
    if (settingsPass && state.frontCamPass && document.activeElement !== settingsPass) {
      settingsPass.value = state.frontCamPass;
    }

    document.querySelectorAll('.cam-feed[data-sim="front"]').forEach((feed) => {
      feed.classList.toggle('cam-stream-live', isLive);
    });
  }

  function connectFrontPhoneCamera(rawInput, mode = 'auto', options = {}) {
    if (!window.camSim) return null;
    const username = options.username !== undefined ? options.username : state.frontCamUser;
    const password = options.password !== undefined ? options.password : state.frontCamPass;
    const useProxy = options.useProxy !== undefined ? options.useProxy : Boolean(username || password);
    const info = window.camSim.connectIpStream('front', rawInput, mode, { username, password, useProxy });
    if (!info) return null;
    state.frontCamUrl = info.url;
    state.frontCamMode = info.mode;
    state.frontCamUser = String(username || '');
    state.frontCamPass = String(password || '');
    state.frontCamStatus = info.status;
    appendLog(`Connecting Front Stereo RGB-D to phone cam: ${info.url}`, 'info');
    updatePhoneCamUI();
    return info;
  }

  function disconnectFrontPhoneCamera() {
    if (window.camSim) window.camSim.disconnectIpStream('front');
    state.frontCamStatus = null;
    appendLog('Disconnected Front Stereo RGB-D phone camera', 'warn');
    updatePhoneCamUI();
  }

  window.camSim.onStreamStatusChange = (channel, info) => {
    if (channel !== 'front') return;
    const prev = state.frontCamStatus;
    state.frontCamStatus = info ? info.status : null;
    if (info && info.status === 'live' && prev !== 'live') {
      appendLog(`Front Stereo RGB-D live stream active (${info.url})`, '');
    } else if (info && info.status === 'error' && prev !== 'error') {
      appendLog(`Front phone camera error: ${info.url}`, 'alert');
    }
    updatePhoneCamUI();
  };

  function openPhoneCamModal() {
    const activeInfo = window.camSim ? window.camSim.getStreamInfo('front') : null;
    const currentVal = (activeInfo && activeInfo.url) || state.frontCamUrl || '';
    const currentMode = (activeInfo && activeInfo.mode) || state.frontCamMode || 'auto';

    openModal({
      title: 'FRONT STEREO RGB-D — PHONE IP CAMERA SETUP',
      bodyHtml: `
        <p style="color: var(--text-secondary); margin-bottom: 10px; font-size: 12.5px;">
          Enter your phone camera's Wi-Fi IP or stream URL (e.g., <strong>IP Webcam</strong> on port <code>8080</code> or <strong>DroidCam</strong> on port <code>4747</code>).
        </p>
        <div style="display:flex; flex-direction:column; gap:10px;">
          <div>
            <label for="modalPhoneIp" style="display:block; font-size:11px; color:var(--text-secondary); font-weight:600; margin-bottom:5px;">
              PHONE IP OR STREAM URL
            </label>
            <input type="text" id="modalPhoneIp" class="ws-input" style="width:100%;" placeholder="192.168.1.50:8080/video" value="${escapeHtml(currentVal)}" />
          </div>
          <div style="display:flex; gap:6px; flex-wrap:wrap;">
            <button type="button" class="btn-mc-ghost preset-cam-btn" data-suffix=":8080/video" data-mode="mjpeg">IP Webcam (:8080/video)</button>
            <button type="button" class="btn-mc-ghost preset-cam-btn" data-suffix=":8080/shot.jpg" data-mode="snapshot">IP Webcam (:8080/shot.jpg)</button>
            <button type="button" class="btn-mc-ghost preset-cam-btn" data-suffix=":4747/video" data-mode="mjpeg">DroidCam (:4747/video)</button>
          </div>
          <div style="display:grid; grid-template-columns:1fr 1fr; gap:8px;">
            <div>
              <label for="modalPhoneUser" style="display:block; font-size:11px; color:var(--text-secondary); font-weight:600; margin-bottom:5px;">
                USERNAME (OPTIONAL)
              </label>
              <input type="text" id="modalPhoneUser" class="ws-input" style="width:100%;" placeholder="Username" value="${escapeHtml(state.frontCamUser)}" />
            </div>
            <div>
              <label for="modalPhonePass" style="display:block; font-size:11px; color:var(--text-secondary); font-weight:600; margin-bottom:5px;">
                PASSWORD (OPTIONAL)
              </label>
              <input type="password" id="modalPhonePass" class="ws-input" style="width:100%;" placeholder="Password" value="${escapeHtml(state.frontCamPass)}" />
            </div>
          </div>
          <div>
            <label for="modalPhoneMode" style="display:block; font-size:11px; color:var(--text-secondary); font-weight:600; margin-bottom:5px;">
              STREAM FORMAT
            </label>
            <select id="modalPhoneMode" class="ws-input" style="width:100%;">
              <option value="auto" ${currentMode === 'auto' ? 'selected' : ''}>Auto-Detect (MJPEG /video or JPEG Snapshot)</option>
              <option value="mjpeg" ${currentMode === 'mjpeg' ? 'selected' : ''}>MJPEG Live Video Stream (/video)</option>
              <option value="snapshot" ${currentMode === 'snapshot' ? 'selected' : ''}>JPEG Snapshot Polling (/shot.jpg)</option>
            </select>
          </div>
        </div>`,
      footerHtml: `
        ${activeInfo ? '<button class="btn-emergency" id="disconnectPhoneCamBtn" style="padding:7px 12px;">DISCONNECT</button>' : ''}
        <button class="btn-secondary" id="cancelPhoneCam">CANCEL</button>
        <button class="btn-primary" id="confirmPhoneCam" style="background:#0284c7; border-color:#38bdf8;">CONNECT FRONT CAM</button>`,
    });

    const ipInput = document.getElementById('modalPhoneIp');
    const userInput = document.getElementById('modalPhoneUser');
    const passInput = document.getElementById('modalPhonePass');
    const modeSelect = document.getElementById('modalPhoneMode');
    if (ipInput) ipInput.focus();

    modalBody.querySelectorAll('.preset-cam-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        const raw = (ipInput.value || '10.10.11.81').trim().replace(/^https?:\/\//i, '');
        const host = raw.split('/')[0].split(':')[0] || '10.10.11.81';
        ipInput.value = `http://${host}${btn.dataset.suffix}`;
        modeSelect.value = btn.dataset.mode;
      });
    });

    const discBtn = document.getElementById('disconnectPhoneCamBtn');
    if (discBtn) {
      discBtn.addEventListener('click', () => {
        disconnectFrontPhoneCamera();
        closeModal();
      });
    }

    document.getElementById('cancelPhoneCam').addEventListener('click', closeModal);
    document.getElementById('confirmPhoneCam').addEventListener('click', () => {
      const val = ipInput.value.trim();
      if (!val) return;
      const username = userInput ? userInput.value.trim() : '';
      const password = passInput ? passInput.value : '';
      closeModal();
      connectFrontPhoneCamera(val, modeSelect.value, { username, password });
    });
  }

  const btnPhoneCam = document.getElementById('btnPhoneCam');
  if (btnPhoneCam) btnPhoneCam.addEventListener('click', openPhoneCamModal);

  const btnPhoneCamView = document.getElementById('btnPhoneCamView');
  if (btnPhoneCamView) btnPhoneCamView.addEventListener('click', openPhoneCamModal);

  const btnSettingsPhoneCam = document.getElementById('btnSettingsPhoneCam');
  if (btnSettingsPhoneCam) {
    btnSettingsPhoneCam.addEventListener('click', () => {
      if (window.camSim && window.camSim.getStreamInfo('front')) {
        disconnectFrontPhoneCamera();
        return;
      }
      const val = document.getElementById('phoneCamUrlInput').value.trim();
      const username = document.getElementById('phoneCamUserInput').value.trim();
      const password = document.getElementById('phoneCamPassInput').value;
      if (val) connectFrontPhoneCamera(val, 'auto', { username, password });
      else openPhoneCamModal();
    });
  }

  document.getElementById('mapModeSelect').addEventListener('change', (e) => {
    window.mainMap.setMode(e.target.value);
    window.fullMap.setMode(e.target.value);
    appendLog(`Map view changed to ${e.target.options[e.target.selectedIndex].text}`, 'info');
  });

  document.getElementById('btnRecenterMap').addEventListener('click', () => {
    window.mainMap.recenter();
  });

  document.getElementById('btnZoomIn').addEventListener('click', () => {
    window.mainMap.zoomBy(1.2);
  });

  document.getElementById('btnZoomOut').addEventListener('click', () => {
    window.mainMap.zoomBy(0.84);
  });

  function applyMapPreset(preset) {
    window.mainMap.setViewPreset(preset);
    window.fullMap.setViewPreset(preset);
    const mapBtns = { '3d': ['btnView3D', 'btnFullView3D'], iso: ['btnViewIso', 'btnFullViewIso'], '2d': ['btnView2D', 'btnFullView2D'] };
    Object.entries(mapBtns).forEach(([key, ids]) => {
      ids.forEach((id) => {
        const el = document.getElementById(id);
        if (el) el.classList.toggle('active', key === preset);
      });
    });
  }

  ['3d', 'iso', '2d'].forEach((preset) => {
    const suffix = preset === '3d' ? '3D' : preset === 'iso' ? 'Iso' : '2D';
    const b1 = document.getElementById(`btnView${suffix}`);
    const b2 = document.getElementById(`btnFullView${suffix}`);
    if (b1) b1.addEventListener('click', () => applyMapPreset(preset));
    if (b2) b2.addEventListener('click', () => applyMapPreset(preset));
  });

  const layerPopover = document.getElementById('mapLayerPopover');
  document.getElementById('btnToggleLayers').addEventListener('click', (e) => {
    e.stopPropagation();
    layerPopover.classList.toggle('open');
  });

  document.addEventListener('click', (e) => {
    if (!layerPopover.contains(e.target) && e.target.id !== 'btnToggleLayers') {
      layerPopover.classList.remove('open');
    }
  });

  layerPopover.querySelectorAll('input[type="checkbox"]').forEach((chk) => {
    chk.addEventListener('change', (e) => {
      const layer = e.target.dataset.layer;
      window.mainMap.setLayer(layer, e.target.checked);
      window.fullMap.setLayer(layer, e.target.checked);
    });
  });

  // =========================================================================
  // CAMERA FEED INTERACTIONS
  // =========================================================================
  const camBody = document.getElementById('cameraBody');
  const btnCamGrid = document.getElementById('btnCamGrid');
  const btnCamSingle = document.getElementById('btnCamSingle');

  btnCamGrid.addEventListener('click', () => {
    camBody.classList.remove('single-mode');
    btnCamGrid.classList.add('active');
    btnCamSingle.classList.remove('active');
  });

  btnCamSingle.addEventListener('click', () => {
    camBody.classList.add('single-mode');
    btnCamSingle.classList.add('active');
    btnCamGrid.classList.remove('active');
  });

  document.querySelectorAll('.cam-feed').forEach((feed) => {
    feed.addEventListener('click', () => {
      const camName = feed.dataset.cam || 'LIVE FEED';
      const simType = feed.dataset.sim || 'front';
      const isFrontLive = simType === 'front' && state.frontCamStatus === 'live';
      const isStreamOn = state.connected || isFrontLive;

      openModal({
        title: `${camName} — ${isStreamOn ? 'LIVE STREAM' : 'NO SIGNAL'}`,
        wide: true,
        bodyHtml: `
          <div style="position:relative; height: 55vh; border-radius:4px; overflow:hidden; border:1px solid var(--border-bright); background:#05070b;">
            <canvas class="sim-cam-canvas" data-sim-cam="${escapeHtml(simType)}" style="width:100%; height:100%; display:block;"></canvas>
            <span class="cam-label"><i class="cam-rec-dot"></i>${escapeHtml(camName)} • ${isStreamOn ? 'STREAM ACTIVE' : 'OFFLINE'}</span>
          </div>`,
        footerHtml: `
          ${simType === 'front' ? '<button class="btn-primary" id="modalSetupPhoneCam" style="background:#0284c7; border-color:#38bdf8;">PHONE CAM IP</button>' : ''}
          <button class="btn-secondary" id="modalOkClose">CLOSE</button>`,
      });
      const phoneBtn = document.getElementById('modalSetupPhoneCam');
      if (phoneBtn) {
        phoneBtn.addEventListener('click', () => {
          closeModal();
          openPhoneCamModal();
        });
      }
      document.getElementById('modalOkClose').addEventListener('click', closeModal);
    });
  });

  // =========================================================================
  // DRONE CONTROLS: MODE, LAND DRONE, EMERGENCY STOP
  // =========================================================================
  const droneModeSelect = document.getElementById('droneModeSelect');
  if (droneModeSelect) {
    droneModeSelect.disabled = true;
    droneModeSelect.title = 'Flight-controller mode changes are not implemented in this software prototype.';
  }

  const landDroneButton = document.getElementById('btnLandDrone');
  if (landDroneButton) {
    landDroneButton.disabled = true;
    landDroneButton.title = 'Landing control is unavailable: no flight-controller interface is integrated.';
  }

  const btnEmergency = document.getElementById('btnEmergency');
  btnEmergency.addEventListener('click', () => {
    if (!state.connected) {
      openModal({
        title: 'DRONE OFFLINE',
        bodyHtml: `<p style="color: var(--text-secondary);">No drone is currently connected. Click <strong>CONNECT DRONE</strong> first.</p>`,
        footerHtml: `<button class="btn-secondary" id="modalOkClose">CLOSE</button>`,
      });
      document.getElementById('modalOkClose').addEventListener('click', closeModal);
      return;
    }

    if (state.phase !== 'emergency') {
      openModal({
        title: 'SOFTWARE MISSION HOLD',
        bodyHtml: `
          <p style="color: #fca5a5; font-weight: 600; margin-bottom: 8px;">
            WARNING: This sends a software mission-planning hold request only. It does NOT stop motors, disarm, or command hover.
          </p>
          <p style="color: var(--text-secondary); font-size: 12px;">
            Confirm emergency override for <strong>MISSION 2 : AIRMOUSE</strong>?
          </p>`,
        footerHtml: `
          <button class="btn-secondary" id="cancelEmg">CANCEL</button>
          <button class="btn-emergency" id="confirmEmg">REQUEST SOFTWARE HOLD</button>`,
      });
      document.getElementById('cancelEmg').addEventListener('click', closeModal);
      document.getElementById('confirmEmg').addEventListener('click', () => {
        state.phaseBeforeEmergency = state.phase;
        state.phase = 'emergency';
        sendCommand('emergency_stop');
        appendLog('SOFTWARE MISSION HOLD REQUESTED. THIS DOES NOT STOP MOTORS OR DISARM A VEHICLE.', 'alert');
        renderSystemStatus();
        updateMissionUI();
        syncMapsAndCameras();
        closeModal();
      });
    } else {
      state.phase = ['takeoff', 'explore', 'return', 'landing'].includes(state.phaseBeforeEmergency)
        ? 'paused'
        : state.phaseBeforeEmergency;
      sendCommand('emergency_reset');
      appendLog('Software mission hold cleared. This does not certify vehicle safety.', 'warn');
      renderSystemStatus();
      updateMissionUI();
      syncMapsAndCameras();
    }
  });

  // Settings Toggles
  const toggleMapOverlay = document.getElementById('toggleMapOverlay');
  if (toggleMapOverlay) {
    toggleMapOverlay.addEventListener('click', () => {
      toggleMapOverlay.classList.toggle('on');
      const on = toggleMapOverlay.classList.contains('on');
      window.mainMap.setLayer('grid', on);
      window.mainMap.setLayer('frontiers', on);
      window.fullMap.setLayer('grid', on);
      window.fullMap.setLayer('frontiers', on);
    });
  }

  // =========================================================================
  // RENDER LOOP & SYSTEM CLOCK
  // =========================================================================
  let lastFrame = performance.now();
  function animLoop(now) {
    const dt = Math.min(0.1, (now - lastFrame) / 1000);
    lastFrame = now;

    if (window.mainMap) window.mainMap.tick(dt);
    if (window.fullMap && document.getElementById('view-map').classList.contains('active')) {
      window.fullMap.tick(dt);
    }
    if (window.camSim) window.camSim.tick();

    requestAnimationFrame(animLoop);
  }
  requestAnimationFrame(animLoop);

  setInterval(() => {
    document.getElementById('footerClock').textContent = formatRealClock12h();
  }, 1000);

  // =========================================================================
  // INITIALIZE DASHBOARD (CLEAN EMPTY STATE UNTIL LIVE TELEMETRY ARRIVES)
  // =========================================================================
  const urlParams = new URLSearchParams(window.location.search);
  const queryFrontCam = urlParams.get('frontCam');
  if (queryFrontCam) {
    connectFrontPhoneCamera(queryFrontCam, urlParams.get('frontCamMode') || 'auto');
  }

  renderSurvivors();
  renderRoadmap();
  renderSystemStatus();
  renderTelemetry();
  renderLogs();
  syncMapsAndCameras();
  updateMissionUI();
  updatePhoneCamUI();
})();
