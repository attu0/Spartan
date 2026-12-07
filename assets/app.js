// ==================== APPLICATION STATE ====================
    let isSimMode = false;
    let isConnected = false;
    const socket = io();

    // Rover + Live GPS coordinates
    let roverState = {
      dir: 'STOP',
      vx: 0,
      vy: 0,
      rpmL: 0,
      rpmR: 0,
      lat: 17.05420,
      lon: 74.26380
    };

    // 3-DOF Arm Joint State (integrated open-loop simulation + direction commands)
    let armCur = { base: 90, shoulder: 115, endEffector: 75 };
    let armDir = { base: 0, shoulder: 0, endEffector: 0 };
    const ARM_DEADBAND = 0.15;

    // Plant Leaf CNN State
    let currentLeafSample = 'early_blight';
    let uploadedLeafImg = null;
    let scanLaserY = -1;
    let detectedBBox = null;
    let detectedTitle = '';
    const SIM_ORDER = ['early_blight', 'powdery_mildew', 'healthy'];
    let simIdx = 0;

    const LEAF_SAMPLES = {
      early_blight: {
        title: 'Early Blight',
        conf: 94.6,
        probs: { eb: 94.6, lb: 3.1, pm: 1.4, hl: 0.9 },
        sprayMs: 2600,
        bbox: { x: 135, y: 42, w: 145, h: 82, color: '#EF4444' },
        lesions: [
          { x: 185, y: 75, r: 16, c: '#5C3A21' },
          { x: 230, y: 92, r: 13, c: '#4A2C18' },
          { x: 165, y: 98, r: 10, c: '#6E472B' }
        ]
      },
      powdery_mildew: {
        title: 'Powdery Mildew',
        conf: 91.8,
        probs: { eb: 4.2, lb: 2.5, pm: 91.8, hl: 1.5 },
        sprayMs: 2200,
        bbox: { x: 140, y: 38, w: 150, h: 86, color: '#F59E0B' },
        lesions: [
          { x: 190, y: 68, r: 18, c: '#CBD5E1' },
          { x: 235, y: 88, r: 15, c: '#E2E8F0' },
          { x: 165, y: 95, r: 12, c: '#94A3B8' }
        ]
      },
      healthy: {
        title: 'Healthy Leaf',
        conf: 98.4,
        probs: { eb: 0.6, lb: 0.4, pm: 0.6, hl: 98.4 },
        sprayMs: 0,
        bbox: { x: 115, y: 28, w: 190, h: 105, color: '#10B981' },
        lesions: []
      }
    };

    // ==================== LOGGING & HARDWARE GATING ====================
    function logSerial(msg) {
      document.getElementById('serialLogTxt').textContent = `>_ ${msg}`;
    }

    let toastTimer = null;
    function requireActiveHardware() {
      if (isConnected || isSimMode) return true;
      const t = document.getElementById('toastAlert');
      t.classList.add('show');
      clearTimeout(toastTimer);
      toastTimer = setTimeout(() => t.classList.remove('show'), 3200);
      return false;
    }

    document.getElementById('toastCloseBtn').addEventListener('click', () => {
      document.getElementById('toastAlert').classList.remove('show');
    });

    // Send one event to the board. `type` is the Socket.IO event name.
    function sendWS(payload, quiet = false) {
      const { type, ...data } = payload;
      if (isConnected) socket.emit(type, data);
      if (!quiet) logSerial(`TX -> UNO Q: ${type}`);
    }

    // ==================== TOP-RIGHT SIM MODE & THEME SWITCHER ====================
    const simToggle = document.getElementById('simToggle');
    const simLabel = document.getElementById('simLabel');

    simToggle.addEventListener('click', () => {
      isSimMode = !isSimMode;
      simToggle.classList.toggle('active', isSimMode);
      simLabel.textContent = isSimMode ? 'Sim Mode: ON' : 'Sim Mode: OFF';

      if (isSimMode) {
        document.getElementById('toastAlert').classList.remove('show');
        logSerial('Sim Mode: ON — Rover, Robotic Arm & Stereo Depth/CNN sim enabled');
      } else if (!isConnected) {
        roverState.dir = 'STOP';
        roverState.rpmL = 0;
        roverState.rpmR = 0;
        stopArmLocal();
        setFeedMode('off');
        detectedBBox = null;
        logSerial('Sim Mode: OFF — Hardware standby');
      }
    });

    document.getElementById('themeBtn').addEventListener('click', () => {
      const html = document.documentElement;
      const next = html.getAttribute('data-theme') === 'dark' ? 'light' : 'dark';
      html.setAttribute('data-theme', next);
      document.getElementById('themeIcon').textContent = next === 'dark' ? '☀️' : '🌙';
      document.getElementById('themeTxt').textContent = next === 'dark' ? 'Light Mode' : 'Dark Mode';
    });

    // ==================== SOCKET.IO CONNECTION ====================
    const linkPill = document.getElementById('linkPill');
    const linkTxt = document.getElementById('linkTxt');
    const connectBtn = document.getElementById('connectBtn');

    function setLink(up, text) {
      isConnected = up;
      linkPill.classList.toggle('up', up);
      linkTxt.textContent = text;
      connectBtn.textContent = up ? 'Reconnect' : 'Connect UNO Q';
    }

    socket.on('connect', () => { setLink(true, 'UNO Q linked'); logSerial('Connected to UNO Q'); });
    socket.on('disconnect', () => {
      setLink(false, 'Link lost');
      stopDriveLocal();
      stopArmLocal();
      logSerial('Link lost - rover & arm stop after 0.5 s without commands');
    });
    socket.on('connect_error', () => setLink(false, 'Connecting…'));

    connectBtn.addEventListener('click', () => {
      if (socket.connected) socket.disconnect();
      setTimeout(() => socket.connect(), 150);
    });

    socket.on('telemetry', t => {
      if (t.gps && t.gps.fix) {
        roverState.lat = +t.gps.lat; roverState.lon = +t.gps.lon;
      }
      if (!isSimMode && t.rpm) {
        roverState.rpmL = t.rpm[0]; roverState.rpmR = t.rpm[1];
        document.getElementById('rpmLeftTxt').textContent = `L: ${Math.round(t.rpm[0])} RPM`;
        document.getElementById('rpmRightTxt').textContent = `R: ${Math.round(t.rpm[1])} RPM`;
      }
    });
    socket.on('log', m => logSerial(m));
    socket.on('cnn_result', data => applyCNNResult(data));

    // ==================== CONTROL MODE TOGGLE (JOYSTICK vs D-PAD) ====================
    const tabJoy = document.getElementById('tabJoy');
    const tabDpad = document.getElementById('tabDpad');
    const joyContainer = document.getElementById('joyContainer');
    const dpadContainer = document.getElementById('dpadContainer');

    tabJoy.addEventListener('click', () => {
      tabJoy.classList.add('active');
      tabDpad.classList.remove('active');
      joyContainer.classList.add('active-control');
      dpadContainer.classList.remove('active-control');
    });

    tabDpad.addEventListener('click', () => {
      tabDpad.classList.add('active');
      tabJoy.classList.remove('active');
      dpadContainer.classList.add('active-control');
      joyContainer.classList.remove('active-control');
    });

    // ==================== LOCOMOTION: D-PAD & JOYSTICK ====================
    // Board watchdog stops the rover if no "drive" arrives for 0.5 s,
    // so the current command is re-sent at 10 Hz while it is non-zero.
    let driveCmd = { linear: 0, angular: 0 };
    let driveTimer = null;

    function pushDrive() { if (isConnected) socket.emit('drive', driveCmd); }
    function setDriveCmd(linear, angular) {
      driveCmd = { linear, angular };
      pushDrive();
      const moving = linear !== 0 || angular !== 0;
      if (moving && !driveTimer) driveTimer = setInterval(pushDrive, 100);
      if (!moving && driveTimer) { clearInterval(driveTimer); driveTimer = null; }
    }
    function stopDriveLocal() {
      setDriveCmd(0, 0);
      roverState.dir = 'STOP'; roverState.vx = 0; roverState.vy = 0;
      roverState.rpmL = 0; roverState.rpmR = 0;
      document.getElementById('roverStateTxt').textContent = 'Standby';
      document.getElementById('rpmLeftTxt').textContent = 'L: 0 RPM';
      document.getElementById('rpmRightTxt').textContent = 'R: 0 RPM';
      document.getElementById('roverVecTxt').textContent = 'Idle';
    }

    function setRoverDrive(dir) {
      if (!requireActiveHardware()) return;
      roverState.dir = dir;
      // linear: +forward, angular: +left (matches main.py)
      let lin = 0, ang = 0;
      if (dir === 'FORWARD')       { roverState.rpmL = 120;  roverState.rpmR = 120;  roverState.vx = 0;  roverState.vy = 1;  lin = 0.6; }
      else if (dir === 'BACKWARD') { roverState.rpmL = -120; roverState.rpmR = -120; roverState.vx = 0;  roverState.vy = -1; lin = -0.6; }
      else if (dir === 'LEFT')     { roverState.rpmL = -95;  roverState.rpmR = 95;   roverState.vx = -1; roverState.vy = 0;  ang = 0.6; }
      else if (dir === 'RIGHT')    { roverState.rpmL = 95;   roverState.rpmR = -95;  roverState.vx = 1;  roverState.vy = 0;  ang = -0.6; }
      else                         { roverState.rpmL = 0; roverState.rpmR = 0; roverState.vx = 0; roverState.vy = 0; }

      document.getElementById('roverStateTxt').textContent = dir === 'STOP' ? 'Standby' : dir;
      document.getElementById('rpmLeftTxt').textContent = `L: ${roverState.rpmL} RPM`;
      document.getElementById('rpmRightTxt').textContent = `R: ${roverState.rpmR} RPM`;
      document.getElementById('roverVecTxt').textContent = dir === 'STOP' ? 'Idle' : dir;
      setDriveCmd(lin, ang);
    }

    function emergencyStop() {
      stopDriveLocal();
      stopArmLocal();
      if (isConnected) socket.emit('estop', {});
      logSerial('EMERGENCY STOP — All motors & arm actuators halted');
    }

    // D-pad (pointer events: mouse + touch, pointer captured so sliding off the button still releases)
    document.querySelectorAll('.dpad-btn').forEach(btn => {
      const dir = btn.dataset.dir;
      btn.addEventListener('pointerdown', (e) => {
        e.preventDefault();
        if (btn.setPointerCapture) btn.setPointerCapture(e.pointerId);
        btn.classList.add('active');
        if (dir === 'STOP') emergencyStop(); else setRoverDrive(dir);
      });
      const up = () => {
        btn.classList.remove('active');
        if (dir !== 'STOP') setRoverDrive('STOP');
      };
      btn.addEventListener('pointerup', up);
      btn.addEventListener('pointercancel', up);
    });

    // Emergency stop works even when offline
    document.getElementById('emergencyStopBtn').addEventListener('click', emergencyStop);

    // Keyboard WASD / arrows, Space = stop
    const heldKeys = new Set();
    const KEYDIR = { w:'FORWARD', arrowup:'FORWARD', s:'BACKWARD', arrowdown:'BACKWARD',
                     a:'LEFT', arrowleft:'LEFT', d:'RIGHT', arrowright:'RIGHT' };
    window.addEventListener('keydown', (e) => {
      if (document.activeElement.tagName === 'INPUT') return;
      const k = e.key.toLowerCase();
      if (k === ' ') { e.preventDefault(); emergencyStop(); return; }
      if (KEYDIR[k] && !e.repeat) { heldKeys.add(k); setRoverDrive(KEYDIR[k]); }
    });
    window.addEventListener('keyup', (e) => {
      const k = e.key.toLowerCase();
      if (!KEYDIR[k]) return;
      heldKeys.delete(k);
      if (heldKeys.size) setRoverDrive(KEYDIR[[...heldKeys].pop()]);
      else setRoverDrive('STOP');
    });
    // Never keep driving if the tab/app loses focus or is hidden (phone lock, app switch)
    window.addEventListener('blur', () => { heldKeys.clear(); if (driveTimer) emergencyStop(); });
    document.addEventListener('visibilitychange', () => { if (document.hidden && driveTimer) emergencyStop(); });

    // 360 Virtual Joystick
    const joyBase = document.getElementById('joyBase');
    const joyStick = document.getElementById('joyStick');
    let joyDragging = false;

    function handleJoyMove(clientX, clientY) {
      if (!joyDragging) return;
      if (!requireActiveHardware()) { joyDragging = false; return; }
      const rect = joyBase.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const maxR = rect.width * 0.32;          // travel radius scales with the pad size
      let dx = clientX - cx;
      let dy = clientY - cy;
      const dist = Math.hypot(dx, dy);
      if (dist > maxR) {
        dx = (dx / dist) * maxR;
        dy = (dy / dist) * maxR;
      }
      joyStick.style.transform = `translate(${dx}px, ${dy}px)`;

      const nx = +(dx / maxR).toFixed(2);
      const ny = +(-dy / maxR).toFixed(2);

      roverState.vx = nx;
      roverState.vy = ny;
      roverState.rpmL = Math.round((ny + nx * 0.7) * 130);
      roverState.rpmR = Math.round((ny - nx * 0.7) * 130);
      roverState.dir = Math.hypot(nx, ny) > 0.1 ? 'JOYSTICK' : 'STOP';

      document.getElementById('roverStateTxt').textContent = roverState.dir;
      document.getElementById('rpmLeftTxt').textContent = `L: ${roverState.rpmL} RPM`;
      document.getElementById('rpmRightTxt').textContent = `R: ${roverState.rpmR} RPM`;
      document.getElementById('roverVecTxt').textContent = `VEC: ${nx}, ${ny}`;
      setDriveCmd(ny, -nx);   // linear = forward, angular = left
    }

    function resetJoystick() {
      if (!joyDragging) return;
      joyDragging = false;
      joyStick.style.transform = `translate(0px, 0px)`;
      if (isConnected || isSimMode) setRoverDrive('STOP');
    }

    joyBase.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (joyBase.setPointerCapture) joyBase.setPointerCapture(e.pointerId);
      joyDragging = true;
      handleJoyMove(e.clientX, e.clientY);
    });
    window.addEventListener('pointermove', (e) => handleJoyMove(e.clientX, e.clientY));
    window.addEventListener('pointerup', resetJoystick);
    window.addEventListener('pointercancel', resetJoystick);

    // ==================== PANEL 2: ROBOTIC ARM (OPEN-LOOP SPRING-RETURN JOYSTICKS) ====================
    const armJoyBase = document.getElementById('armJoyBase');
    const armJoyStick = document.getElementById('armJoyStick');
    const eeJoyTrack = document.getElementById('eeJoyTrack');
    const eeJoyKnob = document.getElementById('eeJoyKnob');
    let armJoyDragging = false;
    let eeJoyDragging = false;
    let armTimer = null;

    function pushArmDir() {
      if (isConnected) socket.emit('arm_dir', armDir);
    }

    function formatDirLabel(val, posTxt, negTxt) {
      if (val > ARM_DEADBAND) return `${posTxt} +${val.toFixed(2)}`;
      if (val < -ARM_DEADBAND) return `${negTxt} ${val.toFixed(2)}`;
      return 'CENTER (0.00)';
    }

    function updateArmDirUI() {
      const bEl = document.getElementById('dirBaseTxt');
      const sEl = document.getElementById('dirShoulderTxt');
      const eEl = document.getElementById('dirEeTxt');
      const eeBadge = document.getElementById('eeDirBadge');
      const stateEl = document.getElementById('armStateTxt');

      bEl.textContent = formatDirLabel(armDir.base, 'RIGHT', 'LEFT');
      sEl.textContent = formatDirLabel(armDir.shoulder, 'UP', 'DOWN');
      eEl.textContent = formatDirLabel(armDir.endEffector, 'CLOSE', 'OPEN');

      bEl.classList.toggle('active', Math.abs(armDir.base) > ARM_DEADBAND);
      sEl.classList.toggle('active', Math.abs(armDir.shoulder) > ARM_DEADBAND);
      eEl.classList.toggle('active', Math.abs(armDir.endEffector) > ARM_DEADBAND);

      if (Math.abs(armDir.endEffector) > ARM_DEADBAND) {
        eeBadge.textContent = `${armDir.endEffector > 0 ? 'CLOSE' : 'OPEN'} / ${armDir.endEffector.toFixed(2)}`;
      } else {
        eeBadge.textContent = 'HOLD / 0.00';
      }

      const active = Math.abs(armDir.base) > ARM_DEADBAND ||
                     Math.abs(armDir.shoulder) > ARM_DEADBAND ||
                     Math.abs(armDir.endEffector) > ARM_DEADBAND;
      stateEl.textContent = active ? 'Moving (Open-Loop)' : 'Open-Loop Idle';
    }

    function syncArmStream() {
      updateArmDirUI();
      pushArmDir();
      const moving = armDir.base !== 0 || armDir.shoulder !== 0 || armDir.endEffector !== 0;
      if (moving && !armTimer) armTimer = setInterval(pushArmDir, 100);
      if (!moving && armTimer) { clearInterval(armTimer); armTimer = null; }
    }

    function stopArmLocal() {
      armJoyDragging = false;
      eeJoyDragging = false;
      armJoyStick.classList.remove('dragging');
      eeJoyKnob.classList.remove('dragging');
      armJoyStick.style.transform = 'translate(0px, 0px)';
      eeJoyKnob.style.transform = 'translateX(0px)';
      armDir = { base: 0, shoulder: 0, endEffector: 0 };
      syncArmStream();
    }

    function handleArmJoyMove(clientX, clientY) {
      if (!armJoyDragging) return;
      if (!requireActiveHardware()) { stopArmLocal(); return; }
      const rect = armJoyBase.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const maxR = rect.width * 0.34;
      let dx = clientX - cx;
      let dy = clientY - cy;
      const dist = Math.hypot(dx, dy);
      if (dist > maxR) {
        dx = (dx / dist) * maxR;
        dy = (dy / dist) * maxR;
      }
      armJoyStick.style.transform = `translate(${dx}px, ${dy}px)`;
      const nx = +(dx / maxR).toFixed(2);
      const ny = +(-dy / maxR).toFixed(2);
      armDir.base = Math.abs(nx) < ARM_DEADBAND ? 0 : nx;
      armDir.shoulder = Math.abs(ny) < ARM_DEADBAND ? 0 : ny;
      syncArmStream();
    }

    function resetArmJoystick() {
      if (!armJoyDragging) return;
      armJoyDragging = false;
      armJoyStick.classList.remove('dragging');
      armJoyStick.style.transform = 'translate(0px, 0px)';
      armDir.base = 0;
      armDir.shoulder = 0;
      syncArmStream();
    }

    armJoyBase.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (armJoyBase.setPointerCapture) armJoyBase.setPointerCapture(e.pointerId);
      armJoyDragging = true;
      armJoyStick.classList.add('dragging');
      handleArmJoyMove(e.clientX, e.clientY);
    });
    window.addEventListener('pointermove', (e) => handleArmJoyMove(e.clientX, e.clientY));
    window.addEventListener('pointerup', resetArmJoystick);
    window.addEventListener('pointercancel', resetArmJoystick);

    function handleEeJoyMove(clientX) {
      if (!eeJoyDragging) return;
      if (!requireActiveHardware()) { stopArmLocal(); return; }
      const rect = eeJoyTrack.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const maxX = Math.max(20, rect.width / 2 - 18);
      let dx = Math.max(-maxX, Math.min(maxX, clientX - cx));
      eeJoyKnob.style.transform = `translateX(${dx}px)`;
      const nx = +(dx / maxX).toFixed(2);
      armDir.endEffector = Math.abs(nx) < ARM_DEADBAND ? 0 : nx;
      syncArmStream();
    }

    function resetEeJoystick() {
      if (!eeJoyDragging) return;
      eeJoyDragging = false;
      eeJoyKnob.classList.remove('dragging');
      eeJoyKnob.style.transform = 'translateX(0px)';
      armDir.endEffector = 0;
      syncArmStream();
    }

    eeJoyTrack.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (eeJoyTrack.setPointerCapture) eeJoyTrack.setPointerCapture(e.pointerId);
      eeJoyDragging = true;
      eeJoyKnob.classList.add('dragging');
      handleEeJoyMove(e.clientX);
    });
    window.addEventListener('pointermove', (e) => handleEeJoyMove(e.clientX));
    window.addEventListener('pointerup', resetEeJoystick);
    window.addEventListener('pointercancel', resetEeJoystick);

    window.addEventListener('blur', () => { if (armTimer) stopArmLocal(); });
    document.addEventListener('visibilitychange', () => { if (document.hidden && armTimer) stopArmLocal(); });

    // ==================== PANEL 3: CAMERA (LIVE FEED, DEPTH ESTIMATION & CNN) ====================
    const FEED_PORT = 8081;
    const FEED_BASE = window.FEED_BASE || `http://${location.hostname}:${FEED_PORT}`;
    const feedImg = document.getElementById('liveFeedImg');
    const feedStatus = document.getElementById('feedStatus');
    const feedBtn = document.getElementById('liveFeedBtn');
    const depthBtn = document.getElementById('depthFeedBtn');
    const leafCanvasEl = document.getElementById('leafCanvas');
    const camModeTxt = document.getElementById('camModeTxt');

    let feedMode = 'off'; // 'off' | 'live' | 'depth'
    let feedRetry = null;
    let depthStatsTimer = null;
    let depthStats = { center_m: null, min_m: null, mean_m: null };

    function showFeedStatus(txt) { feedStatus.textContent = txt; feedStatus.hidden = !txt; }

    function updateDepthUI(stats) {
      depthStats = stats || { center_m: null, min_m: null, mean_m: null };
      const fmtM = v => (typeof v === 'number' && Number.isFinite(v)) ? `${v.toFixed(2)} m` : '-- m';
      document.getElementById('depthCenterTxt').textContent = `DIST: ${fmtM(depthStats.center_m)}`;
      document.getElementById('depthMinTxt').textContent = `MIN: ${fmtM(depthStats.min_m)}`;
      document.getElementById('depthStatCenter').textContent = fmtM(depthStats.center_m);
      document.getElementById('depthStatMin').textContent = fmtM(depthStats.min_m);
      document.getElementById('depthStatMean').textContent = fmtM(depthStats.mean_m);
    }

    async function pollDepthStats() {
      if (isSimMode && !isConnected) {
        const t = Date.now() / 1000;
        const center = 0.72 + Math.sin(t * 0.9) * 0.14;
        const min = Math.max(0.32, center - 0.19 + Math.cos(t * 1.3) * 0.04);
        const mean = center + 0.34;
        updateDepthUI({ center_m: center, min_m: min, mean_m: mean });
        return;
      }
      try {
        const r = await fetch(`${FEED_BASE}/depth_stats.json`, { cache: 'no-store' });
        if (r.ok) {
          const data = await r.json();
          updateDepthUI(data);
        }
      } catch (e) { /* depth server offline */ }
    }

    function startDepthPolling() {
      if (depthStatsTimer) return;
      pollDepthStats();
      depthStatsTimer = setInterval(pollDepthStats, 250);
    }

    function stopDepthPolling() {
      if (depthStatsTimer) { clearInterval(depthStatsTimer); depthStatsTimer = null; }
    }

    function startStream(mode) {
      clearTimeout(feedRetry);
      const ep = mode === 'depth' ? 'depth.mjpg' : 'stream.mjpg';
      showFeedStatus(mode === 'depth' ? 'Connecting to depth stream…' : 'Connecting to camera…');
      feedImg.src = `${FEED_BASE}/${ep}?t=${Date.now()}`;
    }

    function setFeedMode(mode) {
      if (mode === feedMode) mode = 'off';
      feedMode = mode;

      feedBtn.classList.toggle('active', mode === 'live');
      depthBtn.classList.toggle('active', mode === 'depth');
      feedBtn.textContent = mode === 'live' ? '⏹ Stop Live' : '📹 Live Feed';
      depthBtn.textContent = mode === 'depth' ? '⏹ Stop Depth' : '🌊 Depth Feed';

      clearTimeout(feedRetry);

      if (mode === 'off') {
        leafCanvasEl.hidden = false;
        feedImg.hidden = true;
        feedImg.removeAttribute('src');
        showFeedStatus('');
        stopDepthPolling();
        camModeTxt.textContent = 'QRB2210 Vision';
        logSerial('Camera feed: OFF');
        return;
      }

      uploadedLeafImg = null;
      detectedBBox = null;
      startDepthPolling();

      if (isSimMode && !isConnected) {
        // Offline Sim Mode: render synthetic RGB / depth map directly on leafCanvas
        leafCanvasEl.hidden = false;
        feedImg.hidden = true;
        feedImg.removeAttribute('src');
        showFeedStatus('');
        camModeTxt.textContent = mode === 'depth' ? 'Sim Stereo Depth' : 'Sim RGB Feed';
        logSerial(mode === 'depth' ? 'Depth feed: ON (Sim Mode)' : 'Live feed: ON (Sim Mode)');
      } else {
        leafCanvasEl.hidden = true;
        feedImg.hidden = false;
        camModeTxt.textContent = mode === 'depth' ? 'Stereo Depth Feed' : 'Live RGB Feed';
        startStream(mode);
        logSerial(mode === 'depth' ? 'Depth feed: ON' : 'Live feed: ON');
      }
    }

    feedImg.addEventListener('load', () => showFeedStatus(''));
    feedImg.addEventListener('error', () => {
      if (feedMode === 'off') return;
      if (isSimMode) {
        leafCanvasEl.hidden = false;
        feedImg.hidden = true;
        showFeedStatus('');
        return;
      }
      showFeedStatus('No signal — is spartan_stereo / mjpeg_server running?');
      feedRetry = setTimeout(() => { if (feedMode !== 'off') startStream(feedMode); }, 3000);
    });

    feedBtn.addEventListener('click', () => setFeedMode('live'));
    depthBtn.addEventListener('click', () => setFeedMode('depth'));

    // Save CPU/bandwidth on the board while the tab is hidden
    document.addEventListener('visibilitychange', () => {
      if (feedMode === 'off' || (isSimMode && !isConnected)) return;
      if (document.hidden) { clearTimeout(feedRetry); feedImg.removeAttribute('src'); }
      else startStream(feedMode);
    });

    document.getElementById('leafUpload').addEventListener('change', (e) => {
      const file = e.target.files[0];
      if (!file) return;
      const img = new Image();
      img.onload = () => { setFeedMode('off'); uploadedLeafImg = img; detectedBBox = null; };
      img.src = URL.createObjectURL(file);
    });

    function setPipelineStep(step) {
      [1, 2, 3].forEach(n => {
        document.getElementById(`step${n}`).classList.toggle('active', n <= step);
      });
    }

    // Applies a CNN result (from the board, or from the local sim samples)
    function applyCNNResult(res) {
      if (res.sample && LEAF_SAMPLES[res.sample]) currentLeafSample = res.sample;
      if (!res.bbox) res.bbox = LEAF_SAMPLES[currentLeafSample].bbox;
      setPipelineStep(3);
      detectedBBox = res.bbox;
      detectedTitle = res.title || '';
      scanLaserY = -1;
      if (!isConnected) document.getElementById('cpuTxt').textContent = '7%';

      document.getElementById('confPctTxt').textContent = `${Math.round(res.conf)}%`;
      const offset = 201 - (201 * res.conf) / 100;
      const arc = document.getElementById('confArc');
      arc.style.strokeDashoffset = offset;
      arc.style.stroke = res.sprayMs > 0 ? '#F59E0B' : '#10B981';

      document.getElementById('diseaseNameTxt').textContent = res.title.toUpperCase();
      logSerial(`CNN Diagnosis: ${res.title} (${res.conf}%)`);
    }

    document.getElementById('scanLeafBtn').addEventListener('click', () => {
      if (!requireActiveHardware()) return;
      detectedBBox = null;
      scanLaserY = 0;
      setPipelineStep(1);
      if (!isConnected) document.getElementById('cpuTxt').textContent = '44%';

      setTimeout(() => setPipelineStep(2), 400);
      if (isConnected && !isSimMode) {
        // Real inference on the board: capture from live RGB feed (or upload / board camera)
        let image = null, source = 'arm_camera';
        const frameSrc = (feedMode === 'live' && feedImg.naturalWidth) ? feedImg : uploadedLeafImg;
        if (frameSrc) {
          const c = document.createElement('canvas');
          c.width = 224; c.height = 224;
          try {
            c.getContext('2d').drawImage(frameSrc, 0, 0, 224, 224);
            image = c.toDataURL('image/jpeg', 0.8);
            source = frameSrc === feedImg ? 'live_feed' : 'upload';
          } catch (e) { image = null; }
        }
        socket.emit('cnn_predict', { source, sample: null, image });
      } else {
        if (feedMode === 'depth') setFeedMode('off');
        startDepthPolling();
        currentLeafSample = SIM_ORDER[simIdx++ % SIM_ORDER.length];
        setTimeout(() => applyCNNResult(LEAF_SAMPLES[currentLeafSample]), 1150);
      }
    });

    // ==================== 60FPS CANVAS RENDERING & LIVE GPS UPDATE ====================
    const roverCanvas = document.getElementById('roverCanvas');
    const rCtx = roverCanvas.getContext('2d');
    const armCanvas = document.getElementById('armCanvas');
    const aCtx = armCanvas.getContext('2d');
    const leafCanvas = document.getElementById('leafCanvas');
    const lCtx = leafCanvas.getContext('2d');

    function updateLiveGPS() {
      if ((isSimMode && !isConnected) && (Math.abs(roverState.rpmL) > 0 || Math.abs(roverState.rpmR) > 0)) {
        roverState.lat += roverState.vy * 0.000004;
        roverState.lon += roverState.vx * 0.000004;
      }
    }

    function drawRoverCanvas() {
      const W = roverCanvas.width, H = roverCanvas.height;
      rCtx.clearRect(0, 0, W, H);

      rCtx.strokeStyle = 'rgba(16, 185, 129, 0.25)';
      rCtx.setLineDash([8, 8]);
      rCtx.beginPath();
      rCtx.moveTo(95, 0); rCtx.lineTo(95, H);
      rCtx.moveTo(W - 95, 0); rCtx.lineTo(W - 95, H);
      rCtx.stroke();
      rCtx.setLineDash([]);

      const cx = W / 2, cy = H / 2 + 6;
      rCtx.save();
      rCtx.translate(cx, cy);

      [-56, 38].forEach((tx, idx) => {
        rCtx.fillStyle = '#1E293B';
        rCtx.strokeStyle = '#475569';
        rCtx.lineWidth = 1.5;
        rCtx.beginPath();
        rCtx.roundRect(tx, -46, 18, 92, 5);
        rCtx.fill();
        rCtx.stroke();

        rCtx.strokeStyle = '#00B5BC';
        rCtx.lineWidth = 2;
        const rpm = (isConnected || isSimMode) ? (idx === 0 ? roverState.rpmL : roverState.rpmR) : 0;
        const off = ((Date.now() * rpm * 0.004) % 12 + 12) % 12;
        for (let y = -40 + off; y < 42; y += 12) {
          rCtx.beginPath();
          rCtx.moveTo(tx + 3, y);
          rCtx.lineTo(tx + 15, y);
          rCtx.stroke();
        }
      });

      rCtx.fillStyle = '#0F172A';
      rCtx.strokeStyle = '#00979D';
      rCtx.lineWidth = 2;
      rCtx.beginPath();
      rCtx.roundRect(-38, -40, 76, 80, 8);
      rCtx.fill();
      rCtx.stroke();

      rCtx.fillStyle = 'rgba(0, 151, 157, 0.22)';
      rCtx.fillRect(-26, -24, 52, 48);

      rCtx.strokeStyle = '#38BDF8';
      rCtx.beginPath();
      rCtx.arc(0, 0, 13, 0, Math.PI * 2);
      rCtx.stroke();

      if ((isConnected || isSimMode) && (Math.abs(roverState.rpmL) > 0 || Math.abs(roverState.rpmR) > 0)) {
        rCtx.strokeStyle = 'rgba(56, 189, 248, 0.6)';
        for (let r = 14; r <= 34; r += 10) {
          rCtx.beginPath();
          rCtx.arc(0, -44, r, -Math.PI * 0.75, -Math.PI * 0.25);
          rCtx.stroke();
        }
      }
      rCtx.restore();
    }

    function drawArmCanvas() {
      const W = armCanvas.width, H = armCanvas.height;
      aCtx.clearRect(0, 0, W, H);

      // Open-loop velocity integration (direction only, holds position when centered)
      if (isConnected || isSimMode) {
        armCur.base = (armCur.base + armDir.base * 1.8 + 360) % 360;
        armCur.shoulder = Math.max(25, Math.min(160, armCur.shoulder + armDir.shoulder * 1.25));
        armCur.endEffector = Math.max(10, Math.min(170, armCur.endEffector + armDir.endEffector * 1.6));
      }

      document.getElementById('armYawChip').textContent = `BASE: ${Math.round(armCur.base)}°`;
      document.getElementById('armShoulderChip').textContent = `SHOULDER: ${Math.round(armCur.shoulder)}°`;
      document.getElementById('armGripChip').textContent = `END EFF: ${Math.round(armCur.endEffector)}°`;

      const light = document.documentElement.getAttribute('data-theme') === 'light';

      // Ground line
      aCtx.strokeStyle = light ? '#CBD5E1' : '#222D36';
      aCtx.lineWidth = 2;
      aCtx.beginPath();
      aCtx.moveTo(20, H - 16);
      aCtx.lineTo(W - 20, H - 16);
      aCtx.stroke();

      // Base turntable (2.5D projection: yaw=90° faces right, 0° toward viewer, 270° left, 180° away)
      const baseX = W * 0.5, baseY = H - 28;
      const yawRad = ((armCur.base - 90) * Math.PI) / 180;
      const cosY = Math.cos(yawRad);
      const sinY = Math.sin(yawRad);

      // Top-down Base Yaw mini-dial in bottom-left
      const dialX = 48, dialY = H - 56, dialR = 23;
      aCtx.save();
      aCtx.strokeStyle = light ? '#94A3B8' : '#334155';
      aCtx.fillStyle = light ? 'rgba(248,250,252,0.85)' : 'rgba(15,23,42,0.85)';
      aCtx.lineWidth = 1.5;
      aCtx.beginPath();
      aCtx.arc(dialX, dialY, dialR, 0, Math.PI * 2);
      aCtx.fill();
      aCtx.stroke();
      aCtx.strokeStyle = '#00B5BC';
      aCtx.lineWidth = 2.5;
      aCtx.beginPath();
      aCtx.moveTo(dialX, dialY);
      aCtx.lineTo(dialX + cosY * (dialR - 4), dialY - sinY * (dialR - 4));
      aCtx.stroke();
      aCtx.fillStyle = '#38BDF8';
      aCtx.beginPath();
      aCtx.arc(dialX + cosY * (dialR - 4), dialY - sinY * (dialR - 4), 3, 0, Math.PI * 2);
      aCtx.fill();
      aCtx.fillStyle = light ? '#475569' : '#94A3B8';
      aCtx.font = 'bold 9px "IBM Plex Mono", monospace';
      aCtx.textAlign = 'center';
      aCtx.fillText('TOP YAW', dialX, dialY + dialR + 11);
      aCtx.restore();

      // Pedestal + rotating turntable ellipse
      aCtx.fillStyle = '#1E293B';
      aCtx.strokeStyle = '#00979D';
      aCtx.lineWidth = 2;
      aCtx.beginPath();
      aCtx.roundRect(baseX - 42, baseY + 2, 84, 12, 4);
      aCtx.fill();
      aCtx.stroke();

      aCtx.fillStyle = '#0F172A';
      aCtx.strokeStyle = '#00B5BC';
      aCtx.beginPath();
      aCtx.ellipse(baseX, baseY - 2, 34, 10, 0, 0, Math.PI * 2);
      aCtx.fill();
      aCtx.stroke();

      // Rotating yaw marker on the turntable
      aCtx.strokeStyle = '#F59E0B';
      aCtx.lineWidth = 2.5;
      aCtx.beginPath();
      aCtx.moveTo(baseX, baseY - 2);
      aCtx.lineTo(baseX + cosY * 30, baseY - 2 - sinY * 8);
      aCtx.stroke();

      // Shoulder & Forearm kinematics projected by Base Yaw
      const L1 = 70, L2 = 60;
      const shRad = (armCur.shoulder * Math.PI) / 180;
      const r1 = Math.cos(shRad) * L1;
      const z1 = Math.sin(shRad) * L1;

      const elPitch = shRad - (72 * Math.PI) / 180;
      const r2 = r1 + Math.cos(elPitch) * L2;
      const z2 = z1 + Math.sin(elPitch) * L2;

      const proj = (r, z) => [
        baseX + r * cosY,
        (baseY - 6) - z - r * sinY * 0.22
      ];

      const [j0x, j0y] = [baseX, baseY - 6];
      const [j1x, j1y] = proj(r1, z1);
      const [j2x, j2y] = proj(r2, z2);

      // Depth-based shading so rotating away dims slightly and rotating forward brightens
      const depthShade = sinY < 0 ? 1 : 0.78;
      aCtx.save();
      aCtx.globalAlpha = depthShade;

      // Upper arm (Shoulder)
      aCtx.strokeStyle = '#00B5BC';
      aCtx.lineWidth = 9;
      aCtx.lineCap = 'round';
      aCtx.beginPath();
      aCtx.moveTo(j0x, j0y);
      aCtx.lineTo(j1x, j1y);
      aCtx.stroke();

      // Forearm
      aCtx.strokeStyle = '#38BDF8';
      aCtx.lineWidth = 7;
      aCtx.beginPath();
      aCtx.moveTo(j1x, j1y);
      aCtx.lineTo(j2x, j2y);
      aCtx.stroke();

      // Joint pivots
      [[j0x, j0y], [j1x, j1y]].forEach(([jx, jy]) => {
        aCtx.fillStyle = '#0F172A';
        aCtx.strokeStyle = '#F8FAFC';
        aCtx.lineWidth = 2;
        aCtx.beginPath();
        aCtx.arc(jx, jy, 6, 0, Math.PI * 2);
        aCtx.fill();
        aCtx.stroke();
      });

      // End Effector + Stereo Camera Head
      const screenAngle = Math.atan2(j2y - j1y, j2x - j1x);
      const jawOpen = ((180 - armCur.endEffector) / 180) * 0.45 + 0.1;
      aCtx.save();
      aCtx.translate(j2x, j2y);
      aCtx.rotate(screenAngle);

      // Stereo camera FOV cone
      aCtx.fillStyle = 'rgba(56, 189, 248, 0.14)';
      aCtx.beginPath();
      aCtx.moveTo(10, -4);
      aCtx.lineTo(54, -20);
      aCtx.lineTo(54, 12);
      aCtx.closePath();
      aCtx.fill();

      // Camera / wrist body
      aCtx.fillStyle = '#0F172A';
      aCtx.strokeStyle = '#00B5BC';
      aCtx.lineWidth = 2;
      aCtx.beginPath();
      aCtx.roundRect(-7, -8, 18, 16, 4);
      aCtx.fill();
      aCtx.stroke();

      // Articulated End Effector jaws
      aCtx.strokeStyle = '#F59E0B';
      aCtx.lineWidth = 2.5;
      aCtx.beginPath();
      aCtx.moveTo(11, -3);
      aCtx.lineTo(22, -3 - jawOpen * 16);
      aCtx.moveTo(11, 3);
      aCtx.lineTo(22, 3 + jawOpen * 16);
      aCtx.stroke();

      aCtx.restore();
      aCtx.restore();
    }

    function drawSimulatedDepthMap(W, H) {
      const t = Date.now() / 1000;
      const cols = 42, rows = 18;
      const cw = W / cols, ch = H / rows;
      for (let r = 0; r < rows; r++) {
        for (let c = 0; c < cols; c++) {
          const nx = (c + 0.5) / cols - 0.5;
          const ny = (r + 0.5) / rows - 0.5;
          const blob = Math.exp(-(nx * nx * 12 + ny * ny * 10));
          const wave = 0.12 * Math.sin(nx * 5 + t * 1.4) * Math.cos(ny * 4 - t);
          const v = Math.max(0, Math.min(1, blob * 0.78 + 0.18 + wave));
          const hue = (1 - v) * 240; // Red/yellow = close, blue = far (JET-style)
          lCtx.fillStyle = `hsl(${hue}, 90%, 50%)`;
          lCtx.fillRect(c * cw, r * ch, cw + 0.8, ch + 0.8);
        }
      }
      // Target crosshair
      lCtx.strokeStyle = 'rgba(255,255,255,0.85)';
      lCtx.lineWidth = 1.5;
      lCtx.beginPath();
      lCtx.arc(W / 2, H / 2, 16, 0, Math.PI * 2);
      lCtx.moveTo(W / 2 - 24, H / 2); lCtx.lineTo(W / 2 + 24, H / 2);
      lCtx.moveTo(W / 2, H / 2 - 24); lCtx.lineTo(W / 2, H / 2 + 24);
      lCtx.stroke();
    }

    function drawLeafCanvas() {
      const W = leafCanvas.width, H = leafCanvas.height;
      lCtx.clearRect(0, 0, W, H);

      if (feedMode === 'depth' && isSimMode && !isConnected) {
        drawSimulatedDepthMap(W, H);
        return;
      }

      if (uploadedLeafImg) {
        lCtx.drawImage(uploadedLeafImg, 0, 0, W, H);
      } else {
        const sample = LEAF_SAMPLES[currentLeafSample];
        lCtx.save();
        const grad = lCtx.createLinearGradient(110, 25, 310, 135);
        grad.addColorStop(0, '#15803D');
        grad.addColorStop(0.6, '#166534');
        grad.addColorStop(1, '#14532D');
        lCtx.fillStyle = grad;
        lCtx.beginPath();
        lCtx.moveTo(110, 86);
        lCtx.quadraticCurveTo(190, 14, 310, 82);
        lCtx.quadraticCurveTo(190, 152, 110, 86);
        lCtx.fill();

        lCtx.strokeStyle = 'rgba(187, 247, 208, 0.5)';
        lCtx.lineWidth = 2;
        lCtx.beginPath();
        lCtx.moveTo(95, 86);
        lCtx.lineTo(295, 83);
        lCtx.stroke();

        sample.lesions.forEach(ls => {
          lCtx.fillStyle = ls.c;
          lCtx.beginPath();
          lCtx.arc(ls.x, ls.y, ls.r, 0, Math.PI * 2);
          lCtx.fill();
          lCtx.strokeStyle = '#F59E0B';
          lCtx.lineWidth = 1;
          lCtx.stroke();
        });
        lCtx.restore();
      }

      if (scanLaserY >= 0) {
        scanLaserY = (scanLaserY + 3.4) % H;
        lCtx.strokeStyle = '#00B5BC';
        lCtx.lineWidth = 2.5;
        lCtx.beginPath();
        lCtx.moveTo(0, scanLaserY);
        lCtx.lineTo(W, scanLaserY);
        lCtx.stroke();
      }

      if (detectedBBox) {
        lCtx.strokeStyle = detectedBBox.color;
        lCtx.lineWidth = 2;
        lCtx.strokeRect(detectedBBox.x, detectedBBox.y, detectedBBox.w, detectedBBox.h);
        lCtx.fillStyle = detectedBBox.color;
        lCtx.font = 'bold 10.5px IBM Plex Mono';
        lCtx.fillText(detectedTitle.toUpperCase(), detectedBBox.x + 4, detectedBBox.y - 5);
      }
    }

    function animateLoop() {
      updateLiveGPS();
      drawRoverCanvas();
      drawArmCanvas();
      drawLeafCanvas();
      requestAnimationFrame(animateLoop);
    }
    animateLoop();
// ==================== SYSTEM RESOURCES LOGGER ====================
(function () {
  const LIVE_MAX = 60;                 // 60 samples x 5 s = 5 min
  const modal = document.getElementById('resModal');
  const hint = document.getElementById('resHint');
  const liveDot = document.getElementById('resLiveDot');
  const charts = {
    cpu: { canvas: document.getElementById('resCpuCanvas'), no: document.getElementById('resCpuNo'),
           color: '#38BDF8', live: [], hist: { '1h': [], '1d': [] }, hover: -1, key: 'cpu' },
    mem: { canvas: document.getElementById('resMemCanvas'), no: document.getElementById('resMemNo'),
           color: '#10B981', live: [], hist: { '1h': [], '1d': [] }, hover: -1, key: 'mem' },
  };
  let tab = 'live', dotTimer = null;

  function cssVar(n) { return getComputedStyle(document.documentElement).getPropertyValue(n).trim(); }
  function fmt(ts, mode) {
    const d = new Date(ts);
    if (mode === 'live') return d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
    if (mode === '1h') return d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
    return d.toLocaleTimeString([], { hour: '2-digit' });
  }
  const pts = c => tab === 'live' ? c.live : c.hist[tab];

  function draw(c) {
    const cv = c.canvas, data = pts(c);
    const dpr = window.devicePixelRatio || 1;
    const W = cv.clientWidth, H = cv.clientHeight;
    if (!W || !H) return;
    cv.width = W * dpr; cv.height = H * dpr;
    const g = cv.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, W, H);
    c.no.style.display = data.length ? 'none' : 'flex';
    if (!data.length) return;

    const L = 32, R = 10, T = 8, B = 26, pw = W - L - R, ph = H - T - B;
    const muted = cssVar('--text-muted'), grid = cssVar('--border-subtle');
    g.font = '10px "IBM Plex Mono", monospace';
    g.textBaseline = 'middle'; g.textAlign = 'right';
    for (let v = 0; v <= 100; v += 25) {
      const y = T + ph - (v / 100) * ph;
      g.strokeStyle = grid; g.lineWidth = 1;
      g.beginPath(); g.moveTo(L, y); g.lineTo(W - R, y); g.stroke();
      g.fillStyle = muted; g.fillText(String(v), L - 6, y);
    }
    const n = data.length;
    const xAt = i => n === 1 ? L + pw / 2 : L + (i / (n - 1)) * pw;
    const yAt = v => T + ph - (Math.max(0, Math.min(100, v)) / 100) * ph;

    // fill + line
    const grad = g.createLinearGradient(0, T, 0, T + ph);
    grad.addColorStop(0, c.color + '55'); grad.addColorStop(1, c.color + '05');
    g.beginPath();
    data.forEach((p, i) => i ? g.lineTo(xAt(i), yAt(p.value)) : g.moveTo(xAt(i), yAt(p.value)));
    g.strokeStyle = c.color; g.lineWidth = 2; g.stroke();
    g.lineTo(xAt(n - 1), T + ph); g.lineTo(xAt(0), T + ph); g.closePath();
    g.fillStyle = grad; g.fill();
    if (n === 1) { g.beginPath(); g.arc(xAt(0), yAt(data[0].value), 3, 0, 7); g.fillStyle = c.color; g.fill(); }

    // x labels (about 6)
    g.fillStyle = muted; g.textAlign = 'center'; g.textBaseline = 'top';
    const step = Math.max(1, Math.ceil(n / 6));
    for (let i = 0; i < n; i += step) g.fillText(fmt(data[i].ts, tab), xAt(i), T + ph + 8);

    // hover tooltip
    if (c.hover >= 0 && c.hover < n) {
      const p = data[c.hover], x = xAt(c.hover), y = yAt(p.value);
      g.strokeStyle = muted; g.setLineDash([3, 3]);
      g.beginPath(); g.moveTo(x, T); g.lineTo(x, T + ph); g.stroke(); g.setLineDash([]);
      g.beginPath(); g.arc(x, y, 4, 0, 7); g.fillStyle = c.color; g.fill();
      const txt = `${fmt(p.ts, tab)} - ${Number(p.value).toFixed(1)} %`;
      g.font = '11px "IBM Plex Mono", monospace';
      const tw = g.measureText(txt).width + 14;
      const bx = Math.min(Math.max(x - tw / 2, L), W - R - tw), by = Math.max(y - 30, T);
      g.fillStyle = cssVar('--bg-control'); g.strokeStyle = cssVar('--border-color');
      g.beginPath(); g.roundRect(bx, by, tw, 20, 4); g.fill(); g.stroke();
      g.fillStyle = cssVar('--text-main'); g.textAlign = 'left'; g.textBaseline = 'middle';
      g.fillText(txt, bx + 7, by + 10);
    }
  }
  const drawAll = () => { if (modal.classList.contains('show')) Object.values(charts).forEach(draw); };

  Object.values(charts).forEach(c => {
    c.canvas.addEventListener('mousemove', e => {
      const data = pts(c); if (!data.length) return;
      const r = c.canvas.getBoundingClientRect(), L = 32, R = 10, pw = r.width - L - R;
      const f = (e.clientX - r.left - L) / pw;
      c.hover = data.length === 1 ? 0 : Math.max(0, Math.min(data.length - 1, Math.round(f * (data.length - 1))));
      draw(c);
    });
    c.canvas.addEventListener('mouseleave', () => { c.hover = -1; draw(c); });
  });

  // ---- live data (board pushes every 5 s) ----
  function pushLive(c, msg) {
    if (!msg || msg.ts == null || msg.value == null) return;
    c.live.push({ ts: msg.ts, value: +msg.value });
    if (c.live.length > LIVE_MAX) c.live.shift();
  }
  function liveTick() {
    liveDot.classList.add('flash');
    clearTimeout(dotTimer);
    dotTimer = setTimeout(() => liveDot.classList.remove('flash'), 10000);
    if (tab === 'live') drawAll();
  }
  socket.on('cpu_usage', m => {
    pushLive(charts.cpu, m);
    if (m && m.value != null) document.getElementById('cpuTxt').textContent = `${Math.round(m.value)}%`;
    liveTick();
  });
  socket.on('memory_usage', m => {
    pushLive(charts.mem, m);
    if (m && m.used_gb != null) document.getElementById('ramTxt').textContent = `${m.used_gb.toFixed(2)}/${m.total_gb.toFixed(2)} GB`;
    liveTick();
  });

  // Sim mode: synthetic live data so the panel can be demoed without the board
  let simCpu = 12, simMem = 41;
  setInterval(() => {
    if (!isSimMode || isConnected) return;
    simCpu = Math.max(2, Math.min(95, simCpu + (Math.random() - 0.5) * 12));
    simMem = Math.max(20, Math.min(90, simMem + (Math.random() - 0.5) * 3));
    const ts = Date.now();
    pushLive(charts.cpu, { ts, value: simCpu });
    pushLive(charts.mem, { ts, value: simMem });
    if (tab === 'live') drawAll();
  }, 2000);

  // ---- history (REST on the board) ----
  async function fetchSamples(resource, start, win, keep) {
    try {
      const r = await fetch(`/get_samples/${resource}/${start}/${win}`);
      if (!r.ok) throw new Error('HTTP ' + r.status);
      const d = await r.json();
      return Array.isArray(d) ? d.slice(-keep) : [];
    } catch (e) { return []; }
  }
  async function loadHistory(which) {
    const [start, win, keep] = which === '1h' ? ['-1h', '5m', 12] : ['-1d', '1h', 24];
    hint.textContent = 'Loading…';
    const [cpu, mem] = await Promise.all([
      fetchSamples('cpu', start, win, keep), fetchSamples('mem', start, win, keep)]);
    charts.cpu.hist[which] = cpu; charts.mem.hist[which] = mem;
    hint.textContent = which === '1h' ? 'Last hour, 5 minute averages.' : 'Last 24 hours, 1 hour averages.';
    if (tab === which) drawAll();
  }

  // ---- tabs / open / close ----
  document.querySelectorAll('.res-tab').forEach(b => b.addEventListener('click', () => {
    document.querySelectorAll('.res-tab').forEach(x => x.classList.toggle('active', x === b));
    tab = b.dataset.rtab;
    Object.values(charts).forEach(c => c.hover = -1);
    if (tab === 'live') hint.textContent = 'Live: sampled every 5 s from the UNO Q.';
    drawAll();
    if (tab !== 'live') loadHistory(tab);
  }));
  const open = () => { modal.classList.add('show'); modal.setAttribute('aria-hidden', 'false');
    requestAnimationFrame(() => { drawAll(); if (tab !== 'live') loadHistory(tab); }); };
  const close = () => { modal.classList.remove('show'); modal.setAttribute('aria-hidden', 'true'); };
  document.getElementById('resBtn').addEventListener('click', open);
  document.getElementById('resClose').addEventListener('click', close);
  modal.addEventListener('click', e => { if (e.target === modal) close(); });
  window.addEventListener('keydown', e => { if (e.key === 'Escape') close(); });
  window.addEventListener('resize', drawAll);
  new MutationObserver(drawAll).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
})();

// ==================== NAVIGATION: IMU HEADING + GPS ====================
(function () {
  // Calibration knobs. If the heading number goes DOWN when you turn the rover clockwise,
  // set HEADING_SIGN = -1. HEADING_OFFSET (deg) lines "0" up with north / the rover's nose.
  // Flip ROLL_SIGN / PITCH_SIGN if the horizon tilts the wrong way.
  const HEADING_SIGN = 1, HEADING_OFFSET = 0;
  const ROLL_SIGN = 1, PITCH_SIGN = 1;
  const STALE_MS = 3000;

  const $ = id => document.getElementById(id);
  const modal = $('navModal');
  const nav = {
    imu: { yaw: 0, roll: 0, pitch: 0, online: false, ts: 0 },
    gps: { lat: 0, lon: 0, sats: 0, fix: false, chars: 0, online: false, ts: 0 },
  };
  const CARDS = ['N','NNE','NE','ENE','E','ESE','SE','SSE','S','SSW','SW','WSW','W','WNW','NW','NNW'];
  const norm360 = d => ((d % 360) + 360) % 360;
  const heading = () => norm360(HEADING_SIGN * nav.imu.yaw + HEADING_OFFSET);
  const cardinal = h => CARDS[Math.round(h / 22.5) % 16];
  const cssVar = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
  const isOpen = () => modal.classList.contains('show');
  const imuLive = () => nav.imu.online && Date.now() - nav.imu.ts < STALE_MS;
  const gpsLive = () => nav.gps.online && Date.now() - nav.gps.ts < STALE_MS;
  const coord = (v, pos, neg) => `${Math.abs(v).toFixed(6)}° ${v >= 0 ? pos : neg}`;

  function fit(cv) {                       // crisp canvas that follows its CSS size
    const dpr = window.devicePixelRatio || 1, s = cv.clientWidth;
    if (!s) return null;
    if (cv.width !== Math.round(s * dpr)) { cv.width = Math.round(s * dpr); cv.height = Math.round(s * dpr); }
    const g = cv.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, s, s);
    return { g, s };
  }

  function noData(g, c, r, msg) {
    g.fillStyle = 'rgba(0,0,0,0.35)';
    g.beginPath(); g.arc(c, c, r, 0, Math.PI * 2); g.fill();
    g.fillStyle = '#F1F5F9'; g.font = 'bold 12px "IBM Plex Mono", monospace';
    g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText(msg, c, c + r * 0.55);
  }

  function drawCompass() {
    const f = fit($('compassCanvas')); if (!f) return;
    const { g, s } = f, c = s / 2, r = c - 6, live = imuLive();
    const h = live ? heading() : 0;
    const text = cssVar('--text-main'), muted = cssVar('--text-muted'), teal = cssVar('--arduino-teal-bright');

    g.save(); g.translate(c, c); g.rotate(-h * Math.PI / 180);       // the card turns, the nose stays up
    g.strokeStyle = muted; g.lineWidth = 2;
    g.beginPath(); g.arc(0, 0, r, 0, Math.PI * 2); g.stroke();
    for (let a = 0; a < 360; a += 10) {
      const len = a % 90 === 0 ? 14 : (a % 30 === 0 ? 10 : 5);
      g.save(); g.rotate(a * Math.PI / 180); g.lineWidth = a % 90 === 0 ? 2 : 1;
      g.beginPath(); g.moveTo(0, -r); g.lineTo(0, -r + len); g.stroke(); g.restore();
    }
    g.font = 'bold 14px "IBM Plex Mono", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
    [['N', 0], ['E', 90], ['S', 180], ['W', 270]].forEach(([t, a]) => {
      g.save(); g.rotate(a * Math.PI / 180); g.translate(0, -r + 30);
      g.fillStyle = t === 'N' ? '#EF4444' : text; g.fillText(t, 0, 0); g.restore();
    });
    g.restore();

    g.fillStyle = teal;                                              // fixed lubber mark at the top
    g.beginPath(); g.moveTo(c - 7, 0); g.lineTo(c + 7, 0); g.lineTo(c, 12); g.closePath(); g.fill();
    g.beginPath();                                                   // rover symbol in the middle
    g.moveTo(c, c - 16); g.lineTo(c + 10, c + 12); g.lineTo(c, c + 6); g.lineTo(c - 10, c + 12); g.closePath(); g.fill();
    if (!live) noData(g, c, r, 'NO IMU DATA');
  }

  function drawHorizon() {
    const f = fit($('horizonCanvas')); if (!f) return;
    const { g, s } = f, c = s / 2, r = c - 6, live = imuLive();
    const roll = live ? ROLL_SIGN * nav.imu.roll : 0, pitch = live ? PITCH_SIGN * nav.imu.pitch : 0;
    const ppd = r / 40;                                              // +-40 deg visible
    const off = Math.max(-45, Math.min(45, pitch)) * ppd;           // nose up -> horizon moves down

    g.save();
    g.beginPath(); g.arc(c, c, r, 0, Math.PI * 2); g.clip();
    g.translate(c, c); g.rotate(-roll * Math.PI / 180);
    g.fillStyle = 'rgba(56,189,248,0.55)'; g.fillRect(-2 * r, -2 * r, 4 * r, 2 * r + off);
    g.fillStyle = 'rgba(146,64,14,0.65)';  g.fillRect(-2 * r, off, 4 * r, 2 * r);
    g.strokeStyle = '#F8FAFC'; g.fillStyle = '#F8FAFC'; g.lineWidth = 2;
    g.beginPath(); g.moveTo(-2 * r, off); g.lineTo(2 * r, off); g.stroke();
    g.lineWidth = 1; g.font = '10px "IBM Plex Mono", monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
    [-30, -20, -10, 10, 20, 30].forEach(d => {
      const y = off - d * ppd, w = Math.abs(d) % 20 === 0 ? 30 : 18;
      g.beginPath(); g.moveTo(-w, y); g.lineTo(w, y); g.stroke();
      if (Math.abs(d) % 20 === 0) { g.fillText(String(Math.abs(d)), w + 12, y); g.fillText(String(Math.abs(d)), -w - 12, y); }
    });
    g.restore();

    g.strokeStyle = cssVar('--border-color'); g.lineWidth = 3;
    g.beginPath(); g.arc(c, c, r, 0, Math.PI * 2); g.stroke();
    g.strokeStyle = '#F59E0B'; g.fillStyle = '#F59E0B'; g.lineWidth = 3;   // fixed rover reference
    g.beginPath(); g.moveTo(c - 46, c); g.lineTo(c - 14, c); g.moveTo(c + 14, c); g.lineTo(c + 46, c); g.stroke();
    g.beginPath(); g.arc(c, c, 3, 0, Math.PI * 2); g.fill();
    if (!live) noData(g, c, r, 'NO IMU DATA');
  }

  function render() {
    const live = imuLive(), h = heading();
    $('hdgTxt').textContent = live ? `${Math.round(h) % 360}° ${cardinal(h)}` : '--°';
    $('navLiveDot').classList.toggle('flash', live || gpsLive());
    if (!isOpen()) return;

    $('navYaw').textContent = live ? `${Math.round(h) % 360}° ${cardinal(h)}` : 'NO DATA';
    $('navRoll').textContent = live ? `${(ROLL_SIGN * nav.imu.roll).toFixed(1)}°` : '--';
    $('navPitch').textContent = live ? `${(PITCH_SIGN * nav.imu.pitch).toFixed(1)}°` : '--';
    drawCompass(); drawHorizon();

    const gp = nav.gps, on = gpsLive(), fix = on && gp.fix;
    const st = $('navFix');
    st.textContent = fix ? 'FIX' : (on ? 'NO FIX' : 'NO DATA');
    st.className = 'nav-fix ' + (fix ? 'ok' : (on ? 'warn' : 'bad'));
    $('navLat').textContent = fix ? coord(gp.lat, 'N', 'S') : '--';
    $('navLon').textContent = fix ? coord(gp.lon, 'E', 'W') : '--';
    $('navSats').textContent = on ? gp.sats : '--';
    $('navChars').textContent = on ? gp.chars : '--';
    $('navAge').textContent = gp.ts ? `${Math.round((Date.now() - gp.ts) / 1000)} s ago` : '--';
    const link = $('navMapLink');
    link.classList.toggle('disabled', !fix);
    link.href = fix ? `https://maps.google.com/?q=${gp.lat.toFixed(6)},${gp.lon.toFixed(6)}` : '#';
    $('navHint').textContent =
      !on ? 'No GPS data from the UNO Q (is the board linked and the sketch running?).'
      : fix ? `GPS fix OK, ${gp.sats} satellites in use.`
      : gp.chars === 0 ? 'No NMEA data from the NEO-6M. Check wiring (module TX to D0) and power.'
      : 'Receiving NMEA, waiting for a fix. Needs a clear view of the sky; a cold start can take several minutes.';
  }

  // ---- live data from main.py ----
  socket.on('imu', m => {
    if (!m) return;
    nav.imu = { yaw: +m.yaw || 0, roll: +m.roll || 0, pitch: +m.pitch || 0, online: !!m.online, ts: Date.now() };
    render();
  });
  socket.on('telemetry', t => {
    const g = t && t.gps; if (!g) return;
    nav.gps = { lat: +g.lat || 0, lon: +g.lon || 0, sats: g.sats | 0, fix: !!g.fix,
                chars: g.chars | 0, online: g.online !== false, ts: Date.now() };
    $('satTxt').textContent = nav.gps.sats;
    render();
  });
  socket.on('disconnect', () => { nav.imu.online = false; nav.gps.online = false; render(); });
  setInterval(render, 1000);               // ages the data, so a silent sensor turns to NO DATA

  // ---- Sim Mode: synthetic heading / attitude / GPS so the panel can be demoed without the board ----
  let simHdg = 0, simN = 0;
  setInterval(() => {
    if (!isSimMode || isConnected) return;
    const t = Date.now();
    simHdg = norm360(simHdg + roverState.vx * 4);                    // turning right increases heading
    nav.imu = { yaw: HEADING_SIGN * (simHdg - HEADING_OFFSET), roll: Math.sin(t / 900) * 3,
                pitch: Math.sin(t / 1300) * 2, online: true, ts: t };
    if (++simN % 10 === 0) {
      nav.gps = { lat: roverState.lat, lon: roverState.lon, sats: 9, fix: true, chars: simN * 8, online: true, ts: t };
      $('satTxt').textContent = 9;
    }
    render();
  }, 100);

  // ---- open / close ----
  const open = () => { modal.classList.add('show'); modal.setAttribute('aria-hidden', 'false'); requestAnimationFrame(render); };
  const close = () => { modal.classList.remove('show'); modal.setAttribute('aria-hidden', 'true'); };
  $('navBtn').addEventListener('click', open);
  $('navClose').addEventListener('click', close);
  modal.addEventListener('click', e => { if (e.target === modal) close(); });
  window.addEventListener('keydown', e => { if (e.key === 'Escape') close(); });
  window.addEventListener('resize', () => { if (isOpen()) render(); });
  new MutationObserver(() => { if (isOpen()) render(); })
    .observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
})();