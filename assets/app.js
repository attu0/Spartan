// ==================== APPLICATION STATE ====================
    // --- CONTROL PANEL DEFAULTS (auto-updated by Save to Code) ---
    const DEFAULT_UI_CONFIG = {
      fwdPwm: 100,
      revPwm: 100,
      leftPwm: 70,
      rightPwm: 70,
      joyDeadzone: 0.15,
      armDeadband: 0.15,
      armSpeedSps: 50,
      watchdogS: 0.5,
      patrolSpeed: 0.6,
      patrolFwdS: 2.5,
      patrolTurnS: 1.2,
      patrolPauseS: 0.6,
      armSweepS: 1.4,
      armDipS: 1.2,
      armHoldS: 0.6,
      relayPulseMs: 1000,
      buzzerBeepMs: 300,
      toastDurationMs: 3200,
      theme: "light",
      simDefault: false,
    };
    // --- END CONTROL PANEL DEFAULTS ---
    let uiConfig = { ...DEFAULT_UI_CONFIG };
    let ctrlSessionModified = false;

    let isSimMode = false;
    let isConnected = false;
    let stopSimWaypointMission = () => {};
    let handleRemoteWaypointState = () => {};
    let requireScope = (_scope, _label, cb) => { if (cb) cb(); };
    let isScopeUnlocked = () => true;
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
      toastTimer = setTimeout(() => t.classList.remove('show'), uiConfig.toastDurationMs);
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

    function setSimMode(enabled) {
      isSimMode = !!enabled;
      simToggle.classList.toggle('active', isSimMode);
      simLabel.textContent = isSimMode ? 'Sim Mode: ON' : 'Sim Mode: OFF';

      if (isSimMode) {
        document.getElementById('toastAlert').classList.remove('show');
        logSerial('Sim Mode: ON — Rover, Robotic Arm & Stereo Depth/CNN sim enabled');
      } else if (!isConnected) {
        setRoverAuto(false, true);
        stopSimWaypointMission(true);
        setArmAuto(false, true);
        setRelay(false, true);
        setBuzzer(false, true);
        stopTimedDriveUI(true);
        roverState.dir = 'STOP';
        roverState.rpmL = 0;
        roverState.rpmR = 0;
        stopArmLocal();
        setFeedMode('off');
        detectedBBox = null;
        logSerial('Sim Mode: OFF — Hardware standby');
      }
    }

    simToggle.addEventListener('click', () => setSimMode(!isSimMode));

    function applyTheme(next) {
      const theme = next === 'dark' ? 'dark' : 'light';
      document.documentElement.setAttribute('data-theme', theme);
      document.getElementById('themeIcon').textContent = theme === 'dark' ? '☀️' : '🌙';
      document.getElementById('themeTxt').textContent = theme === 'dark' ? 'Light Mode' : 'Dark Mode';
      const sel = document.getElementById('cfgTheme');
      if (sel) sel.value = theme;
    }

    document.getElementById('themeBtn').addEventListener('click', () => {
      const cur = document.documentElement.getAttribute('data-theme');
      applyTheme(cur === 'dark' ? 'light' : 'dark');
    });

    applyTheme(uiConfig.theme);
    if (uiConfig.simDefault) setSimMode(true);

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

    socket.on('connect', () => {
      setLink(true, 'UNO Q linked');
      logSerial('Connected to UNO Q');
      if (ctrlSessionModified) socket.emit('update_config', uiConfig);
    });
    socket.on('disconnect', () => {
      setLink(false, 'Link lost');
      setRoverAuto(false, true);
      stopSimWaypointMission(true);
      setArmAuto(false, true);
      setRelay(false, true);
      setBuzzer(false, true);
      stopTimedDriveUI(true);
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
      }
    });
    socket.on('log', m => logSerial(m));
    socket.on('cnn_result', data => applyCNNResult(data));
    socket.on('rover_auto_state', data => applyRemoteRoverAuto(data));
    socket.on('waypoint_state', data => handleRemoteWaypointState(data));
    socket.on('arm_auto_state', data => applyRemoteArmAuto(data));
    socket.on('relay_state', data => applyRemoteRelay(data));
    socket.on('buzzer_state', data => applyRemoteBuzzer(data));

    // ==================== CONTROL MODE TOGGLE (JOYSTICK vs D-PAD vs AUTO) ====================
    const tabJoy = document.getElementById('tabJoy');
    const tabDpad = document.getElementById('tabDpad');
    const tabAuto = document.getElementById('tabAuto');
    const joyContainer = document.getElementById('joyContainer');
    const dpadContainer = document.getElementById('dpadContainer');
    const autoContainer = document.getElementById('autoContainer');

    const ROVER_MODE_TABS = [
      { tab: tabJoy,  box: joyContainer,  manual: true },
      { tab: tabDpad, box: dpadContainer, manual: true },
      { tab: tabAuto, box: autoContainer, manual: false },
    ];

    ROVER_MODE_TABS.forEach(({ tab, box, manual }) => {
      tab.addEventListener('click', () => {
        if (manual && roverAutoActive) setRoverAuto(false);
        ROVER_MODE_TABS.forEach(item => {
          item.tab.classList.toggle('active', item.tab === tab);
          item.box.classList.toggle('active-control', item.box === box);
        });
      });
    });

    // ==================== LOCOMOTION: D-PAD, 4-WAY JOYSTICK & AUTO PATROL ====================
    // Board watchdog stops the rover if no "drive" arrives for 0.5 s,
    // so the current command is re-sent at 10 Hz while it is non-zero.
    let driveCmd = { linear: 0, angular: 0 };
    let driveTimer = null;
    let roverAutoActive = false;
    let roverAutoTimer = null;
    let roverAutoIdx = 0;

    function getRoverAutoSteps() {
      const spd = uiConfig.patrolSpeed;
      const fwd = Math.round(uiConfig.patrolFwdS * 1000);
      const turn = Math.round(uiConfig.patrolTurnS * 1000);
      const pause = Math.round(uiConfig.patrolPauseS * 1000);
      return [
        { dir: 'FORWARD',  linear: spd,  angular: 0.0,  ms: fwd,   label: 'Patrol: Forward' },
        { dir: 'STOP',     linear: 0.0,  angular: 0.0,  ms: pause, label: 'Patrol: Pause' },
        { dir: 'RIGHT',    linear: 0.0,  angular: -spd, ms: turn,  label: 'Patrol: Turn Right' },
        { dir: 'STOP',     linear: 0.0,  angular: 0.0,  ms: pause, label: 'Patrol: Pause' },
        { dir: 'FORWARD',  linear: spd,  angular: 0.0,  ms: fwd,   label: 'Patrol: Forward' },
        { dir: 'STOP',     linear: 0.0,  angular: 0.0,  ms: pause, label: 'Patrol: Pause' },
        { dir: 'LEFT',     linear: 0.0,  angular: spd,  ms: turn,  label: 'Patrol: Turn Left' },
        { dir: 'STOP',     linear: 0.0,  angular: 0.0,  ms: pause, label: 'Patrol: Pause' },
      ];
    }

    function computeWheelPwms(lin, ang) {
      const l = Math.max(-1, Math.min(1, Number(lin || 0)));
      const a = Math.max(-1, Math.min(1, Number(ang || 0)));
      const linPwm = l * (l >= 0 ? uiConfig.fwdPwm : uiConfig.revPwm);
      const angPwm = a * (a >= 0 ? uiConfig.leftPwm : uiConfig.rightPwm);
      return [
        Math.max(-255, Math.min(255, Math.round(linPwm - angPwm))),
        Math.max(-255, Math.min(255, Math.round(linPwm + angPwm))),
      ];
    }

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
      document.getElementById('roverVecTxt').textContent = 'Idle';
    }

    function applyRoverMotionVisual(dir, lin, ang) {
      const [pwmL, pwmR] = computeWheelPwms(lin, ang);
      roverState.dir = dir;
      roverState.vy = lin;
      roverState.vx = -ang;
      roverState.rpmL = Math.round(pwmL * 1.3);
      roverState.rpmR = Math.round(pwmR * 1.3);
      document.getElementById('roverStateTxt').textContent = dir === 'STOP' ? (roverAutoActive ? 'AUTO' : 'Standby') : (roverAutoActive ? `AUTO · ${dir}` : dir);
      document.getElementById('roverVecTxt').textContent = dir === 'STOP' ? 'Idle' : dir;
    }

    function updateRoverAutoUI(active, phaseText) {
      const btn = document.getElementById('roverAutoBtn');
      const badge = document.getElementById('roverAutoBadge');
      const phase = document.getElementById('roverAutoPhase');
      const waitingImu = isConnected && !isSimMode && window.__imuMissionState && !window.__imuMissionState.ready;
      btn.classList.toggle('active', active);
      btn.disabled = waitingImu && !active;
      if (waitingImu && !active) {
        btn.textContent = '⏳ Waiting for IMU Calibration…';
      } else {
        btn.textContent = active ? '⏹ Stop Auto Patrol' : '🤖 Start Mission (Auto)';
      }
      badge.classList.toggle('active', active);
      badge.textContent = active ? 'AUTO: ON' : 'AUTO: OFF';
      phase.textContent = phaseText || (active ? 'Autonomous patrol running' : (waitingImu ? 'Mission locked until IMU calibration finishes' : 'Ready to start mission'));
      tabAuto.classList.toggle('auto-running', active);
    }

    function runRoverAutoSimStep() {
      if (!roverAutoActive || isConnected) return;
      const steps = getRoverAutoSteps();
      const step = steps[roverAutoIdx % steps.length];
      roverAutoIdx = (roverAutoIdx + 1) % steps.length;
      applyRoverMotionVisual(step.dir, step.linear, step.angular);
      updateRoverAutoUI(true, step.label);
      roverAutoTimer = setTimeout(runRoverAutoSimStep, step.ms);
    }

    function applyRemoteRoverAuto(data) {
      if (!data) return;
      roverAutoActive = !!data.active;
      clearTimeout(roverAutoTimer);
      roverAutoTimer = null;
      if (roverAutoActive) {
        if (driveTimer) { clearInterval(driveTimer); driveTimer = null; }
        applyRoverMotionVisual(data.dir || 'STOP', Number(data.linear || 0), Number(data.angular || 0));
        updateRoverAutoUI(true, data.phase || 'Autonomous patrol running');
      } else {
        updateRoverAutoUI(false, 'Ready for autonomous patrol');
        if (!joyDragging && heldKeys.size === 0) stopDriveLocal();
      }
    }

    function setRoverAuto(enabled, silent = false) {
      clearTimeout(roverAutoTimer);
      roverAutoTimer = null;
      if (enabled && !requireActiveHardware()) return;
      roverAutoActive = !!enabled;

      if (roverAutoActive) {
        stopSimWaypointMission(true);
        heldKeys.clear();
        if (driveTimer) { clearInterval(driveTimer); driveTimer = null; }
        driveCmd = { linear: 0, angular: 0 };
        if (isConnected) {
          socket.emit('rover_auto', { enabled: true });
          updateRoverAutoUI(true, 'Starting autonomous patrol…');
        } else {
          roverAutoIdx = 0;
          runRoverAutoSimStep();
        }
        if (!silent) logSerial('Rover Auto Patrol: ON');
      } else {
        if (isConnected && !silent) socket.emit('rover_auto', { enabled: false });
        updateRoverAutoUI(false, 'Ready for autonomous patrol');
        stopDriveLocal();
        if (!silent) logSerial('Rover Auto Patrol: OFF');
      }
    }

    document.getElementById('roverAutoBtn').addEventListener('click', () => {
      setRoverAuto(!roverAutoActive);
    });

    function setRoverDrive(dir) {
      if (!requireActiveHardware()) return;
      if (roverAutoActive) setRoverAuto(false);
      stopSimWaypointMission(true);
      stopTimedDriveUI(true);
      roverState.dir = dir;
      // linear: +forward, angular: +left (matches main.py and full joystick throw)
      let lin = 0, ang = 0;
      if (dir === 'FORWARD')       { roverState.vx = 0;  roverState.vy = 1;  lin = 1; }
      else if (dir === 'BACKWARD') { roverState.vx = 0;  roverState.vy = -1; lin = -1; }
      else if (dir === 'LEFT')     { roverState.vx = -1; roverState.vy = 0;  ang = 1; }
      else if (dir === 'RIGHT')    { roverState.vx = 1;  roverState.vy = 0;  ang = -1; }
      else                         { roverState.vx = 0;  roverState.vy = 0; }

      const [pwmL, pwmR] = computeWheelPwms(lin, ang);
      roverState.rpmL = Math.round(pwmL * 1.3);
      roverState.rpmR = Math.round(pwmR * 1.3);

      document.getElementById('roverStateTxt').textContent = dir === 'STOP' ? 'Standby' : dir;
      document.getElementById('roverVecTxt').textContent = dir === 'STOP' ? 'Idle' : `${dir} (${pwmL}/${pwmR})`;
      setDriveCmd(lin, ang);
    }

    function emergencyStop() {
      setRoverAuto(false, true);
      stopSimWaypointMission(true);
      setArmAuto(false, true);
      setRelay(false, true);
      setBuzzer(false, true);
      stopTimedDriveUI(true);
      stopDriveLocal();
      stopArmLocal();
      if (isConnected) socket.emit('estop', {});
      logSerial('EMERGENCY STOP — All motors & arm actuators halted');
    }

    // ---- Rover Buzzer (Momentary Horn: pin 10, b 1 / b 0) ----
    let buzzerActive = false;
    const roverBuzzerBtn = document.getElementById('roverBuzzerBtn');

    function updateBuzzerUI(on) {
      buzzerActive = !!on;
      roverBuzzerBtn.classList.toggle('active', buzzerActive);
      roverBuzzerBtn.setAttribute('aria-pressed', buzzerActive ? 'true' : 'false');
      roverBuzzerBtn.textContent = buzzerActive ? '🔊 Buzzing' : '🔊 Buzzer';
    }

    function applyRemoteBuzzer(data) {
      if (!data) return;
      updateBuzzerUI(!!data.on);
    }

    function setBuzzer(on, silent = false) {
      const next = !!on;
      if (next && !requireActiveHardware()) return false;
      if (buzzerActive === next) {
        updateBuzzerUI(next);
        return true;
      }
      updateBuzzerUI(next);
      if (isConnected && !silent) socket.emit('buzzer', { on: next });
      if (!silent) logSerial(`Buzzer (pin 10): ${next ? 'ON' : 'OFF'}`);
      return true;
    }

    roverBuzzerBtn.addEventListener('pointerdown', (e) => {
      e.preventDefault();
      if (roverBuzzerBtn.setPointerCapture) roverBuzzerBtn.setPointerCapture(e.pointerId);
      setBuzzer(true);
    });
    const releaseBuzzer = () => {
      if (buzzerActive) setBuzzer(false);
    };
    roverBuzzerBtn.addEventListener('pointerup', releaseBuzzer);
    roverBuzzerBtn.addEventListener('pointercancel', releaseBuzzer);
    window.addEventListener('blur', releaseBuzzer);
    document.addEventListener('visibilitychange', () => { if (document.hidden) releaseBuzzer(); });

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
      const tag = document.activeElement ? document.activeElement.tagName : '';
      if (tag === 'INPUT' || tag === 'SELECT' || tag === 'TEXTAREA') return;
      if (document.querySelector('.res-modal.show')) return;
      const k = e.key.toLowerCase();
      if (k === ' ') { e.preventDefault(); emergencyStop(); return; }
      if (document.querySelector('.auth-overlay.show')) return;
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

    // 4-Way Cardinal Virtual Joystick (Up, Down, Left, Right only — no diagonals)
    const joyBase = document.getElementById('joyBase');
    const joyStick = document.getElementById('joyStick');
    let joyDragging = false;

    function handleJoyMove(clientX, clientY) {
      if (!joyDragging) return;
      if (!requireActiveHardware()) { joyDragging = false; return; }
      if (roverAutoActive) setRoverAuto(false);
      stopSimWaypointMission(true);
      stopTimedDriveUI(true);
      const rect = joyBase.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const maxR = rect.width * 0.32;          // travel radius scales with the pad size
      let dx = clientX - cx;
      let dy = clientY - cy;

      // Restrict strictly to Up/Down OR Left/Right (no diagonals)
      if (Math.abs(dx) >= Math.abs(dy)) {
        dy = 0;
        dx = Math.max(-maxR, Math.min(maxR, dx));
      } else {
        dx = 0;
        dy = Math.max(-maxR, Math.min(maxR, dy));
      }

      joyStick.style.transform = `translate(${dx}px, ${dy}px)`;

      let nx = +(dx / maxR).toFixed(2);
      let ny = +(-dy / maxR).toFixed(2);
      if (Math.abs(nx) < uiConfig.joyDeadzone) nx = 0;
      if (Math.abs(ny) < uiConfig.joyDeadzone) ny = 0;

      const [pwmL, pwmR] = computeWheelPwms(ny, -nx);
      roverState.vx = nx;
      roverState.vy = ny;
      roverState.rpmL = Math.round(pwmL * 1.3);
      roverState.rpmR = Math.round(pwmR * 1.3);

      if (ny > 0) roverState.dir = 'FORWARD';
      else if (ny < 0) roverState.dir = 'BACKWARD';
      else if (nx < 0) roverState.dir = 'LEFT';
      else if (nx > 0) roverState.dir = 'RIGHT';
      else roverState.dir = 'STOP';

      document.getElementById('roverStateTxt').textContent = roverState.dir === 'STOP' ? 'Standby' : roverState.dir;
      document.getElementById('roverVecTxt').textContent = roverState.dir === 'STOP' ? 'Idle' : `${roverState.dir} (${nx}, ${ny})`;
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

    // ==================== PANEL 2: ROBOTIC ARM (SLIDERS, BUTTONS & AUTO TABS) ====================
    const tabArmSliders = document.getElementById('tabArmSliders');
    const tabArmButtons = document.getElementById('tabArmButtons');
    const tabArmAuto = document.getElementById('tabArmAuto');
    const armSlidersContainer = document.getElementById('armSlidersContainer');
    const armButtonsContainer = document.getElementById('armButtonsContainer');
    const armAutoContainer = document.getElementById('armAutoContainer');

    const ARM_MODE_TABS = [
      { tab: tabArmSliders, box: armSlidersContainer, manual: true },
      { tab: tabArmButtons, box: armButtonsContainer, manual: true },
      { tab: tabArmAuto,    box: armAutoContainer,    manual: false },
    ];

    ARM_MODE_TABS.forEach(({ tab, box, manual }) => {
      tab.addEventListener('click', () => {
        if (manual && armAutoActive) setArmAuto(false);
        else if (manual) stopArmLocal();
        ARM_MODE_TABS.forEach(item => {
          item.tab.classList.toggle('active', item.tab === tab);
          item.box.classList.toggle('active-control', item.box === box);
        });
      });
    });

    const ARM_SLIDERS = [
      { key: 'base',        trackId: 'baseJoyTrack',     knobId: 'baseJoyKnob',     txtId: 'dirBaseTxt',     pos: 'RIGHT', neg: 'LEFT' },
      { key: 'shoulder',    trackId: 'shoulderJoyTrack', knobId: 'shoulderJoyKnob', txtId: 'dirShoulderTxt', pos: 'UP',    neg: 'DOWN' },
      { key: 'endEffector', trackId: 'eeJoyTrack',       knobId: 'eeJoyKnob',       txtId: 'dirEeTxt',       pos: 'UP',    neg: 'DOWN' },
    ];
    let activeArmSlider = null;
    let armTimer = null;
    let armAutoActive = false;
    let armAutoTimer = null;
    let armAutoIdx = 0;

    function getArmAutoSteps() {
      const sweep = Math.round(uiConfig.armSweepS * 1000);
      const dip = Math.round(uiConfig.armDipS * 1000);
      const hold = Math.round(uiConfig.armHoldS * 1000);
      return [
        { base: 0.6,  shoulder: 0.4,  endEffector: 0.5,  ms: sweep, label: 'Sweep Right' },
        { base: 0.0,  shoulder: -0.5, endEffector: -0.6, ms: dip,   label: 'Dip & Scan' },
        { base: 0.0,  shoulder: 0.0,  endEffector: 0.0,  ms: hold,  label: 'Hold Frame' },
        { base: -0.6, shoulder: 0.5,  endEffector: 0.6,  ms: sweep, label: 'Sweep Left' },
        { base: 0.0,  shoulder: -0.4, endEffector: -0.5, ms: dip,   label: 'Dip & Scan' },
        { base: 0.0,  shoulder: 0.0,  endEffector: 0.0,  ms: hold,  label: 'Hold Frame' },
      ];
    }

    function pushArmDir() {
      if (isConnected && !armAutoActive) socket.emit('arm_dir', armDir);
    }

    function updateArmDirUI() {
      ARM_SLIDERS.forEach(({ key, txtId, pos, neg }) => {
        const val = armDir[key];
        const el = document.getElementById(txtId);
        const isActive = Math.abs(val) > uiConfig.armDeadband;
        el.classList.toggle('active', isActive);
        if (val > uiConfig.armDeadband) el.textContent = `${pos} / +1`;
        else if (val < -uiConfig.armDeadband) el.textContent = `${neg} / -1`;
        else el.textContent = 'HOLD / 0';
      });
    }

    function syncArmKnobsToDir() {
      ARM_SLIDERS.forEach(({ key, trackId, knobId }) => {
        const track = document.getElementById(trackId);
        const knob = document.getElementById(knobId);
        const maxX = Math.max(20, track.getBoundingClientRect().width / 2 - 18);
        const dx = Math.max(-maxX, Math.min(maxX, (armDir[key] || 0) * maxX));
        knob.style.transform = `translateX(${dx}px)`;
      });
    }

    function updateArmAutoUI(active, phaseText) {
      const btn = document.getElementById('armAutoBtn');
      const badge = document.getElementById('armAutoBadge');
      const phase = document.getElementById('armAutoPhase');
      const dot = document.getElementById('armDot');
      const txt = document.getElementById('armStateTxt');
      btn.classList.toggle('active', active);
      btn.textContent = active ? '⏹ Stop Auto Sweep' : '🤖 Start Auto Sweep';
      if (badge) {
        badge.classList.toggle('active', active);
        badge.textContent = active ? 'AUTO: ON' : 'AUTO: OFF';
      }
      if (phase) {
        phase.textContent = phaseText || (active ? 'Autonomous arm sweep running' : 'Ready for autonomous sweep');
      }
      if (tabArmAuto) tabArmAuto.classList.toggle('auto-running', active);
      dot.classList.toggle('green', active);
      txt.textContent = active ? `Auto · ${phaseText || 'Sweep'}` : 'Manual';
    }

    function runArmAutoSimStep() {
      if (!armAutoActive || isConnected) return;
      const steps = getArmAutoSteps();
      const step = steps[armAutoIdx % steps.length];
      armAutoIdx = (armAutoIdx + 1) % steps.length;
      armDir.base = step.base;
      armDir.shoulder = step.shoulder;
      armDir.endEffector = step.endEffector;
      updateArmDirUI();
      syncArmKnobsToDir();
      updateArmAutoUI(true, step.label);
      armAutoTimer = setTimeout(runArmAutoSimStep, step.ms);
    }

    function applyRemoteArmAuto(data) {
      if (!data) return;
      armAutoActive = !!data.active;
      clearTimeout(armAutoTimer);
      armAutoTimer = null;
      if (armAutoActive) {
        if (armTimer) { clearInterval(armTimer); armTimer = null; }
        armDir.base = Number(data.base || 0);
        armDir.shoulder = Number(data.shoulder || 0);
        armDir.endEffector = Number(data.endEffector || 0);
        updateArmDirUI();
        syncArmKnobsToDir();
        updateArmAutoUI(true, data.phase || 'Sweep');
      } else {
        updateArmAutoUI(false);
        if (!activeArmSlider) stopArmLocal();
      }
    }

    function setArmAuto(enabled, silent = false) {
      clearTimeout(armAutoTimer);
      armAutoTimer = null;
      if (enabled && !requireActiveHardware()) return;
      armAutoActive = !!enabled;

      if (armAutoActive) {
        activeArmSlider = null;
        if (armTimer) { clearInterval(armTimer); armTimer = null; }
        if (isConnected) {
          socket.emit('arm_auto', { enabled: true });
          updateArmAutoUI(true, 'Starting');
        } else {
          armAutoIdx = 0;
          runArmAutoSimStep();
        }
        if (!silent) logSerial('Robotic Arm Auto Sweep: ON');
      } else {
        if (isConnected && !silent) socket.emit('arm_auto', { enabled: false });
        updateArmAutoUI(false);
        stopArmLocal();
        if (!silent) logSerial('Robotic Arm Auto Sweep: OFF');
      }
    }

    document.getElementById('armAutoBtn').addEventListener('click', () => {
      setArmAuto(!armAutoActive);
    });

    // ---- Robotic Arm Relay (Toggle: pin 11, r 1 / r 0) ----
    let relayOn = false;
    const armRelayBtn = document.getElementById('armRelayBtn');

    function updateRelayUI(on) {
      relayOn = !!on;
      armRelayBtn.classList.toggle('active', relayOn);
      armRelayBtn.setAttribute('aria-pressed', relayOn ? 'true' : 'false');
      armRelayBtn.textContent = relayOn ? '⚡ Relay: ON' : '⚡ Relay';
    }

    function applyRemoteRelay(data) {
      if (!data) return;
      updateRelayUI(!!data.on);
    }

    function setRelay(on, silent = false) {
      const next = !!on;
      if (next && !requireActiveHardware()) return false;
      if (relayOn === next) {
        updateRelayUI(next);
        return true;
      }
      updateRelayUI(next);
      if (isConnected && !silent) socket.emit('relay', { on: next });
      if (!silent) logSerial(`Relay (pin 11): ${next ? 'ON' : 'OFF'}`);
      return true;
    }

    armRelayBtn.addEventListener('click', () => {
      if (!requireActiveHardware()) return;
      setRelay(!relayOn);
    });

    function syncArmStream() {
      updateArmDirUI();
      pushArmDir();
      const moving = armDir.base !== 0 || armDir.shoulder !== 0 || armDir.endEffector !== 0;
      if (moving && !armTimer && !armAutoActive) armTimer = setInterval(pushArmDir, 400);
      if ((!moving || armAutoActive) && armTimer) { clearInterval(armTimer); armTimer = null; }
    }

    function stopArmLocal() {
      activeArmSlider = null;
      document.querySelectorAll('.arm-dir-btn.active').forEach(b => b.classList.remove('active'));
      ARM_SLIDERS.forEach(({ key, knobId }) => {
        const knob = document.getElementById(knobId);
        knob.classList.remove('dragging');
        knob.style.transform = 'translateX(0px)';
        armDir[key] = 0;
      });
      syncArmStream();
    }

    function handleArmSliderMove(clientX) {
      if (!activeArmSlider) return;
      if (!requireActiveHardware()) { stopArmLocal(); return; }
      const { key, track, knob } = activeArmSlider;
      const rect = track.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const maxX = Math.max(20, rect.width / 2 - 18);
      const dx = Math.max(-maxX, Math.min(maxX, clientX - cx));
      knob.style.transform = `translateX(${dx}px)`;
      const nx = +(dx / maxX).toFixed(2);
      const nextDir = Math.abs(nx) < uiConfig.armDeadband ? 0 : (nx > 0 ? 1 : -1);
      if (armDir[key] !== nextDir) {
        armDir[key] = nextDir;
        syncArmStream();
      }
    }

    function resetArmSlider() {
      if (!activeArmSlider) return;
      const { key, knob } = activeArmSlider;
      activeArmSlider = null;
      knob.classList.remove('dragging');
      knob.style.transform = 'translateX(0px)';
      armDir[key] = 0;
      syncArmStream();
    }

    ARM_SLIDERS.forEach(({ key, trackId, knobId }) => {
      const track = document.getElementById(trackId);
      const knob = document.getElementById(knobId);
      track.addEventListener('pointerdown', (e) => {
        e.preventDefault();
        if (armAutoActive) setArmAuto(false);
        if (track.setPointerCapture) track.setPointerCapture(e.pointerId);
        activeArmSlider = { key, track, knob };
        knob.classList.add('dragging');
        handleArmSliderMove(e.clientX);
      });
    });
    window.addEventListener('pointermove', (e) => handleArmSliderMove(e.clientX));
    window.addEventListener('pointerup', resetArmSlider);
    window.addEventListener('pointercancel', resetArmSlider);

    // Momentary joint buttons alongside each arm slider (matching rover D-pad hold behavior)
    document.querySelectorAll('.arm-dir-btn').forEach(btn => {
      const axis = btn.dataset.armAxis;
      const dir = Number(btn.dataset.armDir || 0);
      const release = () => {
        if (!btn.classList.contains('active')) return;
        btn.classList.remove('active');
        armDir[axis] = 0;
        syncArmKnobsToDir();
        syncArmStream();
      };
      btn.addEventListener('pointerdown', (e) => {
        e.preventDefault();
        if (!requireActiveHardware()) return;
        if (armAutoActive) setArmAuto(false);
        if (btn.setPointerCapture) btn.setPointerCapture(e.pointerId);
        document.querySelectorAll(`.arm-dir-btn[data-arm-axis="${axis}"]`).forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        activeArmSlider = null;
        armDir[axis] = dir;
        syncArmKnobsToDir();
        syncArmStream();
      });
      btn.addEventListener('pointerup', release);
      btn.addEventListener('pointercancel', release);
    });
    const releaseAllArmBtns = () => {
      if (document.querySelector('.arm-dir-btn.active')) stopArmLocal();
    };
    const armStopBtn = document.getElementById('armStopBtn');
    if (armStopBtn) armStopBtn.addEventListener('click', stopArmLocal);
    window.addEventListener('blur', releaseAllArmBtns);
    document.addEventListener('visibilitychange', () => { if (document.hidden) releaseAllArmBtns(); });

    window.addEventListener('blur', () => { if (armTimer) stopArmLocal(); });
    document.addEventListener('visibilitychange', () => { if (document.hidden && armTimer) stopArmLocal(); });

    // ==================== PANEL 3: CAMERA (LIVE FEED, DEPTH ESTIMATION & CNN) ====================
    const FEED_PORT = 8081;
    const DETECT_PORT = 8082;
    const FEED_BASE = window.FEED_BASE || `http://${location.hostname}:${FEED_PORT}`;
    const DETECT_BASE = window.DETECT_BASE || `http://${location.hostname}:${DETECT_PORT}`;
    const feedImg = document.getElementById('liveFeedImg');
    const feedStatus = document.getElementById('feedStatus');
    const feedBtn = document.getElementById('liveFeedBtn');
    const depthBtn = document.getElementById('depthFeedBtn');
    const faceBtn = document.getElementById('faceDetBtn');
    const yoloBtn = document.getElementById('yoloDetBtn');
    const yoloFilterBar = document.getElementById('yoloFilterBar');
    const leafCanvasEl = document.getElementById('leafCanvas');
    const camModeTxt = document.getElementById('camModeTxt');

    let feedMode = 'off'; // 'off' | 'live' | 'depth' | 'face' | 'yolo'
    let yoloTarget = 'all'; // 'all' | 'potted plant' | 'bottle'
    let feedRetry = null;
    let depthStatsTimer = null;
    let detectStatsTimer = null;
    let depthStats = { center_m: null, min_m: null, mean_m: null };

    function showFeedStatus(txt) { feedStatus.textContent = txt; feedStatus.hidden = !txt; }

    function updateDepthUI(stats) {
      depthStats = stats || { center_m: null, min_m: null, mean_m: null };
      const fmtM = v => (typeof v === 'number' && Number.isFinite(v)) ? `${v.toFixed(2)} m` : '-- m';
      document.getElementById('depthCenterTxt').textContent = `DIST: ${fmtM(depthStats.center_m)}`;
      document.getElementById('depthMinTxt').textContent = `MIN: ${fmtM(depthStats.min_m)}`;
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

    async function pollDetectStats() {
      if (feedMode !== 'face' && feedMode !== 'yolo') return;
      if (isSimMode && !isConnected) {
        const lbl = feedMode === 'face' ? 'face' : (yoloTarget === 'all' ? 'potted plant, bottle' : yoloTarget);
        document.getElementById('depthCenterTxt').textContent = `DET: ${lbl}`;
        document.getElementById('depthMinTxt').textContent = `SIM ~18 ms`;
        return;
      }
      try {
        const r = await fetch(`${DETECT_BASE}/detect_stats.json`, { cache: 'no-store' });
        if (r.ok) {
          const d = await r.json();
          if (d.error) {
            showFeedStatus(d.error);
          } else {
            const lbl = (d.labels && d.labels.length) ? d.labels.slice(0, 2).join(', ') : 'none';
            document.getElementById('depthCenterTxt').textContent = `DET (${d.count || 0}): ${lbl}`;
            document.getElementById('depthMinTxt').textContent = `${Math.round(d.ms || 0)} ms`;
          }
        }
      } catch (e) { /* detect server offline */ }
    }

    function startDetectPolling() {
      if (detectStatsTimer) return;
      pollDetectStats();
      detectStatsTimer = setInterval(pollDetectStats, 350);
    }

    function stopDetectPolling() {
      if (detectStatsTimer) { clearInterval(detectStatsTimer); detectStatsTimer = null; }
    }

    function sendVisionMode(mode) {
      const vMode = (mode === 'face' || mode === 'yolo') ? mode : 'off';
      if (isConnected) socket.emit('vision_mode', { mode: vMode, target: yoloTarget });
    }

    function startStream(mode) {
      clearTimeout(feedRetry);
      if (mode === 'face' || mode === 'yolo') {
        showFeedStatus(mode === 'face' ? 'Starting MediaPipe Face…' : `Starting YOLO (${yoloTarget})…`);
        feedImg.src = `${DETECT_BASE}/detect.mjpg?t=${Date.now()}`;
        return;
      }
      const ep = mode === 'depth' ? 'depth.mjpg' : 'stream.mjpg';
      showFeedStatus(mode === 'depth' ? 'Connecting to depth stream…' : 'Connecting to camera…');
      feedImg.src = `${FEED_BASE}/${ep}?t=${Date.now()}`;
    }

    function setFeedMode(mode) {
      if (mode === feedMode) mode = 'off';
      feedMode = mode;

      feedBtn.classList.toggle('active', mode === 'live');
      depthBtn.classList.toggle('active', mode === 'depth');
      faceBtn.classList.toggle('active', mode === 'face');
      yoloBtn.classList.toggle('active', mode === 'yolo');

      feedBtn.textContent = mode === 'live' ? '⏹ Live' : '📹 Live';
      depthBtn.textContent = mode === 'depth' ? '⏹ Depth' : '🌊 Depth';
      faceBtn.textContent = mode === 'face' ? '⏹ Face' : '👤 Face';
      yoloBtn.textContent = mode === 'yolo' ? '⏹ YOLO' : '🎯 YOLO';

      yoloFilterBar.hidden = (mode !== 'yolo');
      clearTimeout(feedRetry);
      sendVisionMode(mode);

      if (mode === 'off') {
        leafCanvasEl.hidden = false;
        feedImg.hidden = true;
        feedImg.removeAttribute('src');
        showFeedStatus('');
        stopDepthPolling();
        stopDetectPolling();
        updateDepthUI(null);
        camModeTxt.textContent = 'QRB2210 Vision';
        logSerial('Camera feed: OFF');
        return;
      }

      uploadedLeafImg = null;
      detectedBBox = null;

      if (mode === 'face' || mode === 'yolo') {
        stopDepthPolling();
        startDetectPolling();
      } else {
        stopDetectPolling();
        startDepthPolling();
      }

      if (isSimMode && !isConnected) {
        leafCanvasEl.hidden = false;
        feedImg.hidden = true;
        feedImg.removeAttribute('src');
        showFeedStatus('');
        const labels = { live: 'Sim RGB Feed', depth: 'Sim Stereo Depth', face: 'Sim MediaPipe Face', yolo: `Sim YOLO (${yoloTarget})` };
        camModeTxt.textContent = labels[mode] || 'Sim Vision';
        logSerial(`${labels[mode]}: ON`);
      } else {
        leafCanvasEl.hidden = true;
        feedImg.hidden = false;
        const labels = { live: 'Live RGB Feed', depth: 'Stereo Depth Feed', face: 'MediaPipe Face', yolo: `YOLO (${yoloTarget})` };
        camModeTxt.textContent = labels[mode] || 'Vision';
        startStream(mode);
        logSerial(`${labels[mode]}: ON`);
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
      showFeedStatus(
        (feedMode === 'face' || feedMode === 'yolo')
          ? 'Waiting for vision detector stream…'
          : 'No signal — is spartan_stereo / mjpeg_server running?'
      );
      feedRetry = setTimeout(() => { if (feedMode !== 'off') startStream(feedMode); }, 3000);
    });

    feedBtn.addEventListener('click', () => setFeedMode('live'));
    depthBtn.addEventListener('click', () => setFeedMode('depth'));
    faceBtn.addEventListener('click', () => setFeedMode('face'));
    yoloBtn.addEventListener('click', () => setFeedMode('yolo'));

    document.querySelectorAll('[data-yolo-target]').forEach(btn => {
      btn.addEventListener('click', () => {
        yoloTarget = btn.dataset.yoloTarget;
        document.querySelectorAll('[data-yolo-target]').forEach(b => b.classList.toggle('active', b === btn));
        if (feedMode === 'yolo') {
          camModeTxt.textContent = (isSimMode && !isConnected) ? `Sim YOLO (${yoloTarget})` : `YOLO (${yoloTarget})`;
          sendVisionMode('yolo');
          logSerial(`YOLO COCO target -> ${yoloTarget}`);
        }
      });
    });

    // Save CPU/bandwidth on the board while the tab is hidden
    document.addEventListener('visibilitychange', () => {
      if (feedMode === 'off' || (isSimMode && !isConnected)) return;
      if (document.hidden) {
        clearTimeout(feedRetry);
        feedImg.removeAttribute('src');
        if (feedMode === 'face' || feedMode === 'yolo') sendVisionMode('off');
      } else {
        if (feedMode === 'face' || feedMode === 'yolo') sendVisionMode(feedMode);
        startStream(feedMode);
      }
    });

    document.getElementById('leafUpload').addEventListener('change', (e) => {
      const file = e.target.files[0];
      if (!file) return;
      const img = new Image();
      img.onload = () => { setFeedMode('off'); uploadedLeafImg = img; detectedBBox = null; };
      img.src = URL.createObjectURL(file);
    });

    // ---- Scan Report Log & Google Sheets CSV Export ----
    const LOG_STORAGE_KEY = 'spartan_scan_log_v1';
    let scanLog = [];
    let lastScanSource = 'sim';
    try {
      const saved = JSON.parse(localStorage.getItem(LOG_STORAGE_KEY) || '[]');
      if (Array.isArray(saved)) scanLog = saved;
    } catch (e) { scanLog = []; }

    const logModal = document.getElementById('logModal');
    const scanLogBody = document.getElementById('scanLogBody');
    const scanLogCount = document.getElementById('scanLogCount');

    function saveScanLog() {
      try { localStorage.setItem(LOG_STORAGE_KEY, JSON.stringify(scanLog)); } catch (e) {}
    }

    function renderScanLog() {
      scanLogCount.textContent = String(scanLog.length);
      if (!scanLog.length) {
        scanLogBody.innerHTML = '<tr><td colspan="7" class="log-empty">No scans logged yet. Click Scan Leaf (CNN) to record entries.</td></tr>';
        return;
      }
      scanLogBody.innerHTML = scanLog.map(row => {
        const latStr = row.lat != null ? Number(row.lat).toFixed(5) : '--';
        const lonStr = row.lon != null ? Number(row.lon).toFixed(5) : '--';
        const depStr = row.depthCenter != null ? `${Number(row.depthCenter).toFixed(2)} m` : '--';
        return `<tr>
          <td><strong>${row.id}</strong></td>
          <td>${row.timeShort}</td>
          <td>${latStr}</td>
          <td>${lonStr}</td>
          <td>${row.diagnosis}</td>
          <td>${Math.round(row.conf)}%</td>
          <td>${depStr}</td>
        </tr>`;
      }).join('');
    }

    function csvEsc(v) {
      const s = v == null ? '' : String(v);
      return /[",\n\r]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
    }

    function downloadScanReportCSV() {
      if (!scanLog.length) {
        logSerial('Scan report empty — run Scan Leaf (CNN) first');
        return;
      }
      const header = ['Image', 'Timestamp', 'Latitude', 'Longitude', 'Satellites', 'Heading_Deg', 'Diagnosis', 'Confidence_Pct', 'Center_Depth_m', 'Nearest_Depth_m', 'Source'];
      const lines = [header.join(',')];
      scanLog.forEach(r => {
        lines.push([
          r.id,
          r.timestamp,
          r.lat != null ? Number(r.lat).toFixed(6) : '',
          r.lon != null ? Number(r.lon).toFixed(6) : '',
          r.sats != null ? r.sats : '',
          r.heading != null ? Math.round(r.heading) : '',
          r.diagnosis,
          Math.round(r.conf * 10) / 10,
          r.depthCenter != null ? Number(r.depthCenter).toFixed(3) : '',
          r.depthMin != null ? Number(r.depthMin).toFixed(3) : '',
          r.source || ''
        ].map(csvEsc).join(','));
      });
      const blob = new Blob([lines.join('\r\n') + '\r\n'], { type: 'text/csv;charset=utf-8;' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      const stamp = new Date().toISOString().slice(0, 16).replace(/[:T]/g, '-');
      a.href = url;
      a.download = `spartan_scan_report_${stamp}.csv`;
      document.body.appendChild(a);
      a.click();
      a.remove();
      URL.revokeObjectURL(url);
      logSerial(`Downloaded Sheets CSV report (${scanLog.length} scans)`);
    }

    document.getElementById('downloadReportBtn').addEventListener('click', downloadScanReportCSV);
    document.getElementById('logDownloadBtn').addEventListener('click', downloadScanReportCSV);
    document.getElementById('openLogBtn').addEventListener('click', () => {
      renderScanLog();
      logModal.classList.add('show');
      logModal.setAttribute('aria-hidden', 'false');
    });
    const closeLogModal = () => { logModal.classList.remove('show'); logModal.setAttribute('aria-hidden', 'true'); };
    document.getElementById('logClose').addEventListener('click', closeLogModal);
    logModal.addEventListener('click', e => { if (e.target === logModal) closeLogModal(); });
    window.addEventListener('keydown', e => { if (e.key === 'Escape') closeLogModal(); });
    document.getElementById('logClearBtn').addEventListener('click', () => {
      scanLog = [];
      saveScanLog();
      renderScanLog();
      logSerial('Scan report log cleared');
    });
    renderScanLog();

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

      document.getElementById('confPctTxt').textContent = `${Math.round(res.conf)}%`;
      const offset = 201 - (201 * res.conf) / 100;
      const arc = document.getElementById('confArc');
      arc.style.strokeDashoffset = offset;
      arc.style.stroke = res.sprayMs > 0 ? '#F59E0B' : '#10B981';

      document.getElementById('diseaseNameTxt').textContent = res.title.toUpperCase();

      const navSnap = window.__spartanNav ? window.__spartanNav() : null;
      const now = new Date();
      const entry = {
        id: `img${scanLog.length + 1}`,
        timestamp: now.toISOString(),
        timeShort: now.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' }),
        lat: navSnap && navSnap.lat != null ? navSnap.lat : (isSimMode ? roverState.lat : null),
        lon: navSnap && navSnap.lon != null ? navSnap.lon : (isSimMode ? roverState.lon : null),
        sats: navSnap ? navSnap.sats : null,
        heading: navSnap ? navSnap.heading : null,
        diagnosis: res.title,
        conf: res.conf,
        depthCenter: depthStats.center_m,
        depthMin: depthStats.min_m,
        source: lastScanSource
      };
      scanLog.push(entry);
      saveScanLog();
      renderScanLog();
      logSerial(`Logged ${entry.id}: ${res.title} (${res.conf}%)`);
    }

    document.getElementById('scanLeafBtn').addEventListener('click', () => {
      if (!requireActiveHardware()) return;
      detectedBBox = null;
      scanLaserY = 0;
      setPipelineStep(1);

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
        lastScanSource = source;
        socket.emit('cnn_predict', { source, sample: null, image });
      } else {
        if (feedMode === 'depth' || feedMode === 'face' || feedMode === 'yolo') setFeedMode('off');
        startDepthPolling();
        lastScanSource = uploadedLeafImg ? 'upload' : 'sim';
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
        const hdgRad = ((window.__spartanSimHeading || 0) * Math.PI) / 180;
        const speedStep = roverState.vy * 0.00000035;
        const cosLat = Math.max(0.2, Math.cos((roverState.lat * Math.PI) / 180));
        roverState.lat += speedStep * Math.cos(hdgRad);
        roverState.lon += (speedStep * Math.sin(hdgRad)) / cosLat;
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
        const armSpeedScale = Math.max(10, uiConfig.armSpeedSps || 50) / 50.0;
        armCur.base = (armCur.base + armDir.base * 1.4 * armSpeedScale + 360) % 360;
        armCur.shoulder = Math.max(25, Math.min(160, armCur.shoulder + armDir.shoulder * 1.0 * armSpeedScale));
        armCur.endEffector = Math.max(15, Math.min(165, armCur.endEffector + armDir.endEffector * 1.2 * armSpeedScale));
      }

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

      // Shoulder & End Effector (3rd DOF) kinematics projected by Base Yaw
      const L1 = 70, L2 = 60;
      const shRad = (armCur.shoulder * Math.PI) / 180;
      const r1 = Math.cos(shRad) * L1;
      const z1 = Math.sin(shRad) * L1;

      // End Effector joint pitches relative to the shoulder link (no gripper)
      const eePitch = shRad - ((165 - armCur.endEffector) * Math.PI) / 180;
      const r2 = r1 + Math.cos(eePitch) * L2;
      const z2 = z1 + Math.sin(eePitch) * L2;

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

      // End Effector Stereo Camera Mount (3-DOF tip, no gripper)
      const screenAngle = Math.atan2(j2y - j1y, j2x - j1x);
      aCtx.save();
      aCtx.translate(j2x, j2y);
      aCtx.rotate(screenAngle);

      // Stereo camera FOV cone
      aCtx.fillStyle = 'rgba(56, 189, 248, 0.16)';
      aCtx.beginPath();
      aCtx.moveTo(10, -4);
      aCtx.lineTo(54, -20);
      aCtx.lineTo(54, 12);
      aCtx.closePath();
      aCtx.fill();

      // Stereo camera bar mounted at the 3rd joint tip
      aCtx.fillStyle = '#0F172A';
      aCtx.strokeStyle = '#00B5BC';
      aCtx.lineWidth = 2;
      aCtx.beginPath();
      aCtx.roundRect(-6, -9, 18, 18, 4);
      aCtx.fill();
      aCtx.stroke();

      aCtx.fillStyle = '#38BDF8';
      aCtx.beginPath();
      aCtx.arc(12, -4, 2.2, 0, Math.PI * 2);
      aCtx.arc(12, 4, 2.2, 0, Math.PI * 2);
      aCtx.fill();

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

    function drawSimulatedDetections(W, H) {
      const t = Date.now() / 1000;
      lCtx.fillStyle = '#0B131B';
      lCtx.fillRect(0, 0, W, H);
      lCtx.strokeStyle = 'rgba(148,163,184,0.35)';
      lCtx.lineWidth = 1;
      lCtx.beginPath();
      lCtx.moveTo(W / 2 - 12, H / 2); lCtx.lineTo(W / 2 + 12, H / 2);
      lCtx.moveTo(W / 2, H / 2 - 12); lCtx.lineTo(W / 2, H / 2 + 12);
      lCtx.stroke();

      const boxes = [];
      if (feedMode === 'face') {
        const dx = Math.sin(t * 1.1) * 28;
        boxes.push({ x: W / 2 - 38 + dx, y: 34, w: 76, h: 88, label: 'face 94%', color: '#10B981' });
      } else {
        if (yoloTarget === 'all' || yoloTarget === 'potted plant') {
          boxes.push({ x: 58 + Math.sin(t) * 10, y: 36, w: 112, h: 102, label: 'potted plant 89%', color: '#10B981' });
        }
        if (yoloTarget === 'all' || yoloTarget === 'bottle') {
          boxes.push({ x: 255 + Math.cos(t * 0.9) * 10, y: 42, w: 66, h: 98, label: 'bottle 86%', color: '#38BDF8' });
        }
      }

      boxes.forEach(b => {
        lCtx.strokeStyle = b.color;
        lCtx.lineWidth = 2;
        lCtx.strokeRect(b.x, b.y, b.w, b.h);
        lCtx.fillStyle = b.color;
        lCtx.font = 'bold 10.5px "IBM Plex Mono", monospace';
        lCtx.fillText(b.label, b.x + 2, b.y - 5);
      });
    }

    function drawLeafCanvas() {
      const W = leafCanvas.width, H = leafCanvas.height;
      lCtx.clearRect(0, 0, W, H);

      if (isSimMode && !isConnected) {
        if (feedMode === 'depth') {
          drawSimulatedDepthMap(W, H);
          return;
        }
        if (feedMode === 'face' || feedMode === 'yolo') {
          drawSimulatedDetections(W, H);
          return;
        }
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
    const cpuEl = document.getElementById('cpuTxt');
    if (cpuEl && m && m.value != null) cpuEl.textContent = `${Math.round(m.value)}%`;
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

  // ---- history (Socket.IO / REST, gated by 'resources' scope) ----
  let pendingSampleLoads = {};
  socket.on('samples_result', res => {
    if (!res || !res.ok) return;
    const key = `${res.resource}:${res.start}`;
    const resolve = pendingSampleLoads[key];
    if (resolve) {
      delete pendingSampleLoads[key];
      resolve(Array.isArray(res.samples) ? res.samples : []);
    }
  });

  async function fetchSamples(resource, start, win, keep) {
    if (isConnected) {
      return new Promise(resolve => {
        const key = `${resource}:${start}`;
        pendingSampleLoads[key] = rows => resolve(rows.slice(-keep));
        socket.emit('get_samples', { resource, start, aggr_window: win });
        setTimeout(() => {
          if (pendingSampleLoads[key]) {
            delete pendingSampleLoads[key];
            resolve([]);
          }
        }, 3000);
      });
    }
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
    const nextTab = b.dataset.rtab;
    const activateTab = () => {
      document.querySelectorAll('.res-tab').forEach(x => x.classList.toggle('active', x === b));
      tab = nextTab;
      Object.values(charts).forEach(c => c.hover = -1);
      if (tab === 'live') hint.textContent = 'Live: sampled every 5 s from the UNO Q.';
      drawAll();
      if (tab !== 'live') loadHistory(tab);
    };
    if (nextTab !== 'live') {
      requireScope('resources', 'Resources History', activateTab);
    } else {
      activateTab();
    }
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
    imu: { yaw: 0, roll: 0, pitch: 0, online: false, ts: 0, mpu_ok: false, mag_addr: 'none', recoveries: 0, mag_radius: 0, calibrating: false, phase: 'boot', cal_rem_ms: 0, mission_ready: false },
    gps: { lat: 0, lon: 0, sats: 0, fix: false, chars: 0, online: false, ts: 0 },
  };
  let prevMissionReady = false;
  window.__imuMissionState = { ready: false, phase: 'boot' };

  function updateMissionUI() {
    const pill = $('missionPill');
    const pillTxt = $('missionTxt');
    const banner = $('imuCalBanner');
    const bannerTxt = $('imuCalBannerTxt');
    const skipBtn = $('imuSkipCalBtn');
    const phase = nav.imu.phase || 'boot';
    const remS = Math.max(0, Math.ceil((nav.imu.cal_rem_ms || 0) / 1000));
    const ready = !!nav.imu.mission_ready;

    window.__imuMissionState = { ready, phase };

    if (!isConnected && !isSimMode) {
      if (pill) { pill.className = 'mission-pill'; pillTxt.textContent = 'IMU: Standby'; }
      if (banner) banner.hidden = true;
      return;
    }

    if (isSimMode && !isConnected) {
      if (pill) { pill.className = 'mission-pill ready'; pillTxt.textContent = '✅ Sim Ready — Start Mission'; }
      if (banner) {
        banner.hidden = false;
        banner.className = 'imu-cal-banner ready';
        bannerTxt.textContent = '✅ Sim Mode Ready — Can Start Mission';
        if (skipBtn) skipBtn.hidden = true;
      }
      window.__imuMissionState = { ready: true, phase: 'ready' };
      return;
    }

    if (ready) {
      if (pill) { pill.className = 'mission-pill ready'; pillTxt.textContent = '✅ Ready to Start Mission'; }
      if (banner) {
        banner.hidden = false;
        banner.className = 'imu-cal-banner ready';
        bannerTxt.textContent = '✅ Calibration Done — Ready to Start Mission!';
        if (skipBtn) skipBtn.hidden = true;
      }
      if (!prevMissionReady) {
        logSerial('IMU Calibration complete — Ready to start mission!');
      }
    } else if (phase === 'fault') {
      if (pill) { pill.className = 'mission-pill fault'; pillTxt.textContent = '⚠️ IMU Sensor Fault'; }
      if (banner) {
        banner.hidden = false;
        banner.className = 'imu-cal-banner fault';
        bannerTxt.textContent = '⚠️ IMU not detected — retrying I2C…';
        if (skipBtn) skipBtn.hidden = true;
      }
    } else if (phase === 'mag_cal') {
      const msg = `🧭 Calibrating IMU (${remS}s) — Rotate rover in all directions`;
      if (pill) { pill.className = 'mission-pill calibrating'; pillTxt.textContent = msg; }
      if (banner) {
        banner.hidden = false;
        banner.className = 'imu-cal-banner calibrating';
        bannerTxt.textContent = msg;
        if (skipBtn) skipBtn.hidden = false;
      }
    } else if (phase === 'gyro_cal') {
      const msg = '⏳ Gyro Bias Cal — Keep rover still…';
      if (pill) { pill.className = 'mission-pill calibrating'; pillTxt.textContent = msg; }
      if (banner) {
        banner.hidden = false;
        banner.className = 'imu-cal-banner calibrating';
        bannerTxt.textContent = msg;
        if (skipBtn) skipBtn.hidden = true;
      }
    } else {
      const msg = remS > 0 ? `⏳ Locking Heading (${remS}s)…` : '⏳ Locking Heading…';
      if (pill) { pill.className = 'mission-pill calibrating'; pillTxt.textContent = msg; }
      if (banner) {
        banner.hidden = false;
        banner.className = 'imu-cal-banner calibrating';
        bannerTxt.textContent = `${msg} (keep rover still)`;
        if (skipBtn) skipBtn.hidden = true;
      }
    }
    prevMissionReady = ready;
    if (typeof updateRoverAutoUI === 'function' && !roverAutoActive) {
      updateRoverAutoUI(false);
    }
  }
  let compassUnwrapped = null;
  function unwrappedCompassRot(h) {
    const target = -h;
    if (compassUnwrapped === null) { compassUnwrapped = target; return target; }
    compassUnwrapped += ((target - compassUnwrapped + 540) % 360) - 180;
    return compassUnwrapped;
  }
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
    const joyRing = $('joyCompassRing');
    if (joyRing) {
      joyRing.classList.toggle('live', live);
      if (live) {
        joyRing.style.transform = `rotate(${unwrappedCompassRot(h)}deg)`;
      } else {
        compassUnwrapped = null;
        joyRing.style.transform = 'rotate(0deg)';
      }
    }
    $('navLiveDot').classList.toggle('flash', live || gpsLive());
    updateMissionUI();
    if (!isOpen()) return;

    $('navYaw').textContent = live ? `${Math.round(h) % 360}° ${cardinal(h)}` : 'NO DATA';
    $('navRoll').textContent = live ? `${(ROLL_SIGN * nav.imu.roll).toFixed(1)}°` : '--';
    $('navPitch').textContent = live ? `${(PITCH_SIGN * nav.imu.pitch).toFixed(1)}°` : '--';
    const healthEl = $('navImuHealth');
    if (healthEl) {
      if (!isConnected && isSimMode) {
        healthEl.textContent = 'SIM · 0x0D';
        healthEl.className = 'nav-fix ok';
      } else if (!isConnected) {
        healthEl.textContent = 'OFFLINE';
        healthEl.className = 'nav-fix bad';
      } else {
        const magTag = nav.imu.mag_addr && nav.imu.mag_addr !== 'none' ? nav.imu.mag_addr : 'no mag';
        healthEl.textContent = nav.imu.mpu_ok
          ? `OK · ${magTag} (rec: ${nav.imu.recoveries})`
          : `MPU FAIL (rec: ${nav.imu.recoveries})`;
        healthEl.className = 'nav-fix ' + (nav.imu.mpu_ok ? 'ok' : 'bad');
      }
    }
    const radEl = $('navMagRadius');
    const calMagBtn = $('navCalMagBtn');
    if (radEl) {
      radEl.textContent = nav.imu.calibrating
        ? `${Math.round(nav.imu.mag_radius)} (calibrating…)`
        : (nav.imu.mag_radius > 0 ? `${Math.round(nav.imu.mag_radius)}` : 'uncalibrated');
    }
    if (calMagBtn) {
      calMagBtn.disabled = !!nav.imu.calibrating;
      calMagBtn.textContent = nav.imu.calibrating ? 'Calibrating…' : 'Cal Mag (15s)';
    }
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
    nav.imu = {
      yaw: +m.yaw || 0,
      roll: +m.roll || 0,
      pitch: +m.pitch || 0,
      online: !!m.online,
      mpu_ok: !!m.mpu_ok,
      mag_addr: m.mag_addr || 'none',
      recoveries: m.recoveries | 0,
      mag_radius: +m.mag_radius || 0,
      calibrating: !!m.calibrating,
      phase: m.phase || 'boot',
      cal_rem_ms: m.cal_rem_ms | 0,
      mission_ready: !!m.mission_ready,
      ts: m.online ? Date.now() : 0,
    };
    render();
  });

  const skipCalBtn = $('imuSkipCalBtn');
  if (skipCalBtn) {
    skipCalBtn.addEventListener('click', () => {
      requireScope('imu', 'IMU Calibration', () => {
        if (isConnected) socket.emit('skip_mag_cal', {});
      });
    });
  }

  socket.on('mag_cal_done', res => {
    if (!res) return;
    const hintEl = $('navHint');
    if (hintEl) {
      hintEl.textContent = `Mag Cal done! radius=${res.radius}, off=[${(res.off || []).join(', ')}], scale=[${(res.scale || []).join(', ')}]`;
    }
  });

  $('navCalGyroBtn').addEventListener('click', () => {
    if (!requireActiveHardware()) return;
    requireScope('imu', 'IMU Calibration', () => {
      if (isConnected) socket.emit('recalibrate_imu', {});
      else logSerial('Sim Mode: Gyro zeroed');
    });
  });

  $('navCalMagBtn').addEventListener('click', () => {
    if (!requireActiveHardware()) return;
    requireScope('imu', 'IMU Calibration', () => {
      if (isConnected) {
        socket.emit('start_mag_cal', { duration_ms: 15000 });
        $('navHint').textContent = 'Rotate rover slowly in all directions for 15 s…';
      } else {
        logSerial('Sim Mode: Mag calibration requires live hardware');
      }
    });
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
  window.__spartanSimHeading = 0;
  setInterval(() => {
    if (!isSimMode || isConnected) return;
    const t = Date.now();
    simHdg = norm360(simHdg + roverState.vx * 4);                    // turning right increases heading
    window.__spartanSimHeading = simHdg;
    nav.imu = { yaw: HEADING_SIGN * (simHdg - HEADING_OFFSET), roll: Math.sin(t / 900) * 3,
                pitch: Math.sin(t / 1300) * 2, online: true, mpu_ok: true, mag_addr: '0x0D', recoveries: 0,
                mag_radius: 420, calibrating: false, phase: 'ready', cal_rem_ms: 0, mission_ready: true, ts: t };
    if (++simN % 10 === 0 || simN === 1) {
      nav.gps = { lat: roverState.lat, lon: roverState.lon, sats: 9, fix: true, chars: simN * 8, online: true, ts: t };
      $('satTxt').textContent = 9;
    }
    render();
  }, 100);

  // Expose live GPS + IMU heading snapshot for the Scan Report Log & Waypoint Modal
  window.__spartanNav = () => {
    const gLive = gpsLive() && nav.gps.fix;
    return {
      lat: gLive ? nav.gps.lat : null,
      lon: gLive ? nav.gps.lon : null,
      sats: gpsLive() ? nav.gps.sats : null,
      heading: imuLive() ? heading() : null,
      imuOnline: imuLive(),
      imuReady: !!(imuLive() && nav.imu.mission_ready),
      imuPhase: nav.imu.phase || 'boot',
      gpsOnline: gpsLive(),
      gpsFix: gLive,
    };
  };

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

// ==================== WI-FI / IP ADDRESS POPUP ====================
(function () {
  const modal = document.getElementById('wifiModal');
  const ipEl = document.getElementById('wifiIpTxt');
  const hostEl = document.getElementById('wifiHostTxt');
  const ifaceEl = document.getElementById('wifiIfaceTxt');
  const urlEl = document.getElementById('wifiUrlTxt');
  const hintEl = document.getElementById('wifiHint');
  const copyBtn = document.getElementById('wifiCopyBtn');
  let currentIp = '';
  let wifiPoll = null;

  function applyWifiInfo(d) {
    currentIp = d.ip || location.hostname || '127.0.0.1';
    ipEl.textContent = currentIp;
    hostEl.textContent = d.hostname || location.hostname || '--';
    const extra = Array.isArray(d.all) && d.all.length > 1
      ? ` (${d.all.map(a => `${a.iface}: ${a.ip}`).join(', ')})`
      : '';
    ifaceEl.textContent = (d.interface || '--') + extra;
    hintEl.textContent = `Live IP from UNO Q (updated ${new Date().toLocaleTimeString()}).`;
  }

  socket.on('network_info_result', d => {
    if (!d || !d.ok) return;
    applyWifiInfo(d);
  });

  async function refreshWifiInfo() {
    urlEl.textContent = location.origin || location.hostname || 'localhost';
    if (!isScopeUnlocked('wifi')) {
      currentIp = '';
      ipEl.textContent = '🔒 Locked';
      hostEl.textContent = 'Locked';
      ifaceEl.textContent = 'Unlock Wi-Fi to view IP & interface';
      hintEl.textContent = 'Click "🔒 Locked" above or "Copy IP" to enter the master password.';
      return;
    }
    if (isConnected) {
      socket.emit('get_network_info', {});
      return;
    }
    currentIp = location.hostname || '127.0.0.1';
    ipEl.textContent = currentIp;
    hostEl.textContent = location.hostname || 'local';
    ifaceEl.textContent = isSimMode ? 'Simulated / Browser Host' : 'Browser Host (UNO Q offline)';
    hintEl.textContent = 'Offline — showing current browser host.';
  }

  const open = () => {
    modal.classList.add('show');
    modal.setAttribute('aria-hidden', 'false');
    refreshWifiInfo();
    clearInterval(wifiPoll);
    wifiPoll = setInterval(refreshWifiInfo, 2000);
  };
  const close = () => {
    modal.classList.remove('show');
    modal.setAttribute('aria-hidden', 'true');
    clearInterval(wifiPoll);
    wifiPoll = null;
  };

  document.getElementById('wifiBtn').addEventListener('click', open);
  document.getElementById('wifiClose').addEventListener('click', close);
  modal.addEventListener('click', e => { if (e.target === modal) close(); });
  window.addEventListener('keydown', e => { if (e.key === 'Escape') close(); });

  copyBtn.addEventListener('click', () => {
    requireScope('wifi', 'Wi-Fi & Network Info', async () => {
      await refreshWifiInfo();
      if (!currentIp) return;
      try {
        await navigator.clipboard.writeText(currentIp);
        copyBtn.textContent = 'Copied!';
        setTimeout(() => { copyBtn.textContent = 'Copy IP'; }, 1500);
      } catch (e) {
        hintEl.textContent = `Copy manually: ${currentIp}`;
      }
    });
  });
})();

// ==================== LIVE FOOTER CLOCK ====================
(function () {
  const el = document.getElementById('liveTimeTxt');
  if (!el) return;
  function tickClock() {
    el.textContent = `🕒 ${new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' })}`;
  }
  tickClock();
  setInterval(tickClock, 1000);
})();

// ==================== CONTROL PANEL (PWM, DURATIONS & UI CONFIGS) ====================
let stopTimedDriveUI = () => {};
(function () {
  const modal = document.getElementById('ctrlModal');
  const openBtn = document.getElementById('ctrlBtn');
  const closeBtn = document.getElementById('ctrlClose');
  const applyBtn = document.getElementById('ctrlApplyBtn');
  const saveBtn = document.getElementById('ctrlSaveBtn');
  const resetBtn = document.getElementById('ctrlResetBtn');
  const badge = document.getElementById('ctrlStatusBadge');
  const hint = document.getElementById('ctrlHint');
  const pwmPreview = document.getElementById('ctrlPwmPreview');

  const testPwmL = document.getElementById('testPwmL');
  const testPwmR = document.getElementById('testPwmR');
  const testPwmDurMs = document.getElementById('testPwmDurMs');
  const testPwmRunBtn = document.getElementById('testPwmRunBtn');
  const testPwmStopBtn = document.getElementById('testPwmStopBtn');
  const testPwmStatus = document.getElementById('testPwmStatus');

  let timedSimTimer = null;
  let timedCountdownTimer = null;
  let timedEndMs = 0;

  function setStatusBadge(mode, text) {
    badge.className = 'ctrl-badge' + (mode ? ` ${mode}` : '');
    badge.textContent = text;
  }

  function clampNum(val, lo, hi, fallback, asInt = false) {
    const n = Number(val);
    if (!Number.isFinite(n)) return fallback;
    const c = Math.max(lo, Math.min(hi, n));
    return asInt ? Math.round(c) : +c.toFixed(3);
  }

  function bindRangeAndNum(rangeId, numId, lo, hi) {
    const r = document.getElementById(rangeId);
    const n = document.getElementById(numId);
    r.addEventListener('input', () => {
      n.value = r.value;
      markDirty();
      refreshPreviews();
    });
    n.addEventListener('input', () => {
      const v = clampNum(n.value, lo, hi, Number(r.value), true);
      r.value = v;
      markDirty();
      refreshPreviews();
    });
  }

  function bindRangeAndLabel(rangeId, labelId, fmt) {
    const r = document.getElementById(rangeId);
    const l = document.getElementById(labelId);
    r.addEventListener('input', () => {
      l.textContent = fmt(Number(r.value));
      markDirty();
    });
  }

  function markDirty() {
    setStatusBadge('dirty', 'Unsaved Edits');
  }

  function readFormConfig() {
    return {
      fwdPwm: clampNum(document.getElementById('cfgFwdPwmNum').value, 0, 255, uiConfig.fwdPwm, true),
      revPwm: clampNum(document.getElementById('cfgRevPwmNum').value, 0, 255, uiConfig.revPwm, true),
      leftPwm: clampNum(document.getElementById('cfgLeftPwmNum').value, 0, 255, uiConfig.leftPwm, true),
      rightPwm: clampNum(document.getElementById('cfgRightPwmNum').value, 0, 255, uiConfig.rightPwm, true),
      joyDeadzone: clampNum(document.getElementById('cfgJoyDeadzone').value, 0.05, 0.40, uiConfig.joyDeadzone),
      armDeadband: clampNum(document.getElementById('cfgArmDeadband').value, 0.05, 0.40, uiConfig.armDeadband),
      armSpeedSps: clampNum(document.getElementById('cfgArmSpeedSps').value, 10, 200, uiConfig.armSpeedSps, true),
      watchdogS: clampNum(document.getElementById('cfgWatchdogS').value, 0.2, 3.0, uiConfig.watchdogS),
      patrolSpeed: clampNum(document.getElementById('cfgPatrolSpeed').value, 0.1, 1.0, uiConfig.patrolSpeed),
      patrolFwdS: clampNum(document.getElementById('cfgPatrolFwdS').value, 0.5, 10.0, uiConfig.patrolFwdS),
      patrolTurnS: clampNum(document.getElementById('cfgPatrolTurnS').value, 0.3, 5.0, uiConfig.patrolTurnS),
      patrolPauseS: clampNum(document.getElementById('cfgPatrolPauseS').value, 0.1, 5.0, uiConfig.patrolPauseS),
      armSweepS: clampNum(document.getElementById('cfgArmSweepS').value, 0.3, 5.0, uiConfig.armSweepS),
      armDipS: clampNum(document.getElementById('cfgArmDipS').value, 0.3, 5.0, uiConfig.armDipS),
      armHoldS: clampNum(document.getElementById('cfgArmHoldS').value, 0.1, 5.0, uiConfig.armHoldS),
      relayPulseMs: clampNum(document.getElementById('cfgRelayPulseMs').value, 50, 15000, uiConfig.relayPulseMs, true),
      buzzerBeepMs: clampNum(document.getElementById('cfgBuzzerBeepMs').value, 30, 5000, uiConfig.buzzerBeepMs, true),
      toastDurationMs: clampNum(document.getElementById('cfgToastDurationMs').value, 1000, 8000, uiConfig.toastDurationMs, true),
      theme: document.getElementById('cfgTheme').value === 'dark' ? 'dark' : 'light',
      simDefault: !!document.getElementById('cfgSimDefault').checked,
    };
  }

  function refreshPreviews() {
    const f = Number(document.getElementById('cfgFwdPwmNum').value || 0);
    const b = Number(document.getElementById('cfgRevPwmNum').value || 0);
    const l = Number(document.getElementById('cfgLeftPwmNum').value || 0);
    const r = Number(document.getElementById('cfgRightPwmNum').value || 0);
    pwmPreview.textContent = `Fwd: +${f}/+${f} · Rev: -${b}/-${b} · L: -${l}/+${l} · R: +${r}/-${r}`;
  }

  function writeFormConfig(cfg) {
    document.getElementById('cfgFwdPwm').value = cfg.fwdPwm;
    document.getElementById('cfgFwdPwmNum').value = cfg.fwdPwm;
    document.getElementById('cfgRevPwm').value = cfg.revPwm;
    document.getElementById('cfgRevPwmNum').value = cfg.revPwm;
    document.getElementById('cfgLeftPwm').value = cfg.leftPwm;
    document.getElementById('cfgLeftPwmNum').value = cfg.leftPwm;
    document.getElementById('cfgRightPwm').value = cfg.rightPwm;
    document.getElementById('cfgRightPwmNum').value = cfg.rightPwm;

    document.getElementById('cfgJoyDeadzone').value = cfg.joyDeadzone;
    document.getElementById('cfgJoyDeadzoneVal').textContent = Number(cfg.joyDeadzone).toFixed(2);
    document.getElementById('cfgArmDeadband').value = cfg.armDeadband;
    document.getElementById('cfgArmDeadbandVal').textContent = Number(cfg.armDeadband).toFixed(2);
    document.getElementById('cfgArmSpeedSps').value = cfg.armSpeedSps;
    document.getElementById('cfgArmSpeedSpsVal').textContent = `${cfg.armSpeedSps} sps`;
    document.getElementById('cfgWatchdogS').value = cfg.watchdogS;

    document.getElementById('cfgPatrolSpeed').value = cfg.patrolSpeed;
    document.getElementById('cfgPatrolSpeedVal').textContent = `${Math.round(cfg.patrolSpeed * 100)}%`;
    document.getElementById('cfgPatrolFwdS').value = cfg.patrolFwdS;
    document.getElementById('cfgPatrolTurnS').value = cfg.patrolTurnS;
    document.getElementById('cfgPatrolPauseS').value = cfg.patrolPauseS;
    document.getElementById('cfgArmSweepS').value = cfg.armSweepS;
    document.getElementById('cfgArmDipS').value = cfg.armDipS;
    document.getElementById('cfgArmHoldS').value = cfg.armHoldS;

    document.getElementById('cfgRelayPulseMs').value = cfg.relayPulseMs;
    document.getElementById('cfgBuzzerBeepMs').value = cfg.buzzerBeepMs;
    document.getElementById('cfgToastDurationMs').value = cfg.toastDurationMs;
    document.getElementById('cfgTheme').value = cfg.theme;
    document.getElementById('cfgSimDefault').checked = !!cfg.simDefault;
    refreshPreviews();
  }

  function applySessionConfig(cfg, logChange = true) {
    uiConfig = { ...cfg };
    writeFormConfig(uiConfig);
    applyTheme(uiConfig.theme);
    ctrlSessionModified = true;
    setStatusBadge('session', 'Session Only');
    if (isConnected) socket.emit('update_config', uiConfig);
    if (logChange) {
      hint.textContent = 'Applied for this session only (reverts to code defaults on reload).';
      logSerial(`Session config applied: F=${uiConfig.fwdPwm} B=${uiConfig.revPwm} L=${uiConfig.leftPwm} R=${uiConfig.rightPwm}`);
    }
  }

  bindRangeAndNum('cfgFwdPwm', 'cfgFwdPwmNum', 0, 255);
  bindRangeAndNum('cfgRevPwm', 'cfgRevPwmNum', 0, 255);
  bindRangeAndNum('cfgLeftPwm', 'cfgLeftPwmNum', 0, 255);
  bindRangeAndNum('cfgRightPwm', 'cfgRightPwmNum', 0, 255);
  bindRangeAndLabel('cfgPatrolSpeed', 'cfgPatrolSpeedVal', v => `${Math.round(v * 100)}%`);
  bindRangeAndLabel('cfgArmSpeedSps', 'cfgArmSpeedSpsVal', v => `${Math.round(v)} sps`);
  bindRangeAndLabel('cfgJoyDeadzone', 'cfgJoyDeadzoneVal', v => v.toFixed(2));
  bindRangeAndLabel('cfgArmDeadband', 'cfgArmDeadbandVal', v => v.toFixed(2));

  ['cfgPatrolFwdS', 'cfgPatrolTurnS', 'cfgPatrolPauseS', 'cfgArmSweepS', 'cfgArmDipS',
   'cfgArmHoldS', 'cfgRelayPulseMs', 'cfgBuzzerBeepMs', 'cfgWatchdogS',
   'cfgToastDurationMs', 'cfgTheme', 'cfgSimDefault'].forEach(id => {
    document.getElementById(id).addEventListener('change', markDirty);
  });

  applyBtn.addEventListener('click', () => {
    requireScope('controls', 'Control Panel Actions', () => {
      applySessionConfig(readFormConfig(), true);
    });
  });

  saveBtn.addEventListener('click', () => {
    requireScope('controls', 'Control Panel Actions', () => {
      const next = readFormConfig();
      uiConfig = { ...next };
      writeFormConfig(uiConfig);
      applyTheme(uiConfig.theme);
      if (!isConnected) {
        ctrlSessionModified = true;
        setStatusBadge('session', 'Session Only');
        hint.textContent = 'UNO Q offline — applied for this session only. Connect to UNO Q to save into source files.';
        logSerial('Save to Code requires UNO Q connection (applied to session only)');
        return;
      }
      ctrlSessionModified = false;
      setStatusBadge('dirty', 'Saving…');
      hint.textContent = 'Writing defaults to python/main.py, assets/app.js and sketch/sketch.ino…';
      socket.emit('save_config', uiConfig);
    });
  });

  resetBtn.addEventListener('click', () => {
    requireScope('controls', 'Control Panel Actions', () => {
      uiConfig = { ...DEFAULT_UI_CONFIG };
      ctrlSessionModified = false;
      writeFormConfig(uiConfig);
      applyTheme(uiConfig.theme);
      if (isConnected) socket.emit('update_config', uiConfig);
      setStatusBadge('', 'Code Defaults');
      hint.textContent = 'Reverted to saved code defaults.';
      logSerial('Control Panel reset to code defaults');
    });
  });

  // ---- Timed PWM Runner ----
  function startCountdown(durationMs, labelPrefix) {
    clearInterval(timedCountdownTimer);
    timedEndMs = Date.now() + durationMs;
    const tick = () => {
      const rem = Math.max(0, timedEndMs - Date.now());
      testPwmStatus.textContent = rem > 0 ? `${labelPrefix} (${(rem / 1000).toFixed(1)}s)` : 'Idle';
      if (rem <= 0) {
        clearInterval(timedCountdownTimer);
        timedCountdownTimer = null;
      }
    };
    tick();
    timedCountdownTimer = setInterval(tick, 100);
  }

  stopTimedDriveUI = (silent = false) => {
    clearTimeout(timedSimTimer);
    timedSimTimer = null;
    clearInterval(timedCountdownTimer);
    timedCountdownTimer = null;
    testPwmStatus.textContent = 'Idle';
    if (!silent && isConnected) {
      socket.emit('timed_drive', { left_pwm: 0, right_pwm: 0, duration_ms: 50 });
    } else if (!silent && isSimMode) {
      stopDriveLocal();
    }
  };

  document.querySelectorAll('[data-pwm-preset]').forEach(btn => {
    btn.addEventListener('click', () => {
      const cfg = readFormConfig();
      const kind = btn.dataset.pwmPreset;
      if (kind === 'fwd') { testPwmL.value = cfg.fwdPwm; testPwmR.value = cfg.fwdPwm; }
      else if (kind === 'rev') { testPwmL.value = -cfg.revPwm; testPwmR.value = -cfg.revPwm; }
      else if (kind === 'left') { testPwmL.value = -cfg.leftPwm; testPwmR.value = cfg.leftPwm; }
      else if (kind === 'right') { testPwmL.value = cfg.rightPwm; testPwmR.value = -cfg.rightPwm; }
    });
  });

  testPwmRunBtn.addEventListener('click', () => {
    if (!requireActiveHardware()) return;
    requireScope('controls', 'Timed PWM Runner', () => {
      if (roverAutoActive) setRoverAuto(false);
      const lPwm = clampNum(testPwmL.value, -255, 255, 0, true);
      const rPwm = clampNum(testPwmR.value, -255, 255, 0, true);
      const durMs = clampNum(testPwmDurMs.value, 50, 15000, 1500, true);
      testPwmL.value = lPwm;
      testPwmR.value = rPwm;
      testPwmDurMs.value = durMs;

      if (isConnected) {
        socket.emit('timed_drive', { left_pwm: lPwm, right_pwm: rPwm, duration_ms: durMs });
        startCountdown(durMs, `${lPwm}/${rPwm}`);
        logSerial(`Timed PWM: L=${lPwm} R=${rPwm} (${durMs} ms)`);
      } else {
        clearTimeout(timedSimTimer);
        roverState.rpmL = Math.round(lPwm * 1.3);
        roverState.rpmR = Math.round(rPwm * 1.3);
        const dirTxt = (lPwm === 0 && rPwm === 0) ? 'STOP' : `PWM ${lPwm}/${rPwm}`;
        roverState.dir = dirTxt;
        document.getElementById('roverStateTxt').textContent = dirTxt;
        document.getElementById('roverVecTxt').textContent = `${dirTxt} (${durMs}ms)`;
        startCountdown(durMs, `${lPwm}/${rPwm}`);
        timedSimTimer = setTimeout(() => {
          stopTimedDriveUI(true);
          stopDriveLocal();
        }, durMs);
        logSerial(`Sim Timed PWM: L=${lPwm} R=${rPwm} (${durMs} ms)`);
      }
    });
  });

  testPwmStopBtn.addEventListener('click', () => {
    stopTimedDriveUI(false);
  });

  // ---- Relay Pulse & Buzzer Beep ----
  let pulseSimTimer = null;
  document.getElementById('ctrlRelayPulseBtn').addEventListener('click', () => {
    if (!requireActiveHardware()) return;
    requireScope('controls', 'Control Panel Actions', () => {
      const ms = clampNum(document.getElementById('cfgRelayPulseMs').value, 50, 15000, 1000, true);
      document.getElementById('cfgRelayPulseMs').value = ms;
      if (isConnected) {
        socket.emit('relay_pulse', { duration_ms: ms });
      } else {
        clearTimeout(pulseSimTimer);
        setRelay(true, true);
        pulseSimTimer = setTimeout(() => setRelay(false, true), ms);
      }
      logSerial(`Relay pulse (pin 11): ${ms} ms`);
    });
  });

  let beepSimTimer = null;
  document.getElementById('ctrlBuzzerBeepBtn').addEventListener('click', () => {
    if (!requireActiveHardware()) return;
    requireScope('controls', 'Control Panel Actions', () => {
      const ms = clampNum(document.getElementById('cfgBuzzerBeepMs').value, 30, 5000, 300, true);
      document.getElementById('cfgBuzzerBeepMs').value = ms;
      if (isConnected) {
        socket.emit('buzzer_beep', { duration_ms: ms });
      } else {
        clearTimeout(beepSimTimer);
        setBuzzer(true, true);
        beepSimTimer = setTimeout(() => setBuzzer(false, true), ms);
      }
      logSerial(`Buzzer beep (pin 10): ${ms} ms`);
    });
  });

  // ---- Socket sync listeners ----
  socket.on('config_state', data => {
    if (!data || !data.config) return;
    uiConfig = { ...uiConfig, ...data.config };
    writeFormConfig(uiConfig);
    if (data.saved) {
      setStatusBadge('saved', 'Saved to Code ✓');
    }
  });

  socket.on('save_config_result', res => {
    if (!res) return;
    if (res.ok) {
      setStatusBadge('saved', 'Saved to Code ✓');
      const files = Array.isArray(res.saved_files) ? res.saved_files.join(', ') : 'source files';
      hint.textContent = `Saved into ${files}. Reload/restart will keep these defaults.`;
    } else {
      setStatusBadge('session', 'Save Failed');
      hint.textContent = `Save to code failed: ${res.error || 'unknown error'}`;
    }
  });

  socket.on('timed_drive_state', st => {
    if (!st) return;
    if (st.active) {
      startCountdown(Number(st.remaining_ms || 0), `${st.left_pwm}/${st.right_pwm}`);
    } else {
      clearInterval(timedCountdownTimer);
      timedCountdownTimer = null;
      testPwmStatus.textContent = 'Idle';
    }
  });

  // ---- Modal open / close ----
  const open = () => {
    writeFormConfig(uiConfig);
    modal.classList.add('show');
    modal.setAttribute('aria-hidden', 'false');
    openBtn.classList.add('active');
  };
  const close = () => {
    modal.classList.remove('show');
    modal.setAttribute('aria-hidden', 'true');
    openBtn.classList.remove('active');
  };

  openBtn.addEventListener('click', open);
  closeBtn.addEventListener('click', close);
  modal.addEventListener('click', e => { if (e.target === modal) close(); });
  window.addEventListener('keydown', e => { if (e.key === 'Escape' && modal.classList.contains('show')) close(); });

  writeFormConfig(uiConfig);
})();

// ==================== WAYPOINT MISSION (MAP + ROUTE STORE + AUTONOMOUS NAV) ====================
(function () {
  const DRAFT_KEY = 'spartan_waypoints_v1';
  const ROUTES_CACHE_KEY = 'spartan_routes_v1';
  const EARTH_R_M = 6371000.0;
  const METERS_PER_DEG = 111320.0;

  const $ = id => document.getElementById(id);
  const modal = $('waypointModal');
  const headerBtn = $('waypointBtn');
  const closeBtn = $('wpClose');
  const mapEl = $('wpMap');
  const coordInput = $('wpCoordInput');
  const addCoordBtn = $('wpAddCoordBtn');
  const clickAddBtn = $('wpClickAddBtn');
  const centerRoverBtn = $('wpCenterRoverBtn');
  const addCurGpsBtn = $('wpAddCurGpsBtn');
  const clearBtn = $('wpClearBtn');
  const wpListEl = $('wpList');
  const wpCountTxt = $('wpCountTxt');
  const openGmapsRoute = $('wpOpenGmapsRoute');
  const mapModeBadge = $('wpMapModeBadge');
  const imuBadge = $('wpImuBadge');
  const gpsBadge = $('wpGpsBadge');
  const missionBadge = $('wpMissionBadge');
  const hintEl = $('wpHint');

  const routeSelect = $('wpRouteSelect');
  const routeLoadBtn = $('wpRouteLoadBtn');
  const routeSaveBtn = $('wpRouteSaveBtn');
  const routeSaveAsBtn = $('wpRouteSaveAsBtn');
  const routeDeleteBtn = $('wpRouteDeleteBtn');
  const routeImportInput = $('wpRouteImportInput');
  const exportJsonBtn = $('wpExportJsonBtn');
  const exportGpxBtn = $('wpExportGpxBtn');

  const radiusInput = $('wpRadiusInput');
  const cruiseInput = $('wpCruiseInput');
  const turnInput = $('wpTurnInput');
  const beepCheck = $('wpBeepCheck');
  const startBtn = $('wpStartBtn');
  const stopBtn = $('wpStopBtn');

  // ---- Pure math & coordinate parsers (also exported on window.__spartanWaypointUtils) ----
  const toRad = d => (d * Math.PI) / 180;
  const toDeg = r => (r * 180) / Math.PI;
  const norm360 = d => ((d % 360) + 360) % 360;
  const wrap180 = d => ((d + 180) % 360 + 360) % 360 - 180;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  function haversineM(lat1, lon1, lat2, lon2) {
    const p1 = toRad(lat1), p2 = toRad(lat2);
    const dp = toRad(lat2 - lat1), dl = toRad(lon2 - lon1);
    const a = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * (Math.sin(dl / 2) ** 2);
    return EARTH_R_M * 2 * Math.atan2(Math.sqrt(a), Math.sqrt(Math.max(0, 1 - a)));
  }

  function bearingDeg(lat1, lon1, lat2, lon2) {
    const p1 = toRad(lat1), p2 = toRad(lat2), dl = toRad(lon2 - lon1);
    const y = Math.sin(dl) * Math.cos(p2);
    const x = Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl);
    return norm360(toDeg(Math.atan2(y, x)));
  }

  function toMetricXY(lat, lon, anchor) {
    const cosLat = Math.max(0.1, Math.cos(toRad(anchor.lat)));
    return {
      x: (lon - anchor.lon) * cosLat * METERS_PER_DEG,
      y: (lat - anchor.lat) * METERS_PER_DEG,
    };
  }

  function fromMetricXY(x, y, anchor) {
    const cosLat = Math.max(0.1, Math.cos(toRad(anchor.lat)));
    return {
      lat: +(anchor.lat + y / METERS_PER_DEG).toFixed(7),
      lon: +(anchor.lon + x / (cosLat * METERS_PER_DEG)).toFixed(7),
    };
  }

  function parseWaypointInput(raw) {
    const txt = String(raw || '').trim();
    if (!txt) return { error: 'Enter coordinates (lat, lon) or paste a Google Maps URL.' };
    if (/maps\.app\.goo\.gl|goo\.gl\/maps/i.test(txt)) {
      return { error: 'Shortened Google Maps links cannot expand offline. Open it in browser and paste the full URL or lat, lon.' };
    }
    const patterns = [
      /@(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)/,
      /[?&](?:q|ll|query|destination|sll|cp)=(-?\d+(?:\.\d+)?)(?:%2C|[,\s+])+(-?\d+(?:\.\d+)?)/i,
      /!3d(-?\d+(?:\.\d+)?)!4d(-?\d+(?:\.\d+)?)/,
      /^\s*(-?\d+(?:\.\d+)?)\s*[,\s;]\s*(-?\d+(?:\.\d+)?)\s*$/,
    ];
    for (const pat of patterns) {
      const m = txt.match(pat);
      if (m) {
        const lat = Number(m[1]), lon = Number(m[2]);
        if (Number.isFinite(lat) && Number.isFinite(lon) && lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180) {
          return { lat: +lat.toFixed(7), lon: +lon.toFixed(7) };
        }
      }
    }
    return { error: 'Could not find valid coordinates. Example: 17.05420, 74.26380 or Google Maps URL.' };
  }

  function parseGpxText(xmlText) {
    const doc = new DOMParser().parseFromString(xmlText, 'application/xml');
    if (doc.querySelector('parsererror')) throw new Error('Invalid GPX XML');
    const nodes = [...doc.querySelectorAll('rtept, wpt, trkpt')];
    const pts = [];
    nodes.forEach((n, i) => {
      const lat = Number(n.getAttribute('lat'));
      const lon = Number(n.getAttribute('lon'));
      if (Number.isFinite(lat) && Number.isFinite(lon) && lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180) {
        const nameEl = n.querySelector('name');
        const label = (nameEl && nameEl.textContent ? nameEl.textContent.trim() : `WP${i + 1}`).slice(0, 40);
        pts.push({ lat: +lat.toFixed(7), lon: +lon.toFixed(7), label, pass_through: false });
      }
    });
    if (!pts.length) throw new Error('No <wpt>, <rtept>, or <trkpt> coordinates found in GPX');
    const nameNode = doc.querySelector('rte > name, metadata > name, trk > name');
    return {
      name: nameNode && nameNode.textContent ? nameNode.textContent.trim().slice(0, 64) : '',
      waypoints: pts.slice(0, 50),
    };
  }

  function buildGpxText(name, wps) {
    const esc = s => String(s).replace(/[<>&'"]/g, c => ({ '<': '&lt;', '>': '&gt;', '&': '&amp;', "'": '&apos;', '"': '&quot;' }[c]));
    const wptTags = wps.map((w, i) =>
      `  <wpt lat="${w.lat.toFixed(7)}" lon="${w.lon.toFixed(7)}"><name>${esc(w.label || `WP${i + 1}`)}</name></wpt>`
    ).join('\n');
    const rtePts = wps.map((w, i) =>
      `    <rtept lat="${w.lat.toFixed(7)}" lon="${w.lon.toFixed(7)}"><name>${esc(w.label || `WP${i + 1}`)}</name></rtept>`
    ).join('\n');
    return `<?xml version="1.0" encoding="UTF-8"?>\n<gpx version="1.1" creator="SpartanRover">\n${wptTags}\n  <rte>\n    <name>${esc(name || 'Spartan Route')}</name>\n${rtePts}\n  </rte>\n</gpx>\n`;
  }

  window.__spartanWaypointUtils = { haversineM, bearingDeg, wrap180, toMetricXY, fromMetricXY, parseWaypointInput };

  // ---- Waypoint & Route State ----
  let waypoints = [];
  let savedRoutes = [];
  let currentRouteName = '';
  let clickToAdd = true;

  let missionActive = false;
  let missionWpIdx = 0;
  let simTimer = null;
  let simPauseUntil = 0;
  let lastMissionTelem = null;

  function readSettings() {
    return {
      arrivalRadiusM: clamp(Number(radiusInput.value) || 2.5, 0.5, 25.0),
      cruiseSpeed: clamp(Number(cruiseInput.value) || 0.6, 0.2, 1.0),
      turnSpeed: clamp(Number(turnInput.value) || 0.6, 0.2, 1.0),
      beepOnReach: !!beepCheck.checked,
    };
  }

  function writeSettings(s) {
    if (!s || typeof s !== 'object') return;
    if (s.arrivalRadiusM != null) radiusInput.value = clamp(Number(s.arrivalRadiusM), 0.5, 25.0);
    if (s.cruiseSpeed != null) cruiseInput.value = clamp(Number(s.cruiseSpeed), 0.2, 1.0).toFixed(2);
    if (s.turnSpeed != null) turnInput.value = clamp(Number(s.turnSpeed), 0.2, 1.0).toFixed(2);
    if (s.beepOnReach != null) beepCheck.checked = !!s.beepOnReach;
  }

  function saveDraft() {
    try {
      localStorage.setItem(DRAFT_KEY, JSON.stringify({
        name: currentRouteName,
        waypoints,
        settings: readSettings(),
      }));
    } catch (e) {}
  }

  function loadDraft() {
    try {
      const raw = JSON.parse(localStorage.getItem(DRAFT_KEY) || 'null');
      if (raw && Array.isArray(raw.waypoints)) {
        waypoints = raw.waypoints.filter(w => w && Number.isFinite(+w.lat) && Number.isFinite(+w.lon)).map((w, i) => ({
          lat: +Number(w.lat).toFixed(7),
          lon: +Number(w.lon).toFixed(7),
          label: String(w.label || `WP${i + 1}`).slice(0, 40),
          pass_through: !!w.pass_through,
        }));
        currentRouteName = String(raw.name || '');
        if (raw.settings) writeSettings(raw.settings);
      }
    } catch (e) {}
    try {
      const cached = JSON.parse(localStorage.getItem(ROUTES_CACHE_KEY) || '[]');
      if (Array.isArray(cached)) savedRoutes = cached;
    } catch (e) { savedRoutes = []; }
  }

  function saveRoutesCache() {
    try { localStorage.setItem(ROUTES_CACHE_KEY, JSON.stringify(savedRoutes)); } catch (e) {}
  }

  function renderRouteSelect() {
    const prev = currentRouteName;
    routeSelect.innerHTML = '<option value="">(Unsaved Draft)</option>';
    savedRoutes.forEach(r => {
      const opt = document.createElement('option');
      opt.value = r.name;
      opt.textContent = `${r.name} (${(r.waypoints || []).length} pts)`;
      routeSelect.appendChild(opt);
    });
    routeSelect.value = savedRoutes.some(r => r.name === prev) ? prev : '';
  }

  function getRoverPose() {
    const snap = window.__spartanNav ? window.__spartanNav() : {};
    const hasFix = !!(snap.gpsFix && snap.lat != null && snap.lon != null);
    const lat = hasFix ? snap.lat : roverState.lat;
    const lon = hasFix ? snap.lon : roverState.lon;
    const hdg = snap.heading != null ? snap.heading : (window.__spartanSimHeading || 0);
    return {
      lat,
      lon,
      heading: hdg,
      hasFix,
      imuOnline: !!snap.imuOnline,
      imuReady: !!snap.imuReady,
      imuPhase: snap.imuPhase || 'boot',
      gpsOnline: !!snap.gpsOnline,
    };
  }

  // ---- Leaflet Map + Tile Fallback Chain (local -> online -> L.CRS.Simple metric grid) ----
  let map = null;
  let activeLayerPref = 'auto'; // 'auto' | 'osm' | 'satellite' | 'metric'
  let activeRenderMode = 'metric'; // 'local' | 'osm' | 'satellite' | 'metric'
  let tileErrorCount = 0;
  let tileLoadCount = 0;
  let fallbackTriggered = false;
  let metricAnchor = { lat: roverState.lat, lon: roverState.lon };

  let roverMarker = null;
  let wpMarkers = [];
  let routeLine = null;
  let arrivalCircle = null;
  let scaleCtrl = null;

  function createMetricGridLayer() {
    if (!window.L) return null;
    const Grid = L.GridLayer.extend({
      createTile: function (coords) {
        const tile = document.createElement('canvas');
        const size = this.getTileSize();
        tile.width = size.x;
        tile.height = size.y;
        const ctx = tile.getContext('2d');
        const light = document.documentElement.getAttribute('data-theme') === 'light';
        ctx.fillStyle = light ? '#F8FAFC' : '#0B1117';
        ctx.fillRect(0, 0, size.x, size.y);

        // In L.CRS.Simple: 1 unit = 1 meter at zoom 0; scale = 2^z px per meter.
        const pxPerM = Math.pow(2, coords.z);
        const tileSpanM = size.x / pxPerM;
        const originEastM = coords.x * tileSpanM;
        const originNorthM = -coords.y * tileSpanM;

        // Pick clean 1, 2, 5, 10, 20, 50, 100 m step so grid spacing stays ~40-90 px.
        const rawStep = 64 / pxPerM;
        const mag = Math.pow(10, Math.floor(Math.log10(Math.max(0.1, rawStep))));
        const norm = rawStep / mag;
        const stepM = (norm < 1.5 ? 1 : norm < 3.5 ? 2 : norm < 7.5 ? 5 : 10) * mag;

        ctx.strokeStyle = light ? 'rgba(148,163,184,0.35)' : 'rgba(51,65,85,0.45)';
        ctx.lineWidth = 1;
        ctx.font = '10px "IBM Plex Mono", monospace';
        ctx.fillStyle = light ? '#64748B' : '#94A3B8';

        const firstE = Math.floor(originEastM / stepM) * stepM;
        for (let e = firstE; e <= originEastM + tileSpanM + 1e-6; e += stepM) {
          const px = (e - originEastM) * pxPerM;
          const isAxis = Math.abs(e) < 1e-4;
          ctx.strokeStyle = isAxis ? 'rgba(0,151,157,0.55)' : (light ? 'rgba(148,163,184,0.32)' : 'rgba(51,65,85,0.45)');
          ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, size.y); ctx.stroke();
          if (px > 4 && px < size.x - 28 && coords.y === 0) {
            ctx.fillText(`${Math.round(e)}mE`, px + 3, 12);
          }
        }
        const firstN = Math.floor((originNorthM - tileSpanM) / stepM) * stepM;
        for (let n = firstN; n <= originNorthM + 1e-6; n += stepM) {
          const py = (originNorthM - n) * pxPerM;
          const isAxis = Math.abs(n) < 1e-4;
          ctx.strokeStyle = isAxis ? 'rgba(0,151,157,0.55)' : (light ? 'rgba(148,163,184,0.32)' : 'rgba(51,65,85,0.45)');
          ctx.beginPath(); ctx.moveTo(0, py); ctx.lineTo(size.x, py); ctx.stroke();
          if (py > 12 && py < size.y - 6 && coords.x === 0) {
            ctx.fillText(`${Math.round(n)}mN`, 4, py - 3);
          }
        }
        return tile;
      },
    });
    return new Grid({ tileSize: 256 });
  }

  function updateAnchor() {
    if (waypoints.length > 0) {
      metricAnchor = { lat: waypoints[0].lat, lon: waypoints[0].lon };
    } else {
      const pose = getRoverPose();
      metricAnchor = { lat: pose.lat, lon: pose.lon };
    }
  }

  function toMapLatLng(lat, lon) {
    if (activeRenderMode === 'metric') {
      const xy = toMetricXY(lat, lon, metricAnchor);
      return L.latLng(xy.y, xy.x);
    }
    return L.latLng(lat, lon);
  }

  function fromMapLatLng(latlng) {
    if (activeRenderMode === 'metric') {
      return fromMetricXY(latlng.lng, latlng.lat, metricAnchor);
    }
    return { lat: +latlng.lat.toFixed(7), lon: +latlng.lng.toFixed(7) };
  }

  function updateModeBadge() {
    const labels = {
      local: 'Local Tiles',
      osm: 'OSM Street',
      satellite: 'Satellite',
      metric: 'Metric Grid (Offline)',
    };
    mapModeBadge.textContent = labels[activeRenderMode] || activeRenderMode;
  }

  function mountMap(mode) {
    if (!window.L) {
      mapModeBadge.textContent = 'No Map Lib';
      return;
    }
    if (map) {
      map.remove();
      map = null;
      roverMarker = null;
      wpMarkers = [];
      routeLine = null;
      arrivalCircle = null;
      scaleCtrl = null;
    }

    activeRenderMode = mode;
    tileErrorCount = 0;
    tileLoadCount = 0;
    fallbackTriggered = false;
    updateAnchor();
    updateModeBadge();

    const pose = getRoverPose();
    if (mode === 'metric') {
      map = L.map(mapEl, {
        crs: L.CRS.Simple,
        minZoom: -3,
        maxZoom: 6,
        zoomControl: true,
        attributionControl: false,
      });
      const grid = createMetricGridLayer();
      if (grid) grid.addTo(map);
      const centerXY = toMetricXY(pose.lat, pose.lon, metricAnchor);
      map.setView([centerXY.y, centerXY.x], 2);
      scaleCtrl = L.control.scale({ imperial: false, metric: true }).addTo(map);
    } else {
      map = L.map(mapEl, {
        minZoom: 2,
        maxZoom: 20,
        zoomControl: true,
        attributionControl: false,
      });
      map.setView([pose.lat, pose.lon], 18);
      scaleCtrl = L.control.scale({ imperial: false, metric: true }).addTo(map);

      const urlMap = {
        local: '/tiles/{z}/{x}/{y}.png',
        osm: 'https://tile.openstreetmap.org/{z}/{x}/{y}.png',
        satellite: 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
      };
      const layer = L.tileLayer(urlMap[mode] || urlMap.osm, {
        maxNativeZoom: mode === 'satellite' ? 19 : 19,
        maxZoom: 20,
      });
      layer.on('tileload', () => { tileLoadCount++; });
      layer.on('tileerror', () => {
        tileErrorCount++;
        if (fallbackTriggered) return;
        if (tileLoadCount === 0 && tileErrorCount >= 3) {
          fallbackTriggered = true;
          if (mode === 'local') {
            mountMap(navigator.onLine ? 'osm' : 'metric');
          } else {
            mountMap('metric');
          }
        }
      });
      layer.addTo(map);
    }

    map.on('click', (e) => {
      if (!clickToAdd) return;
      const pt = fromMapLatLng(e.latlng);
      addWaypoint(pt.lat, pt.lon);
    });

    syncMapOverlays();
  }

  function syncMapOverlays() {
    if (!map || !window.L) return;
    const pose = getRoverPose();

    const roverSvg = `<svg width="26" height="26" viewBox="0 0 26 26" style="transform:rotate(${pose.heading}deg);transform-origin:center;">
      <polygon points="13,2 21,22 13,17 5,22" fill="#00B5BC" stroke="#FFFFFF" stroke-width="2" stroke-linejoin="round"/>
    </svg>`;
    const rIcon = L.divIcon({ className: 'wp-rover-marker', html: roverSvg, iconSize: [26, 26], iconAnchor: [13, 13] });
    const rPos = toMapLatLng(pose.lat, pose.lon);
    if (!roverMarker) {
      roverMarker = L.marker(rPos, { icon: rIcon, zIndexOffset: 500 }).addTo(map);
    } else {
      roverMarker.setLatLng(rPos);
      roverMarker.setIcon(rIcon);
    }

    wpMarkers.forEach(m => m.remove());
    wpMarkers = [];

    const activeIdx = missionActive ? missionWpIdx : 0;
    const linePts = [rPos];
    waypoints.forEach((wp, idx) => {
      const pos = toMapLatLng(wp.lat, wp.lon);
      linePts.push(pos);
      const cls = [
        'wp-pin-badge',
        missionActive && idx < activeIdx ? 'reached' : '',
        missionActive && idx === activeIdx ? 'active' : '',
        wp.pass_through ? 'pass' : '',
      ].filter(Boolean).join(' ');
      const icon = L.divIcon({
        className: 'wp-pin-icon',
        html: `<div class="${cls}"><span>${idx + 1}</span></div>`,
        iconSize: [24, 24],
        iconAnchor: [12, 24],
      });
      const marker = L.marker(pos, { icon, draggable: !missionActive }).addTo(map);
      marker.bindTooltip(`${wp.label || `WP${idx + 1}`}${wp.pass_through ? ' (pass)' : ''}`);
      marker.on('dragend', () => {
        const next = fromMapLatLng(marker.getLatLng());
        waypoints[idx].lat = next.lat;
        waypoints[idx].lon = next.lon;
        saveDraft();
        renderAll();
      });
      wpMarkers.push(marker);
    });

    if (routeLine) routeLine.remove();
    routeLine = L.polyline(linePts, { color: '#00B5BC', weight: 3, dashArray: '6, 6' }).addTo(map);

    if (arrivalCircle) { arrivalCircle.remove(); arrivalCircle = null; }
    if (waypoints[activeIdx]) {
      const targetPos = toMapLatLng(waypoints[activeIdx].lat, waypoints[activeIdx].lon);
      const radM = readSettings().arrivalRadiusM;
      arrivalCircle = L.circle(targetPos, {
        radius: radM,
        color: '#F59E0B',
        weight: 1.5,
        fillColor: '#F59E0B',
        fillOpacity: 0.14,
      }).addTo(map);
    }
  }

  function selectLayerPref(pref) {
    activeLayerPref = pref;
    document.querySelectorAll('[data-wp-layer]').forEach(b => b.classList.toggle('active', b.dataset.wpLayer === pref));
    if (pref === 'auto') {
      if (isSimMode && !isConnected) {
        mountMap('metric');
      } else {
        mountMap('local');
      }
    } else {
      mountMap(pref);
    }
  }

  function addWaypoint(lat, lon, label = '', passThrough = false) {
    if (waypoints.length >= 50) {
      hintEl.textContent = 'Maximum 50 waypoints per route reached.';
      return;
    }
    const prevEmpty = waypoints.length === 0;
    const idx = waypoints.length + 1;
    waypoints.push({
      lat: +Number(lat).toFixed(7),
      lon: +Number(lon).toFixed(7),
      label: label ? String(label).slice(0, 40) : `WP${idx}`,
      pass_through: !!passThrough,
    });
    if (prevEmpty && activeRenderMode === 'metric' && map) {
      mountMap('metric');
    }
    saveDraft();
    renderAll();
  }

  function renderList() {
    wpCountTxt.textContent = String(waypoints.length);
    const pose = getRoverPose();

    if (!waypoints.length) {
      wpListEl.innerHTML = '<div class="wp-empty">Click the map or paste a Google Maps URL / coordinates to add waypoints.</div>';
      openGmapsRoute.classList.add('disabled');
      openGmapsRoute.href = '#';
      return;
    }

    const gPts = waypoints.map(w => `${w.lat.toFixed(6)},${w.lon.toFixed(6)}`);
    openGmapsRoute.classList.remove('disabled');
    openGmapsRoute.href = `https://www.google.com/maps/dir/${pose.lat.toFixed(6)},${pose.lon.toFixed(6)}/${gPts.join('/')}`;

    wpListEl.innerHTML = waypoints.map((wp, idx) => {
      const prev = idx === 0 ? pose : waypoints[idx - 1];
      const legM = haversineM(prev.lat, prev.lon, wp.lat, wp.lon);
      const legTxt = legM >= 1000 ? `${(legM / 1000).toFixed(2)} km` : `${legM.toFixed(1)} m`;
      const cls = [
        'wp-item',
        missionActive && idx === missionWpIdx ? 'active' : '',
        missionActive && idx < missionWpIdx ? 'reached' : '',
      ].filter(Boolean).join(' ');
      const gUrl = `https://maps.google.com/?q=${wp.lat.toFixed(6)},${wp.lon.toFixed(6)}`;
      return `<div class="${cls}" data-wp-idx="${idx}">
        <span class="wp-item-idx">${idx + 1}</span>
        <div class="wp-item-info">
          <span class="wp-item-coords">${wp.lat.toFixed(6)}, ${wp.lon.toFixed(6)}</span>
          <span class="wp-item-meta">${wp.label || `WP${idx + 1}`} · leg ${legTxt}</span>
        </div>
        <label class="wp-pass-lbl" title="Pass through without stopping">
          <input type="checkbox" class="wp-pass-chk" ${wp.pass_through ? 'checked' : ''} ${missionActive ? 'disabled' : ''}/>Pass
        </label>
        <div class="wp-item-btns">
          <a class="wp-mini-btn" href="${gUrl}" target="_blank" rel="noopener" title="Open in Google Maps">↗</a>
          <button type="button" class="wp-mini-btn wp-up" title="Move up" ${missionActive || idx === 0 ? 'disabled' : ''}>▲</button>
          <button type="button" class="wp-mini-btn wp-dn" title="Move down" ${missionActive || idx === waypoints.length - 1 ? 'disabled' : ''}>▼</button>
          <button type="button" class="wp-mini-btn del wp-del" title="Remove" ${missionActive ? 'disabled' : ''}>×</button>
        </div>
      </div>`;
    }).join('');
  }

  function renderTelemetry() {
    const pose = getRoverPose();
    imuBadge.textContent = pose.imuReady ? 'IMU: Ready' : (pose.imuOnline ? `IMU: ${pose.imuPhase}` : 'IMU: Offline');
    imuBadge.className = 'ctrl-badge ' + (pose.imuReady ? 'saved' : (pose.imuOnline ? 'session' : ''));
    gpsBadge.textContent = pose.hasFix ? 'GPS: FIX' : (pose.gpsOnline ? 'GPS: No Fix' : 'GPS: Offline');
    gpsBadge.className = 'ctrl-badge ' + (pose.hasFix ? 'saved' : (pose.gpsOnline ? 'session' : ''));

    $('wpCurGpsTxt').textContent = `${pose.lat.toFixed(5)}, ${pose.lon.toFixed(5)}`;
    const activeIdx = missionActive ? missionWpIdx : 0;
    const wp = waypoints[activeIdx];

    if (missionActive && lastMissionTelem) {
      const t = lastMissionTelem;
      $('wpTargetTxt').textContent = wp ? `WP${activeIdx + 1}: ${wp.lat.toFixed(5)}, ${wp.lon.toFixed(5)}` : '--';
      $('wpDistTxt').textContent = t.dist_m != null ? `${Number(t.dist_m).toFixed(1)} m` : '-- m';
      $('wpBearingTxt').textContent = t.target_bearing != null ? `${Math.round(t.target_bearing)}°` : '--°';
      $('wpHeadingTxt').textContent = t.heading_deg != null ? `${Math.round(t.heading_deg)}°` : `${Math.round(pose.heading)}°`;
      const err = t.heading_error != null ? Math.round(t.heading_error) : 0;
      $('wpErrTxt').textContent = `${err > 0 ? '+' : ''}${err}°`;
      $('wpActionTxt').textContent = t.action || 'NAV';
      $('wpPwmTxt').textContent = `${t.pwm_l ?? 0} / ${t.pwm_r ?? 0}`;
    } else if (wp) {
      const dist = haversineM(pose.lat, pose.lon, wp.lat, wp.lon);
      const brg = bearingDeg(pose.lat, pose.lon, wp.lat, wp.lon);
      const err = Math.round(wrap180(brg - pose.heading));
      $('wpTargetTxt').textContent = `WP${activeIdx + 1}: ${wp.lat.toFixed(5)}, ${wp.lon.toFixed(5)}`;
      $('wpDistTxt').textContent = `${dist.toFixed(1)} m`;
      $('wpBearingTxt').textContent = `${Math.round(brg)}°`;
      $('wpHeadingTxt').textContent = `${Math.round(pose.heading)}°`;
      $('wpErrTxt').textContent = `${err > 0 ? '+' : ''}${err}°`;
      $('wpActionTxt').textContent = 'READY';
      $('wpPwmTxt').textContent = '0 / 0';
    } else {
      $('wpTargetTxt').textContent = '--';
      $('wpDistTxt').textContent = '-- m';
      $('wpBearingTxt').textContent = '--°';
      $('wpHeadingTxt').textContent = `${Math.round(pose.heading)}°`;
      $('wpErrTxt').textContent = '--°';
      $('wpActionTxt').textContent = 'IDLE';
      $('wpPwmTxt').textContent = '0 / 0';
    }

    startBtn.disabled = missionActive || waypoints.length === 0;
    stopBtn.disabled = !missionActive;
    headerBtn.classList.toggle('running', missionActive);
    headerBtn.textContent = missionActive ? `📍 WP ${Math.min(missionWpIdx + 1, waypoints.length)}/${waypoints.length}` : '📍 Waypoint';
    missionBadge.textContent = missionActive ? `RUNNING (${missionWpIdx + 1}/${waypoints.length})` : 'IDLE';
    missionBadge.className = 'ctrl-badge ' + (missionActive ? 'saved' : '');
  }

  function renderAll() {
    renderRouteSelect();
    renderList();
    renderTelemetry();
    syncMapOverlays();
  }

  // ---- Waypoint List Row Actions ----
  wpListEl.addEventListener('click', (e) => {
    const row = e.target.closest('.wp-item');
    if (!row) return;
    const idx = Number(row.dataset.wpIdx);
    if (!Number.isInteger(idx) || idx < 0 || idx >= waypoints.length) return;
    if (e.target.closest('.wp-del')) {
      waypoints.splice(idx, 1);
      saveDraft(); renderAll();
    } else if (e.target.closest('.wp-up') && idx > 0) {
      [waypoints[idx - 1], waypoints[idx]] = [waypoints[idx], waypoints[idx - 1]];
      saveDraft(); renderAll();
    } else if (e.target.closest('.wp-dn') && idx < waypoints.length - 1) {
      [waypoints[idx + 1], waypoints[idx]] = [waypoints[idx], waypoints[idx + 1]];
      saveDraft(); renderAll();
    }
  });

  wpListEl.addEventListener('change', (e) => {
    if (!e.target.classList.contains('wp-pass-chk')) return;
    const row = e.target.closest('.wp-item');
    if (!row) return;
    const idx = Number(row.dataset.wpIdx);
    if (waypoints[idx]) {
      waypoints[idx].pass_through = !!e.target.checked;
      saveDraft();
      syncMapOverlays();
    }
  });

  // ---- Coordinate / Google Maps URL Input ----
  function addFromInput() {
    const res = parseWaypointInput(coordInput.value);
    if (res.error) {
      hintEl.textContent = res.error;
      return;
    }
    addWaypoint(res.lat, res.lon);
    coordInput.value = '';
    hintEl.textContent = `Added WP${waypoints.length}: ${res.lat.toFixed(6)}, ${res.lon.toFixed(6)}`;
    if (map) map.panTo(toMapLatLng(res.lat, res.lon));
  }
  addCoordBtn.addEventListener('click', addFromInput);
  coordInput.addEventListener('keydown', (e) => { if (e.key === 'Enter') addFromInput(); });

  clickAddBtn.addEventListener('click', () => {
    clickToAdd = !clickToAdd;
    clickAddBtn.classList.toggle('active', clickToAdd);
    clickAddBtn.textContent = clickToAdd ? '📌 Click Map: ON' : '📌 Click Map: OFF';
  });

  centerRoverBtn.addEventListener('click', () => {
    if (!map) return;
    const pose = getRoverPose();
    map.panTo(toMapLatLng(pose.lat, pose.lon));
  });

  addCurGpsBtn.addEventListener('click', () => {
    const pose = getRoverPose();
    addWaypoint(pose.lat, pose.lon);
    hintEl.textContent = `Added current position (${pose.lat.toFixed(6)}, ${pose.lon.toFixed(6)})`;
  });

  clearBtn.addEventListener('click', () => {
    if (missionActive) return;
    waypoints = [];
    currentRouteName = '';
    saveDraft();
    renderAll();
    hintEl.textContent = 'Route cleared.';
  });

  document.querySelectorAll('[data-wp-layer]').forEach(btn => {
    btn.addEventListener('click', () => selectLayerPref(btn.dataset.wpLayer));
  });

  [radiusInput, cruiseInput, turnInput, beepCheck].forEach(el => {
    el.addEventListener('change', () => { saveDraft(); syncMapOverlays(); renderTelemetry(); });
  });

  // ---- Route Persistence (Rover routes.json + localStorage cache) ----
  function saveRouteWithName(name) {
    const clean = String(name || '').trim();
    if (!clean) return;
    if (!waypoints.length) {
      hintEl.textContent = 'Add at least 1 waypoint before saving a route.';
      return;
    }
    const settings = readSettings();
    currentRouteName = clean;
    saveDraft();
    if (isConnected) {
      socket.emit('route_save', { name: clean, waypoints, settings });
      hintEl.textContent = `Saving route "${clean}" to UNO Q…`;
    } else {
      const idx = savedRoutes.findIndex(r => r.name === clean);
      const entry = { name: clean, updated_at: Date.now() / 1000, waypoints: JSON.parse(JSON.stringify(waypoints)), settings };
      if (idx >= 0) savedRoutes[idx] = entry; else savedRoutes.unshift(entry);
      saveRoutesCache();
      renderRouteSelect();
      hintEl.textContent = `Saved "${clean}" to local cache (offline). Will sync when connected.`;
    }
  }

  routeSaveBtn.addEventListener('click', () => {
    requireScope('waypoint', 'Waypoint Mission & Routes', () => {
      const target = currentRouteName || routeSelect.value || window.prompt('Route name:', `Field Route ${savedRoutes.length + 1}`);
      if (target) saveRouteWithName(target);
    });
  });

  routeSaveAsBtn.addEventListener('click', () => {
    requireScope('waypoint', 'Waypoint Mission & Routes', () => {
      const target = window.prompt('Save route as:', currentRouteName || `Field Route ${savedRoutes.length + 1}`);
      if (target) saveRouteWithName(target);
    });
  });

  routeLoadBtn.addEventListener('click', () => {
    if (missionActive) { hintEl.textContent = 'Stop active mission before loading another route.'; return; }
    const name = routeSelect.value;
    if (!name) return;
    const found = savedRoutes.find(r => r.name === name);
    if (found) {
      currentRouteName = found.name;
      waypoints = JSON.parse(JSON.stringify(found.waypoints || []));
      if (found.settings) writeSettings(found.settings);
      saveDraft();
      if (activeRenderMode === 'metric') mountMap('metric');
      renderAll();
      if (map && waypoints[0]) map.panTo(toMapLatLng(waypoints[0].lat, waypoints[0].lon));
      hintEl.textContent = `Loaded route "${found.name}" (${waypoints.length} points).`;
    } else if (isConnected) {
      socket.emit('route_load', { name });
    }
  });

  routeDeleteBtn.addEventListener('click', () => {
    const name = routeSelect.value || currentRouteName;
    if (!name) return;
    requireScope('waypoint', 'Waypoint Mission & Routes', () => {
      if (isConnected) {
        socket.emit('route_delete', { name });
      } else {
        savedRoutes = savedRoutes.filter(r => r.name !== name);
        if (currentRouteName === name) currentRouteName = '';
        saveRoutesCache();
        renderRouteSelect();
        hintEl.textContent = `Deleted "${name}" from local cache.`;
      }
    });
  });

  // ---- JSON & GPX Import / Export ----
  function downloadTextFile(filename, content, mime) {
    const blob = new Blob([content], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  }

  exportJsonBtn.addEventListener('click', () => {
    if (!waypoints.length) { hintEl.textContent = 'No waypoints to export.'; return; }
    const name = currentRouteName || 'spartan_route';
    const payload = JSON.stringify({ name, waypoints, settings: readSettings() }, null, 2);
    downloadTextFile(`${name.replace(/[^a-z0-9_-]+/gi, '_')}.json`, payload, 'application/json');
    hintEl.textContent = `Exported ${waypoints.length} waypoints as JSON.`;
  });

  exportGpxBtn.addEventListener('click', () => {
    if (!waypoints.length) { hintEl.textContent = 'No waypoints to export.'; return; }
    const name = currentRouteName || 'spartan_route';
    downloadTextFile(`${name.replace(/[^a-z0-9_-]+/gi, '_')}.gpx`, buildGpxText(name, waypoints), 'application/gpx+xml');
    hintEl.textContent = `Exported ${waypoints.length} waypoints as GPX.`;
  });

  routeImportInput.addEventListener('change', async (e) => {
    const file = e.target.files[0];
    e.target.value = '';
    if (!file) return;
    try {
      const text = await file.text();
      if (file.name.toLowerCase().endsWith('.gpx') || text.trim().startsWith('<')) {
        const parsed = parseGpxText(text);
        waypoints = parsed.waypoints;
        currentRouteName = parsed.name || file.name.replace(/\.gpx$/i, '');
      } else {
        const data = JSON.parse(text);
        const list = Array.isArray(data) ? data : (data.waypoints || []);
        if (!Array.isArray(list) || !list.length) throw new Error('No waypoints array found in JSON');
        waypoints = list.slice(0, 50).map((w, i) => ({
          lat: +Number(w.lat).toFixed(7),
          lon: +Number(w.lon).toFixed(7),
          label: String(w.label || `WP${i + 1}`).slice(0, 40),
          pass_through: !!w.pass_through,
        }));
        currentRouteName = String(data.name || file.name.replace(/\.json$/i, ''));
        if (data.settings) writeSettings(data.settings);
      }
      saveDraft();
      if (activeRenderMode === 'metric') mountMap('metric');
      renderAll();
      if (map && waypoints[0]) map.panTo(toMapLatLng(waypoints[0].lat, waypoints[0].lon));
      hintEl.textContent = `Imported ${waypoints.length} waypoints from ${file.name}.`;
    } catch (err) {
      hintEl.textContent = `Import failed: ${err.message}`;
    }
  });

  // ---- Socket Sync (Rover wins on connect) ----
  socket.on('connect', () => {
    socket.emit('route_list', {});
  });
  socket.on('route_list_result', (res) => {
    if (!res || !res.ok || !Array.isArray(res.routes)) return;
    savedRoutes = res.routes;
    saveRoutesCache();
    renderRouteSelect();
  });
  socket.on('route_save_result', (res) => {
    if (!res) return;
    hintEl.textContent = res.ok ? `Saved "${res.route.name}" on UNO Q.` : `Save failed: ${res.error}`;
  });
  socket.on('route_load_result', (res) => {
    if (!res || !res.ok || !res.route) return;
    currentRouteName = res.route.name;
    waypoints = res.route.waypoints || [];
    if (res.route.settings) writeSettings(res.route.settings);
    saveDraft();
    renderAll();
  });
  socket.on('route_delete_result', (res) => {
    if (res && res.ok) {
      if (currentRouteName === res.name) currentRouteName = '';
      hintEl.textContent = `Deleted "${res.name}" from UNO Q.`;
    }
  });

  // ---- Mission Execution (Hardware via main.py OR Sim Mode locally) ----
  function stepSimMission() {
    if (!missionActive || isConnected || !isSimMode) {
      stopSimWaypointMission(true);
      return;
    }
    const now = Date.now();
    if (now < simPauseUntil) return;

    const pose = getRoverPose();
    const wp = waypoints[missionWpIdx];
    if (!wp) {
      stopSimWaypointMission(false);
      return;
    }

    const cfg = readSettings();
    const dist = haversineM(pose.lat, pose.lon, wp.lat, wp.lon);
    const brg = bearingDeg(pose.lat, pose.lon, wp.lat, wp.lon);
    const err = wrap180(brg - pose.heading);

    if (dist <= cfg.arrivalRadiusM) {
      const isLast = missionWpIdx >= waypoints.length - 1;
      const passThrough = !!wp.pass_through && !isLast;
      if (cfg.beepOnReach) {
        setBuzzer(true, true);
        setTimeout(() => setBuzzer(false, true), 160);
      }
      if (passThrough) {
        missionWpIdx += 1;
        logSerial(`Sim WP ${missionWpIdx}/${waypoints.length} passed through`);
        renderAll();
        return;
      }
      roverState.vy = 0; roverState.vx = 0; roverState.rpmL = 0; roverState.rpmR = 0;
      roverState.dir = 'STOP';
      if (isLast) {
        lastMissionTelem = { dist_m: dist, target_bearing: brg, heading_deg: pose.heading, heading_error: err, action: 'COMPLETED', pwm_l: 0, pwm_r: 0 };
        stopSimWaypointMission(true);
        document.getElementById('roverStateTxt').textContent = 'Standby';
        document.getElementById('roverVecTxt').textContent = 'WP Complete';
        hintEl.textContent = `Sim Waypoint Mission complete! (${waypoints.length} waypoints reached)`;
        logSerial('Sim Waypoint Mission complete!');
        renderAll();
        return;
      }
      missionWpIdx += 1;
      simPauseUntil = now + 900;
      lastMissionTelem = { dist_m: dist, target_bearing: brg, heading_deg: pose.heading, heading_error: err, action: 'ARRIVED', pwm_l: 0, pwm_r: 0 };
      hintEl.textContent = `Reached WP${missionWpIdx}; advancing to WP${missionWpIdx + 1}…`;
      renderAll();
      return;
    }

    let lin = 0, ang = 0, action = 'DRIVE';
    if (Math.abs(err) > 35) {
      ang = err > 0 ? -cfg.turnSpeed : cfg.turnSpeed;
      action = err > 0 ? 'TURN_RIGHT' : 'TURN_LEFT';
    } else {
      ang = clamp(-err / 35.0, -0.75, 0.75);
      const turnFactor = 1.0 - 0.35 * Math.min(1.0, Math.abs(err) / 35.0);
      const distFactor = dist < Math.max(cfg.arrivalRadiusM * 2.0, 4.0) ? 0.75 : 1.0;
      lin = clamp(cfg.cruiseSpeed * turnFactor * distFactor, 0.15, 1.0);
      action = Math.abs(err) <= 5 ? 'DRIVE' : (err > 0 ? 'STEER_RIGHT' : 'STEER_LEFT');
    }

    const [pwmL, pwmR] = computeWheelPwms(lin, ang);
    roverState.vy = lin;
    roverState.vx = -ang;
    roverState.rpmL = Math.round(pwmL * 1.3);
    roverState.rpmR = Math.round(pwmR * 1.3);
    roverState.dir = action;
    document.getElementById('roverStateTxt').textContent = `WP ${missionWpIdx + 1}/${waypoints.length}`;
    document.getElementById('roverVecTxt').textContent = `${action} (${dist.toFixed(1)}m)`;

    lastMissionTelem = {
      dist_m: dist,
      target_bearing: brg,
      heading_deg: pose.heading,
      heading_error: err,
      action,
      pwm_l: pwmL,
      pwm_r: pwmR,
    };
    renderTelemetry();
    syncMapOverlays();
  }

  stopSimWaypointMission = (silent = false) => {
    const wasActive = missionActive && !isConnected;
    if (simTimer) { clearInterval(simTimer); simTimer = null; }
    if (wasActive || !isConnected) {
      missionActive = false;
      if (wasActive) {
        roverState.vy = 0; roverState.vx = 0; roverState.rpmL = 0; roverState.rpmR = 0; roverState.dir = 'STOP';
        document.getElementById('roverStateTxt').textContent = 'Standby';
        document.getElementById('roverVecTxt').textContent = 'Idle';
        if (!silent) {
          hintEl.textContent = 'Sim Waypoint Mission stopped.';
          logSerial('Sim Waypoint Mission stopped');
        }
        renderAll();
      }
    }
  };

  handleRemoteWaypointState = (st) => {
    if (!st) return;
    missionActive = !!st.active;
    if (st.wp_idx != null) missionWpIdx = st.wp_idx | 0;
    lastMissionTelem = st;

    if (st.active) {
      const pwmL = st.pwm_l || 0, pwmR = st.pwm_r || 0;
      roverState.rpmL = Math.round(pwmL * 1.3);
      roverState.rpmR = Math.round(pwmR * 1.3);
      document.getElementById('roverStateTxt').textContent = `WP ${missionWpIdx + 1}/${st.total_wps || waypoints.length}`;
      document.getElementById('roverVecTxt').textContent = `${st.action || 'NAV'} (${Number(st.dist_m || 0).toFixed(1)}m)`;
      hintEl.textContent = `Navigating to WP${missionWpIdx + 1}/${st.total_wps || waypoints.length} — ${Number(st.dist_m || 0).toFixed(1)} m remaining.`;
    } else {
      roverState.rpmL = 0; roverState.rpmR = 0;
      document.getElementById('roverStateTxt').textContent = 'Standby';
      document.getElementById('roverVecTxt').textContent = 'Idle';
      if (st.status === 'completed') hintEl.textContent = 'Waypoint mission complete!';
      else if (st.status === 'blocked' || st.status === 'error') hintEl.textContent = `Mission blocked/aborted: ${st.error || 'unknown'}`;
      else if (st.status === 'stopped') hintEl.textContent = 'Waypoint mission stopped.';
    }
    renderAll();
  };

  startBtn.addEventListener('click', () => {
    if (!requireActiveHardware()) return;
    if (!waypoints.length) { hintEl.textContent = 'Add at least 1 waypoint first.'; return; }
    requireScope('waypoint', 'Waypoint Mission Start', () => {
      if (roverAutoActive) setRoverAuto(false);
      stopTimedDriveUI(true);

      const settings = readSettings();
      if (isConnected) {
        const pose = getRoverPose();
        if (!pose.imuReady) {
          hintEl.textContent = 'IMU calibration not ready yet — wait for Ready status.';
          return;
        }
        if (!pose.hasFix) {
          hintEl.textContent = 'Waiting for valid GPS fix before starting mission.';
          return;
        }
        missionWpIdx = 0;
        lastMissionTelem = null;
        socket.emit('waypoint_mission', { action: 'start', waypoints, settings });
        hintEl.textContent = 'Starting hardware waypoint mission…';
      } else {
        missionActive = true;
        missionWpIdx = 0;
        simPauseUntil = 0;
        lastMissionTelem = null;
        clearInterval(simTimer);
        simTimer = setInterval(stepSimMission, 100);
        hintEl.textContent = `Sim Waypoint Mission started (${waypoints.length} points).`;
        logSerial(`Sim Waypoint Mission started (${waypoints.length} points)`);
        renderAll();
      }
    });
  });

  stopBtn.addEventListener('click', () => {
    if (isConnected) {
      socket.emit('waypoint_mission', { action: 'stop' });
    } else {
      stopSimWaypointMission(false);
    }
  });

  // ---- Modal Open / Close + Periodic UI Refresh ----
  const isOpen = () => modal.classList.contains('show');
  const open = () => {
    modal.classList.add('show');
    modal.setAttribute('aria-hidden', 'false');
    headerBtn.classList.add('active');
    if (isConnected) socket.emit('route_list', {});
    requestAnimationFrame(() => {
      if (!map) selectLayerPref(activeLayerPref);
      else map.invalidateSize();
      renderAll();
    });
  };
  const close = () => {
    modal.classList.remove('show');
    modal.setAttribute('aria-hidden', 'true');
    headerBtn.classList.remove('active');
  };

  headerBtn.addEventListener('click', open);
  closeBtn.addEventListener('click', close);
  modal.addEventListener('click', (e) => { if (e.target === modal) close(); });
  window.addEventListener('keydown', (e) => { if (e.key === 'Escape' && isOpen()) close(); });
  window.addEventListener('resize', () => { if (isOpen() && map) map.invalidateSize(); });
  new MutationObserver(() => {
    if (isOpen() && activeRenderMode === 'metric') mountMap('metric');
  }).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });

  setInterval(() => {
    if (isOpen() && !missionActive) {
      renderTelemetry();
      syncMapOverlays();
    }
  }, 400);

  loadDraft();
  renderAll();
})();

// ==================== AUTHENTICATION & SECTION LOCK CONTROLLER ====================
(function () {
  const TOKEN_KEY = 'spartan_auth_token_v1';
  const OFFLINE_AUTH_KEY = 'spartan_offline_auth_v1';
  const DEFAULT_SALT = 'spartan_v1_salt';
  const DEFAULT_HASH = '35146531638774e7a758fe451fb47002af1a843a7e4e8cc8cf038b1637aaabce';
  const SCOPE_LABELS = {
    resources: 'Resources History',
    controls: 'Control Panel Actions',
    wifi: 'Wi-Fi & Network Info',
    imu: 'IMU Calibration',
    waypoint: 'Waypoint Mission & Routes',
  };

  // Pure-JS SHA-256 (works over plain HTTP on rover AP where crypto.subtle is unavailable)
  function sha256Hex(str) {
    const bytes = new TextEncoder().encode(str);
    const words = [];
    for (let i = 0; i < bytes.length; i++) words[i >> 2] |= bytes[i] << (24 - (i % 4) * 8);
    const bitLen = bytes.length * 8;
    words[bitLen >> 5] |= 0x80 << (24 - (bitLen % 32));
    words[(((bitLen + 64) >> 9) << 4) + 15] = bitLen;
    const K = [
      0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
      0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
      0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
      0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
      0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
      0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
      0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
      0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2,
    ];
    let H = [0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19];
    const rotr = (n, x) => (x >>> n) | (x << (32 - n));
    for (let i = 0; i < words.length; i += 16) {
      const W = new Array(64);
      for (let t = 0; t < 16; t++) W[t] = words[i + t] | 0;
      for (let t = 16; t < 64; t++) {
        const s0 = rotr(7, W[t - 15]) ^ rotr(18, W[t - 15]) ^ (W[t - 15] >>> 3);
        const s1 = rotr(17, W[t - 2]) ^ rotr(19, W[t - 2]) ^ (W[t - 2] >>> 10);
        W[t] = (W[t - 16] + s0 + W[t - 7] + s1) | 0;
      }
      let [a, b, c, d, e, f, g, h] = H;
      for (let t = 0; t < 64; t++) {
        const S1 = rotr(6, e) ^ rotr(11, e) ^ rotr(25, e);
        const ch = (e & f) ^ ((~e) & g);
        const temp1 = (h + S1 + ch + K[t] + W[t]) | 0;
        const S0 = rotr(2, a) ^ rotr(13, a) ^ rotr(22, a);
        const maj = (a & b) ^ (a & c) ^ (b & c);
        const temp2 = (S0 + maj) | 0;
        h = g; g = f; f = e; e = (d + temp1) | 0;
        d = c; c = b; b = a; a = (temp1 + temp2) | 0;
      }
      H = H.map((v, idx) => (v + [a, b, c, d, e, f, g, h][idx]) | 0);
    }
    return H.map(v => (v >>> 0).toString(16).padStart(8, '0')).join('');
  }
  window.__spartanSha256Hex = sha256Hex;

  function loadOfflineVerifier() {
    try {
      const saved = JSON.parse(localStorage.getItem(OFFLINE_AUTH_KEY) || 'null');
      if (saved && saved.salt && saved.hash) return saved;
    } catch (e) {}
    return { salt: DEFAULT_SALT, hash: DEFAULT_HASH, isDefault: true };
  }

  function saveOfflineVerifier(password) {
    const salt = `sp_${Math.random().toString(36).slice(2)}${Date.now().toString(36)}`;
    const hash = sha256Hex(`${salt}:${password}`);
    try {
      localStorage.setItem(OFFLINE_AUTH_KEY, JSON.stringify({ salt, hash, isDefault: false }));
    } catch (e) {}
  }

  function verifyOfflinePassword(password) {
    const v = loadOfflineVerifier();
    return sha256Hex(`${v.salt}:${password}`) === v.hash;
  }

  const loginOverlay = document.getElementById('loginOverlay');
  const loginConnBadge = document.getElementById('loginConnBadge');
  const loginForm = document.getElementById('loginForm');
  const loginPwInput = document.getElementById('loginPwInput');
  const loginShowBtn = document.getElementById('loginShowBtn');
  const loginErrTxt = document.getElementById('loginErrTxt');
  const loginDefaultHint = document.getElementById('loginDefaultHint');
  const loginEstopBtn = document.getElementById('loginEstopBtn');

  const pwPromptModal = document.getElementById('pwPromptModal');
  const pwPromptTitle = document.getElementById('pwPromptTitle');
  const pwPromptDesc = document.getElementById('pwPromptDesc');
  const pwPromptForm = document.getElementById('pwPromptForm');
  const pwPromptInput = document.getElementById('pwPromptInput');
  const pwPromptErr = document.getElementById('pwPromptErr');

  const pwChangeModal = document.getElementById('pwChangeModal');
  const pwChangeForm = document.getElementById('pwChangeForm');
  const pwCurInput = document.getElementById('pwCurInput');
  const pwNewInput = document.getElementById('pwNewInput');
  const pwConfirmInput = document.getElementById('pwConfirmInput');
  const pwChangeErr = document.getElementById('pwChangeErr');

  const auth = {
    loggedIn: false,
    unlocked: new Set(),
    usingDefault: loadOfflineVerifier().isDefault !== false,
    token: sessionStorage.getItem(TOKEN_KEY) || '',
    pendingScope: null,
    pendingLabel: '',
    pendingCallback: null,
  };

  isScopeUnlocked = (scope) => auth.loggedIn && auth.unlocked.has(String(scope || '').toLowerCase());

  function updateAuthUI() {
    loginOverlay.classList.toggle('show', !auth.loggedIn);
    loginConnBadge.textContent = isConnected ? 'UNO Q Linked' : 'Offline / Sim';
    loginConnBadge.className = 'ctrl-badge ' + (isConnected ? 'saved' : 'session');
    loginDefaultHint.hidden = !auth.usingDefault;

    document.querySelectorAll('[data-auth-scope-btn]').forEach(btn => {
      const sc = btn.dataset.authScopeBtn;
      const open = isScopeUnlocked(sc);
      btn.classList.toggle('unlocked', open);
      btn.classList.toggle('locked', !open);
      btn.textContent = open ? '🔓 Unlocked' : '🔒 Locked';
    });
  }

  function closePrompt() {
    pwPromptModal.classList.remove('show');
    pwPromptModal.setAttribute('aria-hidden', 'true');
    pwPromptInput.value = '';
    pwPromptErr.hidden = true;
    auth.pendingScope = null;
    auth.pendingCallback = null;
  }

  function openPrompt(scope, label, cb) {
    auth.pendingScope = scope;
    auth.pendingLabel = label || SCOPE_LABELS[scope] || scope;
    auth.pendingCallback = cb || null;
    pwPromptTitle.textContent = `🔒 Unlock ${auth.pendingLabel}`;
    pwPromptDesc.textContent = `Re-enter the master password to unlock ${auth.pendingLabel}.`;
    pwPromptErr.hidden = true;
    pwPromptInput.value = '';
    pwPromptModal.classList.add('show');
    pwPromptModal.setAttribute('aria-hidden', 'false');
    requestAnimationFrame(() => pwPromptInput.focus());
  }

  requireScope = (scope, label, cb) => {
    if (!auth.loggedIn) {
      updateAuthUI();
      requestAnimationFrame(() => loginPwInput.focus());
      return;
    }
    if (auth.unlocked.has(scope)) {
      if (cb) cb();
      return;
    }
    openPrompt(scope, label, cb);
  };

  document.querySelectorAll('[data-auth-scope-btn]').forEach(btn => {
    btn.addEventListener('click', () => {
      const sc = btn.dataset.authScopeBtn;
      if (isScopeUnlocked(sc)) {
        auth.unlocked.delete(sc);
        if (isConnected) socket.emit('auth_lock', { scope: sc });
        updateAuthUI();
        if (sc === 'wifi' && document.getElementById('wifiModal').classList.contains('show')) {
          document.getElementById('wifiIpTxt').textContent = '🔒 Locked';
          document.getElementById('wifiHostTxt').textContent = 'Locked';
          document.getElementById('wifiIfaceTxt').textContent = 'Unlock Wi-Fi to view IP & interface';
        }
        logSerial(`Locked ${SCOPE_LABELS[sc] || sc}`);
      } else {
        openPrompt(sc, SCOPE_LABELS[sc] || sc, () => {
          if (sc === 'wifi') document.getElementById('wifiBtn').click();
        });
      }
    });
  });

  loginShowBtn.addEventListener('click', () => {
    loginPwInput.type = loginPwInput.type === 'password' ? 'text' : 'password';
  });

  loginEstopBtn.addEventListener('click', emergencyStop);

  loginForm.addEventListener('submit', (e) => {
    e.preventDefault();
    const pwd = loginPwInput.value;
    loginErrTxt.hidden = true;
    if (isConnected) {
      socket.emit('auth_login', { password: pwd });
    } else if (verifyOfflinePassword(pwd)) {
      auth.loggedIn = true;
      auth.unlocked.clear();
      loginPwInput.value = '';
      updateAuthUI();
      logSerial('Offline session authenticated');
    } else {
      loginErrTxt.textContent = 'Incorrect master password.';
      loginErrTxt.hidden = false;
    }
  });

  pwPromptForm.addEventListener('submit', (e) => {
    e.preventDefault();
    const pwd = pwPromptInput.value;
    const scope = auth.pendingScope;
    if (!scope) return;
    pwPromptErr.hidden = true;
    if (isConnected) {
      socket.emit('auth_unlock', { scope, password: pwd });
    } else if (verifyOfflinePassword(pwd)) {
      auth.unlocked.add(scope);
      const cb = auth.pendingCallback;
      closePrompt();
      updateAuthUI();
      if (cb) cb();
    } else {
      pwPromptErr.textContent = 'Incorrect master password.';
      pwPromptErr.hidden = false;
    }
  });

  document.getElementById('pwPromptClose').addEventListener('click', closePrompt);
  document.getElementById('pwPromptCancel').addEventListener('click', closePrompt);
  pwPromptModal.addEventListener('click', e => { if (e.target === pwPromptModal) closePrompt(); });

  // Lock entire dashboard
  document.getElementById('lockAppBtn').addEventListener('click', () => {
    auth.loggedIn = false;
    auth.unlocked.clear();
    auth.token = '';
    sessionStorage.removeItem(TOKEN_KEY);
    if (isConnected) socket.emit('auth_logout', {});
    document.querySelectorAll('.res-modal.show').forEach(m => {
      m.classList.remove('show');
      m.setAttribute('aria-hidden', 'true');
    });
    updateAuthUI();
    requestAnimationFrame(() => loginPwInput.focus());
  });

  // Change master password modal
  const openPwChange = () => {
    pwCurInput.value = '';
    pwNewInput.value = '';
    pwConfirmInput.value = '';
    pwChangeErr.hidden = true;
    pwChangeModal.classList.add('show');
    pwChangeModal.setAttribute('aria-hidden', 'false');
    requestAnimationFrame(() => pwCurInput.focus());
  };
  const closePwChange = () => {
    pwChangeModal.classList.remove('show');
    pwChangeModal.setAttribute('aria-hidden', 'true');
  };
  document.getElementById('pwChangeBtn').addEventListener('click', openPwChange);
  document.getElementById('pwChangeClose').addEventListener('click', closePwChange);
  document.getElementById('pwChangeCancel').addEventListener('click', closePwChange);
  pwChangeModal.addEventListener('click', e => { if (e.target === pwChangeModal) closePwChange(); });

  pwChangeForm.addEventListener('submit', (e) => {
    e.preventDefault();
    const cur = pwCurInput.value;
    const nw = pwNewInput.value;
    const cf = pwConfirmInput.value;
    pwChangeErr.hidden = true;
    if (nw !== cf) {
      pwChangeErr.textContent = 'New passwords do not match.';
      pwChangeErr.hidden = false;
      return;
    }
    if (nw.length < 4) {
      pwChangeErr.textContent = 'New password must be at least 4 characters.';
      pwChangeErr.hidden = false;
      return;
    }
    if (isConnected) {
      auth._pendingNewOfflinePw = nw;
      socket.emit('auth_change_password', { current_password: cur, new_password: nw });
    } else if (verifyOfflinePassword(cur)) {
      saveOfflineVerifier(nw);
      auth.usingDefault = false;
      closePwChange();
      updateAuthUI();
      logSerial('Offline master password updated');
    } else {
      pwChangeErr.textContent = 'Current password is incorrect.';
      pwChangeErr.hidden = false;
    }
  });

  // ---- Server Socket Auth Listeners ----
  socket.on('connect', () => {
    if (auth.token) socket.emit('auth_resume', { token: auth.token });
    else socket.emit('auth_status', {});
    updateAuthUI();
  });
  socket.on('disconnect', () => updateAuthUI());

  socket.on('auth_state', (st) => {
    if (!st) return;
    auth.loggedIn = !!st.logged_in;
    auth.unlocked = new Set(Array.isArray(st.unlocked) ? st.unlocked : []);
    if (st.using_default != null) auth.usingDefault = !!st.using_default;
    if (st.token) {
      auth.token = st.token;
      sessionStorage.setItem(TOKEN_KEY, st.token);
    } else if (!auth.loggedIn) {
      auth.token = '';
      sessionStorage.removeItem(TOKEN_KEY);
    }
    updateAuthUI();
  });

  socket.on('auth_login_result', (res) => {
    if (!res) return;
    if (res.ok) {
      saveOfflineVerifier(loginPwInput.value);
      loginPwInput.value = '';
      loginErrTxt.hidden = true;
      auth.loggedIn = true;
      auth.unlocked = new Set(res.unlocked || []);
      auth.usingDefault = !!res.using_default;
      if (res.token) {
        auth.token = res.token;
        sessionStorage.setItem(TOKEN_KEY, res.token);
      }
      updateAuthUI();
      socket.emit('route_list', {});
    } else {
      loginErrTxt.textContent = res.error || 'Incorrect password.';
      loginErrTxt.hidden = false;
    }
  });

  socket.on('auth_unlock_result', (res) => {
    if (!res) return;
    if (res.ok) {
      auth.unlocked = new Set(res.unlocked || []);
      const cb = auth.pendingCallback;
      closePrompt();
      updateAuthUI();
      if (cb) cb();
    } else {
      pwPromptErr.textContent = res.error || 'Incorrect password.';
      pwPromptErr.hidden = false;
    }
  });

  socket.on('auth_change_result', (res) => {
    if (!res) return;
    if (res.ok) {
      if (auth._pendingNewOfflinePw) {
        saveOfflineVerifier(auth._pendingNewOfflinePw);
        delete auth._pendingNewOfflinePw;
      }
      auth.usingDefault = false;
      closePwChange();
      updateAuthUI();
      logSerial('Master password updated on UNO Q');
    } else {
      delete auth._pendingNewOfflinePw;
      pwChangeErr.textContent = res.error || 'Failed to update password.';
      pwChangeErr.hidden = false;
    }
  });

  socket.on('auth_required', (req) => {
    if (!req) return;
    if (req.scope === 'login') {
      auth.loggedIn = false;
      auth.unlocked.clear();
      updateAuthUI();
    } else if (req.scope && SCOPE_LABELS[req.scope]) {
      auth.unlocked.delete(req.scope);
      updateAuthUI();
      openPrompt(req.scope, SCOPE_LABELS[req.scope]);
    }
  });

  updateAuthUI();
})();