// app.js —— 3D 画面、操控输入（手柄/键盘/触屏）、仪表和面板
{
  const $ = (id) => document.getElementById(id);
  // 机型：网址 ?model=e1 / ?model=s300 优先，其次上次选的，默认琛光 E1 Mini
  const MODEL_KEY = "drone-sim-model";
  let modelId = location.hash.slice(1) || new URLSearchParams(location.search).get("model");
  try { modelId = modelId || localStorage.getItem(MODEL_KEY); } catch (e) {}
  if (!window.DroneSim.MODELS[modelId]) modelId = "e1";
  window.DroneSim.setModel(modelId);
  const { Sim, ROOM, P, MODELS } = window.DroneSim;
  const STATE = ["未解锁", "已解锁", "失控保护", "炸机锁定"];
  const isTouch = matchMedia("(pointer: coarse)").matches;
  if (isTouch) document.body.classList.add("touch");

  // ---------- 小工具 ----------
  function toast(msg) {
    const d = document.createElement("div");
    d.textContent = msg;
    $("toast").appendChild(d);
    setTimeout(() => d.remove(), 4600);
    while ($("toast").children.length > 3) $("toast").firstChild.remove();
  }
  let prefs = {};
  try { prefs = JSON.parse(localStorage.getItem("drone-sim-prefs") || "{}"); } catch (e) { prefs = {}; }
  function savePrefs(p) { try { localStorage.setItem("drone-sim-prefs", JSON.stringify(p)); } catch (e) {} }

  // ---------- 串口 ----------
  let serBuf = "", serLines = [];
  const serialEl = $("serial");
  function onSerial(s) {
    serBuf += s;
    let i;
    while ((i = serBuf.indexOf("\n")) >= 0) {
      const line = serBuf.slice(0, i);
      serBuf = serBuf.slice(i + 1);
      serLines.push(line);
      if (serLines.length > 300) serLines.shift();
      handleLine(line);
    }
    serialEl.textContent = serLines.join("\n");
    serialEl.scrollTop = serialEl.scrollHeight;
  }
  function handleLine(line) {
    if (/解锁！|上锁$|失控保护|炸机|停机|找不到|校准/.test(line) && !/^状态=/.test(line)) toast("飞控：" + line);
    const m = line.match(/akp=([\d.]+)\s+rkp=([\d.]+) rki=([\d.]+) rkd=([\d.]+)\s+ykp=([\d.]+) yki=([\d.]+)/);
    if (m) TUNE.forEach((t, k) => { t.val = +m[k + 1]; t.inp.value = t.val; t.out.textContent = t.val; });
  }

  // ---------- 机型切换 ----------
  $("model").textContent = P.short;
  $("mname").textContent = P.name;
  $("mspec").textContent = `${Math.round(P.mass * 1000)}g · 对角轴距 ${Math.round(P.arm * 2000)}mm · ${Math.round(P.prop * 1000)}mm 桨 · 1S ${P.capacity}mAh · 推重比约 ${((4 * P.Tmax) / (P.mass * 9.81)).toFixed(1)}`;
  document.querySelectorAll("[data-model]").forEach((b) => {
    b.classList.toggle("on", b.dataset.model === P.id);
    b.addEventListener("click", () => {
      if (b.dataset.model === P.id) return;
      try { localStorage.setItem(MODEL_KEY, b.dataset.model); } catch (e) {}
      location.hash = b.dataset.model;   // 存不了 localStorage 时也能靠 #e1 / #s300 记住
      location.reload();
    });
  });

  // ---------- 仿真 ----------
  let sim;
  const gateState = { side: 1, count: 0 };
  async function start() {
    let bytes;
    try {
      bytes = await (await fetch("fw.wasm")).arrayBuffer();
      sim = new Sim(bytes, {
        onSerial, prefs,
        onEvent: (e, v) => {
          if (e === "prefs") savePrefs(v);
          if (e === "impact") toast(`撞击！速度 ${v.toFixed(1)} m/s`);
          if (e === "brownout") toast(`ESP32 欠压复位！3.3V 电源轨掉到 ${v.toFixed(2)} V，飞控重启中`);
          if (e === "dead") toast("电池彻底没电了，点“换满电电池”");
        },
      });
      await sim.boot();
      window.droneSim = sim;   // 方便在浏览器控制台里玩：droneSim.world / droneSim.serialSend("status")
      sim.serialSend("get");
    } catch (err) {
      $("bootMsg").textContent = "启动失败：" + err.message + "（浏览器需要支持 WebAssembly）";
      return;
    }
    $("boot").remove();
    fetch("fw_sources.sha256.txt").then((r) => r.text()).then((t) => ($("sha").textContent = t)).catch(() => {});
    buildPanels();
    requestAnimationFrame(frame);
  }

  // ---------- 3D 场景 ----------
  const view = $("view");
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  view.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x1a2622);
  const camera = new THREE.PerspectiveCamera(70, 1, 0.01, 50);
  scene.add(new THREE.HemisphereLight(0xfff4e0, 0x2a3a33, 0.9));
  const sun = new THREE.DirectionalLight(0xffffff, 0.6);
  sun.position.set(2, 4, 1);
  scene.add(sun);

  function canvasTex(w, h, draw, rep) {
    const c = document.createElement("canvas");
    c.width = w; c.height = h;
    draw(c.getContext("2d"), w, h);
    const t = new THREE.CanvasTexture(c);
    if (rep) { t.wrapS = t.wrapT = THREE.RepeatWrapping; t.repeat.set(rep[0], rep[1]); }
    t.anisotropy = 4;
    return t;
  }
  // 地板：50cm 一格的地垫，方便判断距离
  const floorTex = canvasTex(256, 256, (g, w, h) => {
    g.fillStyle = "#6b5a45"; g.fillRect(0, 0, w, h);
    for (let i = 0; i < 8; i++) { g.fillStyle = i % 2 ? "#735f48" : "#664f3c"; g.fillRect(0, i * 32, w, 32); }
    g.strokeStyle = "rgba(255,240,210,.35)"; g.lineWidth = 3; g.strokeRect(0, 0, w, h);
  }, [ROOM.y * 4, ROOM.x * 4]);
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(ROOM.y * 2, ROOM.x * 2), new THREE.MeshLambertMaterial({ map: floorTex }));
  floor.rotation.x = -Math.PI / 2;
  scene.add(floor);
  const wallTex = canvasTex(64, 64, (g, w, h) => { g.fillStyle = "#c9cfc6"; g.fillRect(0, 0, w, h); g.fillStyle = "#bfc6bc"; g.fillRect(0, 0, w, 2); }, [8, 6]);
  const room = new THREE.Mesh(new THREE.BoxGeometry(ROOM.y * 2, ROOM.h, ROOM.x * 2), new THREE.MeshLambertMaterial({ map: wallTex, side: THREE.BackSide }));
  room.position.y = ROOM.h / 2 - 0.01;
  scene.add(room);
  // 起降垫
  const pad = new THREE.Mesh(new THREE.CircleGeometry(0.25, 40), new THREE.MeshLambertMaterial({
    map: canvasTex(256, 256, (g) => {
      g.fillStyle = "#0e3b2c"; g.beginPath(); g.arc(128, 128, 128, 0, 7); g.fill();
      g.strokeStyle = "#d08a3c"; g.lineWidth = 10; g.beginPath(); g.arc(128, 128, 104, 0, 7); g.stroke();
      g.fillStyle = "#f3f1e8"; g.font = "bold 120px sans-serif"; g.textAlign = "center"; g.textBaseline = "middle"; g.fillText("H", 128, 136);
    }),
  }));
  pad.rotation.x = -Math.PI / 2; pad.position.y = 0.002;
  scene.add(pad);
  // 穿越圈：正前方 2.5 米，高 1.2 米
  const GATE = { z: -2.5, y: 1.2, r: 0.4 };
  const gate = new THREE.Mesh(new THREE.TorusGeometry(GATE.r, 0.03, 12, 48), new THREE.MeshLambertMaterial({ color: 0xd08a3c, emissive: 0x3a1e00 }));
  gate.position.set(0, GATE.y, GATE.z);
  scene.add(gate);
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.015, GATE.y - GATE.r), new THREE.MeshLambertMaterial({ color: 0x444444 }));
  pole.position.set(0, (GATE.y - GATE.r) / 2, GATE.z);
  scene.add(pole);
  // 一些家具，帮助判断尺度
  function box(w, h, d, x, z, color) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), new THREE.MeshLambertMaterial({ color }));
    m.position.set(x, h / 2, z);
    scene.add(m);
  }
  box(1.8, 0.45, 0.8, -ROOM.y + 0.45, 1.5, 0x3d5a73);   // 沙发
  box(1.8, 0.25, 0.2, -ROOM.y + 0.15, 1.5, 0x34506a);
  box(0.6, 1.8, 0.35, ROOM.y - 0.2, -ROOM.x + 0.4, 0x7a5a3a);   // 书架
  box(1.2, 0.75, 0.6, ROOM.y - 0.35, 2.2, 0x8a6a48);      // 书桌
  // 墙上的窗
  const win = new THREE.Mesh(new THREE.PlaneGeometry(1.6, 1.0), new THREE.MeshBasicMaterial({ color: 0x9fc6e0 }));
  win.position.set(0, 1.5, -ROOM.x + 0.01);
  scene.add(win);

  // ---------- 飞机模型（真实尺寸：轴距 100mm，65mm 桨）----------
  // three.js 坐标：右 +x，上 +y，前 -z
  const drone = new THREE.Group();
  scene.add(drone);
  const d = P.arm / Math.SQRT2;
  const mat = (c, e) => new THREE.MeshLambertMaterial({ color: c, emissive: e || 0 });
  [45, -45].forEach((deg) => {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(P.id === "e1" ? 0.009 : 0.008, P.id === "e1" ? 0.0016 : 0.004, P.arm * 2), mat(P.id === "e1" ? 0x1d1d1d : 0x222222));
    arm.rotation.y = (deg * Math.PI) / 180;
    drone.add(arm);
  });
  if (P.id === "e1") {
    // 琛光 E1 Mini：整块 PCB 当机架（中间大板 + 四条 PCB 臂），上面插 ESP32 30 针开发板，电池绑在肚子下
    const pcb = new THREE.Mesh(new THREE.BoxGeometry(0.034, 0.0016, 0.058), mat(0x1d1d1d));
    pcb.position.y = 0.003; drone.add(pcb);
    const dev = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.0016, 0.051), mat(0x1b3a7a));
    dev.position.y = 0.0115; drone.add(dev);
    [-0.0125, 0.0125].forEach((x) => { const h = new THREE.Mesh(new THREE.BoxGeometry(0.0025, 0.0085, 0.038), mat(0x111111)); h.position.set(x, 0.007, 0); drone.add(h); });
    const esp = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.003, 0.025), mat(0xb8b8b8));
    esp.position.set(0, 0.0138, -0.011); drone.add(esp);
    const usb = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.003, 0.006), mat(0x999999));
    usb.position.set(0, 0.0138, 0.024); drone.add(usb);
    const batt = new THREE.Mesh(new THREE.BoxGeometry(0.02, 0.009, 0.05), mat(0xc0392b));
    batt.position.y = -0.003; drone.add(batt);
    var ledR = new THREE.Mesh(new THREE.SphereGeometry(0.0025, 8, 8), new THREE.MeshBasicMaterial({ color: 0x330000 }));
    var ledG = new THREE.Mesh(new THREE.SphereGeometry(0.0025, 8, 8), new THREE.MeshBasicMaterial({ color: 0x003300 }));
    ledR.position.set(-0.008, 0.0135, 0.016); ledG.position.set(0.008, 0.0135, 0.016);
    drone.add(ledR, ledG);
  } else {
    const pcb = new THREE.Mesh(new THREE.BoxGeometry(0.036, 0.0016, 0.036), mat(0x0e5a3c));
    pcb.position.y = 0.004; drone.add(pcb);
    const esp = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.0032, 0.025), mat(0xb8b8b8));
    esp.position.set(0, 0.0065, 0.002); drone.add(esp);
    const mpu = new THREE.Mesh(new THREE.BoxGeometry(0.006, 0.002, 0.006), mat(0x111111));
    mpu.position.set(0, 0.0055, -0.014); drone.add(mpu);
    const batt = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.012, 0.045), mat(0x2b5fa8));
    batt.position.y = -0.008; drone.add(batt);
    var ledR = new THREE.Mesh(new THREE.SphereGeometry(0.0025, 8, 8), new THREE.MeshBasicMaterial({ color: 0x330000 }));
    var ledG = new THREE.Mesh(new THREE.SphereGeometry(0.0025, 8, 8), new THREE.MeshBasicMaterial({ color: 0x003300 }));
    ledR.position.set(-0.008, 0.006, 0.016); ledG.position.set(0.008, 0.006, 0.016);
    drone.add(ledR, ledG);
  }
  // 电机顺序 M1 右后、M2 右前、M3 左后、M4 左前；前面两个桨用橙色，方便认机头
  const mPos = [[d, d], [d, -d], [-d, d], [-d, -d]];
  const props = mPos.map(([x, z], i) => {
    const can = new THREE.Mesh(new THREE.CylinderGeometry(0.0045, 0.0045, 0.02, 12), mat(0x888888));
    can.position.set(x, 0.006, z); drone.add(can);
    const front = z < 0;
    const disc = new THREE.Mesh(new THREE.CircleGeometry(P.prop / 2, 24), new THREE.MeshBasicMaterial({ color: front ? 0xff8a2a : 0xdddddd, transparent: true, opacity: 0.15, side: THREE.DoubleSide, depthWrite: false }));
    disc.rotation.x = -Math.PI / 2; disc.position.set(x, 0.017, z); drone.add(disc);
    const blade = new THREE.Mesh(new THREE.BoxGeometry(P.prop, 0.001, 0.007), mat(front ? 0xff8a2a : 0xeeeeee));
    blade.position.set(x, 0.017, z); drone.add(blade);
    return { disc, blade, dir: [1, -1, -1, 1][i] };
  });
  // 地上的影子（帮助判断高度）
  const shadow = new THREE.Mesh(new THREE.CircleGeometry(0.07, 24), new THREE.MeshBasicMaterial({ color: 0, transparent: true, opacity: 0.4, depthWrite: false }));
  shadow.rotation.x = -Math.PI / 2;
  scene.add(shadow);

  function placeDrone(pos, q) {
    // NED -> three：x=东, y=上, z=南
    drone.position.set(pos[1], -pos[2], -pos[0]);
    drone.quaternion.set(q[2], -q[3], -q[1], q[0]);
    const h = -pos[2];
    shadow.position.set(pos[1], 0.003, -pos[0]);
    const s = 1 + h * 0.6;
    shadow.scale.set(s, s, s);
    shadow.material.opacity = Math.max(0.08, 0.45 - h * 0.15);
  }

  // ---------- 相机 ----------
  let camMode = "chase";
  const camPos = new THREE.Vector3(0, 0.5, 0.8);
  document.querySelectorAll("#cam [data-cam]").forEach((b) =>
    b.addEventListener("click", () => {
      camMode = b.dataset.cam;
      document.querySelectorAll("#cam [data-cam]").forEach((x) => x.classList.toggle("on", x === b));
    })
  );
  function updateCamera(dt) {
    const p = drone.position;
    if (camMode === "fpv") {
      camera.fov = 100;
      const off = new THREE.Vector3(0, 0.012, -0.02).applyQuaternion(drone.quaternion);
      camera.position.copy(p).add(off);
      const tilt = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), (15 * Math.PI) / 180);
      camera.quaternion.copy(drone.quaternion).multiply(tilt);
    } else if (camMode === "pilot") {
      // 你站在房间后墙边，眼睛 1.6 米高，跟着飞机转头
      camera.fov = 55;
      camera.position.set(0, 1.6, ROOM.x - 0.5);
      camera.lookAt(p);
      const dist = camera.position.distanceTo(p);
      camera.fov = Math.max(18, Math.min(60, 2 * Math.atan(0.6 / dist) * 57.3 * 1.8));
    } else {
      camera.fov = 70;
      const e = new THREE.Euler().setFromQuaternion(drone.quaternion, "YXZ");
      const back = new THREE.Vector3(Math.sin(e.y) * 0.55, 0.28, Math.cos(e.y) * 0.55);
      const want = p.clone().add(back);
      want.x = Math.max(-ROOM.y + 0.1, Math.min(ROOM.y - 0.1, want.x));
      want.z = Math.max(-ROOM.x + 0.1, Math.min(ROOM.x - 0.1, want.z));
      want.y = Math.max(0.08, Math.min(ROOM.h - 0.1, want.y));
      camPos.lerp(want, 1 - Math.exp(-dt * 4));
      camera.position.copy(camPos);
      camera.lookAt(p.x, p.y + 0.03, p.z);
    }
    camera.updateProjectionMatrix();
  }
  function resize() {
    const w = view.clientWidth, h = view.clientHeight;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(view);

  // ---------- 输入：键盘 ----------
  const keys = new Set();
  addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT") return;
    keys.add(e.code);
    if (e.code === "KeyR") resetPos();
    if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight", "Space"].includes(e.code)) e.preventDefault();
  });
  addEventListener("keyup", (e) => keys.delete(e.code));
  addEventListener("blur", () => keys.clear());
  const kb = { thr: 0, yaw: 0, roll: 0, pitch: 0, climb: 0 };
  const ramp = (v, target, rate, dt) => v + Math.max(-rate * dt, Math.min(rate * dt, target - v));

  // ---------- 输入：触屏摇杆 ----------
  const touch = { lx: 0, ly: -1, rx: 0, ry: 0, active: false };
  function bindStick(el, onMove, sticky) {
    const knob = el.querySelector("i");
    let id = null;
    const set = (x, y) => { knob.style.left = 44 + x * 44 + "px"; knob.style.top = 44 - y * 44 + "px"; onMove(x, y); };
    const move = (e) => {
      const r = el.getBoundingClientRect();
      let x = (e.clientX - r.left - r.width / 2) / (r.width / 2 - 20), y = -(e.clientY - r.top - r.height / 2) / (r.height / 2 - 20);
      const n = Math.hypot(x, y);
      if (n > 1) { x /= n; y /= n; }
      set(x, y);
    };
    el.addEventListener("pointerdown", (e) => { id = e.pointerId; el.setPointerCapture(id); touch.active = true; move(e); });
    el.addEventListener("pointermove", (e) => { if (e.pointerId === id) move(e); });
    const up = (e) => { if (e.pointerId !== id) return; id = null; const s = sticky(); set(0, s === null ? 0 : s); };
    el.addEventListener("pointerup", up);
    el.addEventListener("pointercancel", up);
    return set;
  }
  // 左摇杆：辅助开 = 回中；辅助关 = 油门不回中（停在松手的位置，左右回中）
  const setL = bindStick($("stL"), (x, y) => { touch.lx = x; touch.ly = y; }, () => (assist ? 0 : touch.ly));
  bindStick($("stR"), (x, y) => { touch.rx = x; touch.ry = y; }, () => 0);
  const tbtn = { a: false, b: false, y: false };
  [["tArm", "a"], ["tDis", "b"], ["tMode", "y"]].forEach(([id, k]) => {
    const el = $(id);
    el.addEventListener("pointerdown", (e) => { e.preventDefault(); tbtn[k] = true; touch.active = true; });
    ["pointerup", "pointerleave", "pointercancel"].forEach((ev) => el.addEventListener(ev, () => (tbtn[k] = false)));
  });

  // ---------- 定高辅助（模拟以后加气压计；真机固件没有）----------
  let assist = P.assist, targetAlt = 0, baroF = 0;
  function showAssist() {
    $("assist").textContent = "定高辅助：" + (assist ? "开" : "关");
    $("assist").classList.toggle("on", assist);
    $("stLlab").textContent = assist ? "上下：升降 左右：偏航" : "上下：油门 左右：偏航";
  }
  showAssist();
  $("assist").addEventListener("click", () => {
    assist = !assist;
    showAssist();
    targetAlt = -sim.world.pos[2];
    kb.thr = 0;
    if (!assist) setL(0, -1);
    else setL(0, 0);
  });
  if (isTouch) setL(0, assist ? 0 : -1);

  // ---------- 组合所有输入，填进虚拟遥控器 ----------
  let rumbleT = 0, xHeld = false;
  function readInputs(dt) {
    const pad = { thr: 0, yaw: 0, roll: 0, pitch: 0, a: false, b: false, x: false, y: false };
    let climb = 0, thrRaw = null;
    // 手柄
    const gp = [...(navigator.getGamepads ? navigator.getGamepads() : [])].find((g) => g && g.connected);
    let gpActive = false;
    if (gp) {
      const ax = (i) => gp.axes[i] || 0, bt = (i) => (gp.buttons[i] ? gp.buttons[i].pressed : false);
      const rt = gp.buttons[7] ? gp.buttons[7].value : 0;
      gpActive = Math.abs(ax(0)) + Math.abs(ax(1)) + Math.abs(ax(2)) + Math.abs(ax(3)) > 0.15 || rt > 0.02 || gp.buttons.some((b) => b.pressed);
      if (gpActive) {
        pad.yaw = ax(0); pad.roll = ax(2); pad.pitch = -ax(3);
        if (assist) climb = -ax(1); else thrRaw = rt;
        pad.a = bt(0); pad.b = bt(1); pad.x = bt(2); pad.y = bt(3);
        const tl = sim.remote.tele;
        if (tl && tl.vbat < 3.4 && performance.now() - rumbleT > 2000 && gp.vibrationActuator) {
          rumbleT = performance.now();
          gp.vibrationActuator.playEffect("dual-rumble", { duration: 250, strongMagnitude: 0.5, weakMagnitude: 0.5 }).catch(() => {});
        }
      }
    }
    // 键盘
    const k = (c) => keys.has(c);
    const anyKey = keys.size > 0;
    kb.yaw = ramp(kb.yaw, (k("KeyD") ? 1 : 0) - (k("KeyA") ? 1 : 0), 4, dt);
    kb.roll = ramp(kb.roll, ((k("ArrowRight") ? 1 : 0) - (k("ArrowLeft") ? 1 : 0)) * 0.8, 4, dt);
    kb.pitch = ramp(kb.pitch, ((k("ArrowUp") ? 1 : 0) - (k("ArrowDown") ? 1 : 0)) * 0.8, 4, dt);
    const ws = (k("KeyW") ? 1 : 0) - (k("KeyS") ? 1 : 0);
    if (!assist) kb.thr = Math.max(0, Math.min(1, kb.thr + ws * 0.45 * dt));
    if (!gpActive) {
      if (anyKey || !touch.active) {
        pad.yaw = kb.yaw; pad.roll = kb.roll; pad.pitch = kb.pitch;
        if (assist) climb = ws; else thrRaw = kb.thr;
      }
      if (touch.active) {
        if (Math.abs(touch.lx) > 0.02) pad.yaw = touch.lx;
        if (Math.abs(touch.rx) > 0.02) pad.roll = touch.rx;
        if (Math.abs(touch.ry) > 0.02) pad.pitch = touch.ry;
        if (!anyKey) { if (assist) climb = touch.ly; else thrRaw = (touch.ly + 1) / 2; }
      }
      pad.a = pad.a || k("KeyE") || tbtn.a;
      pad.b = pad.b || k("KeyQ") || tbtn.b;
      pad.y = pad.y || k("KeyM") || tbtn.y;
      pad.x = pad.x || k("KeyC");
    }
    // 油门
    const w = sim.world;
    if (assist) {
      // 模拟气压计：10cm 噪声 + 低通
      baroF += 0.1 * (-w.pos[2] + 0.1 * (Math.random() * 2 - 1) - baroF);
      if (!sim.remote.armed) targetAlt = Math.max(0, -w.pos[2]);
      targetAlt = Math.max(-0.2, Math.min(ROOM.h - 0.3, targetAlt + (Math.abs(climb) > 0.08 ? climb : 0) * 0.8 * dt));
      if (targetAlt <= 0 && baroF < 0.08) { pad.thr = 0; targetAlt = 0; }
      else pad.thr = sim.hoverThrottle() + 0.35 * (targetAlt - baroF) + 0.25 * w.vel[2];
      pad.thr = Math.max(0, Math.min(0.95, pad.thr));
    } else pad.thr = thrRaw || 0;
    if (pad.x && !xHeld) toast("按住 3 秒：校准水平（飞机要放平、上锁）");
    xHeld = pad.x;
    sim.pad = pad;
  }

  // ---------- 面板 ----------
  const TUNE = [
    { k: "akp", name: "角度 P", min: 1, max: 15, step: 0.5, def: 6.0 },
    { k: "rkp", name: "角速度 P", min: 0.004, max: 0.08, step: 0.001, def: 0.02 },
    { k: "rki", name: "角速度 I", min: 0, max: 0.6, step: 0.01, def: 0.15 },
    { k: "rkd", name: "角速度 D", min: 0, max: 0.003, step: 0.0001, def: 0.0006 },
    { k: "ykp", name: "偏航 P", min: 0.005, max: 0.12, step: 0.005, def: 0.04 },
    { k: "yki", name: "偏航 I", min: 0, max: 0.4, step: 0.01, def: 0.1 },
  ];
  function buildPanels() {
    // tabs
    document.querySelectorAll("#tabs button").forEach((b) =>
      b.addEventListener("click", () => {
        document.querySelectorAll("#tabs button").forEach((x) => x.classList.toggle("on", x === b));
        document.querySelectorAll(".pane").forEach((p) => p.classList.toggle("show", p.id === b.dataset.p));
      })
    );
    $("panelBtn").addEventListener("click", () => $("panel").classList.toggle("open"));
    // tuning
    $("tune").innerHTML = TUNE.map((t) => `<div class="sl"><span>${t.name}</span><input type="range" id="t_${t.k}" min="${t.min}" max="${t.max}" step="${t.step}" value="${t.def}"><output class="num" id="o_${t.k}">${t.def}</output></div>`).join("");
    TUNE.forEach((t) => {
      t.inp = $("t_" + t.k); t.out = $("o_" + t.k);
      t.inp.addEventListener("input", () => (t.out.textContent = t.inp.value));
      t.inp.addEventListener("change", () => sim.serialSend(`set ${t.k} ${t.inp.value}`));
    });
    $("tGet").onclick = () => sim.serialSend("get");
    $("tSave").onclick = () => sim.serialSend("save");
    $("tDef").onclick = () => { TUNE.forEach((t) => sim.serialSend(`set ${t.k} ${t.def}`)); sim.serialSend("get"); };
    // serial
    $("serform").addEventListener("submit", (e) => { e.preventDefault(); const v = $("serin").value.trim(); if (v) { onSerial("> " + v + "\n"); sim.serialSend(v); } $("serin").value = ""; });
    document.querySelectorAll("[data-cmd]").forEach((b) => (b.onclick = () => { onSerial("> " + b.dataset.cmd + "\n"); sim.serialSend(b.dataset.cmd); }));
    // faults
    const W = sim.world, F = W.fault, R = sim.radio;
    const slider = (id, out, fn, fmt) => { const el = $(id); const f = () => { fn(+el.value); $(out).textContent = fmt(+el.value); }; el.addEventListener("input", f); f(); };
    slider("fWind", "oWind", (v) => (F.wind = v), (v) => (v === 0 ? "无" : Math.round(v * 100) + "%"));
    slider("fCg", "oCg", (v) => (F.cgOffset = v), (v) => v + " mm");
    slider("fLoss", "oLoss", (v) => (R.loss = v), (v) => Math.round(v * 100) + "%");
    slider("fLat", "oLat", (v) => (R.latency = v), (v) => v + " ms");
    $("fR").value = P.rInt;
    slider("fR", "oR", (v) => (F.rInt = v), (v) => Math.round(v * 1000) + " mΩ");
    $("fRc").onclick = () => { sim.remote.on = !sim.remote.on; $("fRc").classList.toggle("on", !sim.remote.on); $("fRc").textContent = sim.remote.on ? "关掉遥控器" : "打开遥控器"; };
    $("fImu").onclick = () => { F.imuLoose = !F.imuLoose; $("fImu").classList.toggle("on", F.imuLoose); $("fImu").textContent = F.imuLoose ? "把 MPU6050 接好" : "MPU6050 接线松了"; };
    $("fLow").onclick = () => { W.mah = Math.max(W.mah, 425); sim.dead = false; toast("电池只剩约 15%：注意红灯快闪"); };
    $("fFull").onclick = () => { W.mah = 0; sim.dead = false; };
    $("fBoot").onclick = () => reboot();
    const LV = [["正常", 1], ["半坏", 0.5], ["坏了", 0]];
    $("motors").innerHTML = ["M1 右后", "M2 右前", "M3 左后", "M4 左前"].map((n, i) =>
      `<div class="motorrow"><span>${n.split(" ")[0]}</span>${LV.map(([l, v], j) => `<button data-m="${i}" data-v="${v}" class="${j === 0 ? "on" : ""}">${l}</button>`).join("")}</div>`).join("") +
      `<p class="note">四轴没有多余的电机：任何一个坏掉，另外三个都救不回来。半坏（推力只有一半，比如 MOS 管虚焊、电机老化）时 PID 会拼命补偿，看电机条就知道是哪个。</p>`;
    $("motors").querySelectorAll("button").forEach((b) => (b.onclick = () => {
      const i = +b.dataset.m;
      F.motorGain[i] = +b.dataset.v;
      $("motors").querySelectorAll(`[data-m="${i}"]`).forEach((x) => x.classList.toggle("on", x === b));
    }));
  }
  async function reboot() {
    sim.dead = false;
    await sim.boot();
    sim.serialSend("get");
  }
  async function resetPos() {
    sim.world.reset();
    sim.remote.armed = false;
    targetAlt = 0;
    gateState.count = 0;
    await reboot();
  }

  // ---------- 仪表 ----------
  const att = $("att"), attG = att.getContext("2d");
  const chart = $("chart"), chG = chart.getContext("2d");
  const hist = [];
  let flyTime = 0;
  function drawAtt(e, est) {
    const W = (att.width = att.clientWidth * 2), H = (att.height = att.clientHeight * 2);
    attG.clearRect(0, 0, W, H);
    const pairs = [["横滚", e[0], est[0]], ["俯仰", e[1], est[1]]];
    pairs.forEach(([name, tr, es], i) => {
      const cx = W * (0.25 + 0.5 * i), cy = H * 0.5, r = H * 0.36;
      attG.strokeStyle = "#2f5a4a"; attG.lineWidth = 2; attG.beginPath(); attG.arc(cx, cy, r, 0, 7); attG.stroke();
      const line = (a, c, wd) => { attG.strokeStyle = c; attG.lineWidth = wd; attG.beginPath(); attG.moveTo(cx - r * Math.cos(a), cy - r * Math.sin(a)); attG.lineTo(cx + r * Math.cos(a), cy + r * Math.sin(a)); attG.stroke(); };
      line(i === 0 ? tr : -tr, "#e6efe9", 4);
      line(i === 0 ? es : -es, "#5fd39a", 2);
      attG.fillStyle = "#9fb3a8"; attG.font = "22px sans-serif"; attG.textAlign = "center";
      attG.fillText(`${name} ${(tr * 57.3).toFixed(1)}°`, cx, H - 4);
    });
  }
  function drawChart() {
    if (!$("pChart").classList.contains("show")) return;
    const W = (chart.width = chart.clientWidth * 2), H = (chart.height = chart.clientHeight * 2);
    chG.clearRect(0, 0, W, H);
    const yOf = (deg) => H / 2 - (deg / 45) * (H / 2 - 10);
    chG.strokeStyle = "#1f3a30"; chG.lineWidth = 1;
    [-30, -15, 0, 15, 30].forEach((v) => { chG.beginPath(); chG.moveTo(0, yOf(v)); chG.lineTo(W, yOf(v)); chG.stroke(); chG.fillStyle = "#5b7468"; chG.font = "20px sans-serif"; chG.fillText(v + "°", 6, yOf(v) - 4); });
    const series = [[0, "#d08a3c", 3], [1, "#e6efe9", 3], [2, "#5fd39a", 2]];
    series.forEach(([k, c, wd]) => {
      chG.strokeStyle = c; chG.lineWidth = wd; chG.beginPath();
      hist.forEach((h, i) => { const x = (i / 600) * W, y = yOf(h[k]); i ? chG.lineTo(x, y) : chG.moveTo(x, y); });
      chG.stroke();
    });
  }
  function updateHud(dt) {
    const w = sim.world, st = sim.fwState(), tl = sim.remote.tele;
    const el = $("state");
    el.textContent = sim.dead ? "电池没电" : STATE[st] || "?";
    el.className = "chip s" + st;
    $("ledR").classList.toggle("on", !!sim.led.r);
    $("ledG").classList.toggle("on", !!sim.led.g);
    ledR.material.color.setHex(sim.led.r ? 0xff2a1a : 0x330000);
    ledG.material.color.setHex(sim.led.g ? 0x2aff6a : 0x003300);
    $("bat").textContent = `电池 ${w.vload.toFixed(2)} V`;
    $("bat").style.borderColor = w.vload < 3.4 ? "var(--bad)" : "";
    const lq = tl && w.t - sim.remote.teleT < 1e6 ? tl.lq : 0;
    $("link").textContent = sim.remote.on ? `信号 ${lq}%` : "遥控器关";
    $("mode").textContent = sim.remote.acro ? "特技模式" : "自稳模式";
    for (let i = 0; i < 4; i++) {
      $("b" + i).style.width = (w.duty[i] * 100).toFixed(0) + "%";
      $("r" + i).textContent = (w.motor[i] * (w.vload / 4.2) * P.rpmMax / 1000).toFixed(1) + "k rpm";
    }
    $("kAlt").textContent = (-w.pos[2]).toFixed(2) + " m";
    $("kCur").textContent = w.current.toFixed(1) + " A";
    $("kRail").textContent = w.rail.toFixed(2) + " V";
    $("kRail").style.color = w.rail < 3.0 ? "var(--bad)" : "";
    $("kMah").textContent = Math.round(w.mah) + " mAh";
    if (st === 1 && !w.onGround) flyTime += dt;
    $("kTime").textContent = `${Math.floor(flyTime / 60)}:${String(Math.floor(flyTime % 60)).padStart(2, "0")}`;
    const e = w.euler(), est = sim.fwAttitude();
    drawAtt(e, est);
    hist.push([sim.pad.roll ? window.DroneSim.Remote.shape(sim.pad.roll) / 1000 * 30 : 0, e[0] * 57.3, est[0] * 57.3]);
    if (hist.length > 600) hist.shift();
    drawChart();
    // 穿圈计数
    const p = drone.position;
    const side = Math.sign(p.z - GATE.z) || 1;
    if (side !== gateState.side) {
      if (Math.hypot(p.x, p.y - GATE.y) < GATE.r - 0.04) { gateState.count++; toast("穿圈成功！"); }
      gateState.side = side;
    }
    $("gate").textContent = "穿圈 " + gateState.count;
  }

  // ---------- 声音：空心杯电机的嗡嗡声，音调跟着转速 ----------
  let audio = null;
  $("snd").addEventListener("click", () => {
    if (audio) { audio.ctx.close(); audio = null; $("snd").classList.remove("on"); return; }
    try {
      const ctx = new (window.AudioContext || window.webkitAudioContext)();
      const gain = ctx.createGain(); gain.gain.value = 0; gain.connect(ctx.destination);
      const oscs = [0, 1, 2, 3].map(() => { const o = ctx.createOscillator(); o.type = "sawtooth"; o.connect(gain); o.start(); return o; });
      audio = { ctx, gain, oscs };
      $("snd").classList.add("on");
    } catch (e) { toast("浏览器不让播放声音"); }
  });

  // ---------- 主循环 ----------
  let last = performance.now(), busy = false, spin = [0, 0, 0, 0];
  async function frame(now) {
    requestAnimationFrame(frame);
    const dt = Math.min(0.05, (now - last) / 1000);
    last = now;
    if (busy) return;
    busy = true;
    let pos = sim.world.pos, q = sim.world.q, motor = sim.world.motor;
    if (sim.playback.length) {
      const f = sim.playback.shift();
      pos = f.pos; q = f.q; motor = f.motor;
      sim.led = f.led;
    } else {
      readInputs(dt);
      if (!sim.dead) await sim.run(dt);
    }
    placeDrone(pos, q);
    props.forEach((pr, i) => {
      spin[i] += pr.dir * motor[i] * 60 * dt;
      pr.blade.rotation.y = spin[i];
      pr.blade.visible = motor[i] < 0.12;
      pr.disc.material.opacity = Math.min(0.45, motor[i] * 0.8);
    });
    if (audio) {
      const avg = motor.reduce((a, b) => a + b, 0) / 4;
      audio.gain.gain.setTargetAtTime(Math.min(0.06, avg * 0.08), audio.ctx.currentTime, 0.05);
      audio.oscs.forEach((o, i) => o.frequency.setTargetAtTime(60 + motor[i] * 800, audio.ctx.currentTime, 0.03));
    }
    updateHud(dt);
    updateCamera(dt);
    renderer.render(scene, camera);
    busy = false;
  }
  resize();
  start();
}
