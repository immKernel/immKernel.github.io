// app.js —— 电赛场地 3D 画面、地面站地图、代码/参数面板
{
  const $ = (id) => document.getElementById(id);
  const DS = window.DroneSim, N = window.Nuedc;
  DS.setModel("e1");
  const { P } = DS;
  const { FW, FH, CELL, NX, NY, PAD, GARAGE } = N;
  const STATE = ["未解锁", "已解锁", "失控保护", "炸机锁定"];
  const STEP_NAME = { takeoff: "起飞", route: "巡查", home: "返航", land: "降落", goto: "直飞", grid: "飞往方格", alt: "改高度", hover: "悬停", circle: "画圆", square: "正方形", visit: "访问方格", drop: "投放", search: "边巡查边找", align: "视觉对准", release: "投放", car: "派小车" };
  const store = {
    get(k, d) { try { const v = localStorage.getItem("nuedc-sim-" + k); return v == null ? d : JSON.parse(v); } catch (e) { return d; } },
    set(k, v) { try { localStorage.setItem("nuedc-sim-" + k, JSON.stringify(v)); } catch (e) {} },
  };
  const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
  function toast(msg) {
    const d = document.createElement("div");
    d.textContent = msg;
    $("toast").appendChild(d);
    setTimeout(() => d.remove(), 4600);
    while ($("toast").children.length > 3) $("toast").firstChild.remove();
  }

  // ---------- 3D 场景 ----------
  const view = $("view");
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.autoClear = false;
  view.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x1a2622);
  const camera = new THREE.PerspectiveCamera(55, 1, 0.01, 60);
  scene.add(new THREE.HemisphereLight(0xfff4e0, 0x2a3a33, 0.95));
  const sun = new THREE.DirectionalLight(0xffffff, 0.55);
  sun.position.set(2, 5, 1);
  scene.add(sun);
  const W3 = (x, y, z = 0) => new THREE.Vector3((x - FW / 2) / 100, z / 100, -(y - FH / 2) / 100);   // 场地 cm → three 米
  const mat = (c, e) => new THREE.MeshLambertMaterial({ color: c, emissive: e || 0 });

  // 房间：比赛场馆的灰地面
  const ROOM = DS.ROOM;
  const hallFloor = new THREE.Mesh(new THREE.PlaneGeometry(ROOM.y * 2, ROOM.x * 2), mat(0x4a4f4b));
  hallFloor.rotation.x = -Math.PI / 2;
  scene.add(hallFloor);
  const walls = new THREE.Mesh(new THREE.BoxGeometry(ROOM.y * 2, ROOM.h, ROOM.x * 2), new THREE.MeshLambertMaterial({ color: 0xc9cfc6, side: THREE.BackSide }));
  walls.position.y = ROOM.h / 2 - 0.01;
  scene.add(walls);

  // 场地喷绘布：画在 canvas 上当贴图（禁飞区、扫过的格子变了就重画）
  const S = 2.5;   // 每 cm 多少像素
  const fc = document.createElement("canvas");
  fc.width = FW * S; fc.height = FH * S;
  const fg = fc.getContext("2d");
  const fieldTex = new THREE.CanvasTexture(fc);
  fieldTex.anisotropy = 8;
  const field = new THREE.Mesh(new THREE.PlaneGeometry(FW / 100, FH / 100), new THREE.MeshLambertMaterial({ map: fieldTex }));
  field.rotation.x = -Math.PI / 2; field.position.y = 0.002;
  scene.add(field);
  function drawField() {
    const g = fg, m = mission;
    g.fillStyle = "#e9e6dc"; g.fillRect(0, 0, fc.width, fc.height);
    const Y = (y) => (FH - y) * S;
    for (let i = 1; i <= NX; i++) for (let j = 1; j <= NY; j++) {
      const k = N.key(i, j), x = (i - 1) * CELL * S, y = Y(j * CELL);
      if (m.nofly.has(k)) { g.fillStyle = "#8d918d"; g.fillRect(x, y, CELL * S, CELL * S); }
      else if (m.st && m.st.covered.has(k)) { g.fillStyle = "rgba(95,211,154,.28)"; g.fillRect(x, y, CELL * S, CELL * S); }
    }
    // 红色起降区
    g.fillStyle = "#c8352b"; g.fillRect((PAD.x - 20) * S, Y(PAD.y + 20), 40 * S, 40 * S);
    g.strokeStyle = "#f3f1e8"; g.lineWidth = 3; g.beginPath(); g.arc(PAD.x * S, Y(PAD.y), 6 * S, 0, 7); g.stroke();
    g.strokeStyle = "#5a5f5b"; g.lineWidth = 2;
    for (let i = 0; i <= NX; i++) { g.beginPath(); g.moveTo(i * CELL * S, 0); g.lineTo(i * CELL * S, fc.height); g.stroke(); }
    for (let j = 0; j <= NY; j++) { g.beginPath(); g.moveTo(0, j * CELL * S); g.lineTo(fc.width, j * CELL * S); g.stroke(); }
    // 上边、右边 1.8cm 黑色标志线
    g.fillStyle = "#111"; g.fillRect(0, 0, fc.width, 1.8 * S); g.fillRect(fc.width - 1.8 * S, 0, 1.8 * S, fc.height);
    g.fillStyle = "rgba(40,44,42,.55)"; g.font = `600 ${9 * S}px sans-serif`; g.textBaseline = "top";
    for (let i = 1; i <= NX; i++) for (let j = 1; j <= NY; j++) g.fillText(N.gname(i, j), ((i - 1) * CELL + 3) * S, Y(j * CELL) + 3 * S);
    fieldTex.needsUpdate = true;
  }
  // 车库
  const garage = new THREE.Mesh(new THREE.PlaneGeometry(0.4, 0.35), new THREE.MeshLambertMaterial({ color: 0x2b5fa8 }));
  garage.rotation.x = -Math.PI / 2; garage.position.copy(W3(GARAGE.x, GARAGE.y - 2, 0.3));
  scene.add(garage);

  // AprilTag 包裹：真的 tag36h11（码表在 vision.js 里，和视觉课同一份），15 cm 含白边，打印出来能被 MaixCam 识别
  function tagTexture(id) {
    const c = document.createElement("canvas"); c.width = c.height = 160;
    const g = c.getContext("2d");
    for (let gy = 0; gy < 10; gy++) for (let gx = 0; gx < 10; gx++) { g.fillStyle = VIS.tagCell(id, gx, gy) ? "#f4f4f0" : "#111"; g.fillRect(gx * 16, gy * 16, 16, 16); }
    const t = new THREE.CanvasTexture(c); t.anisotropy = 8; return t;
  }
  let tagMeshes = [];
  function buildTags() {
    tagMeshes.forEach((m) => scene.remove(m));
    tagMeshes = mission.packages.map((pk) => {
      const m = new THREE.Mesh(new THREE.PlaneGeometry(0.15, 0.15), new THREE.MeshLambertMaterial({ map: tagTexture(pk.id) }));
      m.rotation.x = -Math.PI / 2; m.rotation.z = pk.rot;
      m.position.copy(W3(pk.x, pk.y, 0.4));
      scene.add(m);
      return m;
    });
  }

  // 飞机：琛光 E1 Mini（和飞行模拟器同一个模型）
  const drone = new THREE.Group();
  scene.add(drone);
  const d = P.arm / Math.SQRT2;
  [45, -45].forEach((deg) => { const a = new THREE.Mesh(new THREE.BoxGeometry(0.009, 0.0016, P.arm * 2), mat(0x1d1d1d)); a.rotation.y = (deg * Math.PI) / 180; drone.add(a); });
  const pcb = new THREE.Mesh(new THREE.BoxGeometry(0.034, 0.0016, 0.058), mat(0x1d1d1d)); pcb.position.y = 0.003; drone.add(pcb);
  const dev = new THREE.Mesh(new THREE.BoxGeometry(0.028, 0.0016, 0.051), mat(0x1b3a7a)); dev.position.y = 0.0115; drone.add(dev);
  const esp = new THREE.Mesh(new THREE.BoxGeometry(0.018, 0.003, 0.025), mat(0xb8b8b8)); esp.position.set(0, 0.0138, -0.011); drone.add(esp);
  const batt = new THREE.Mesh(new THREE.BoxGeometry(0.02, 0.009, 0.05), mat(0xc0392b)); batt.position.y = -0.003; drone.add(batt);
  const camBox = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.008, 0.014), mat(0x222222)); camBox.position.set(0, -0.011, -0.018); drone.add(camBox);
  const taskLed = new THREE.Mesh(new THREE.SphereGeometry(0.005, 10, 10), new THREE.MeshBasicMaterial({ color: 0x113355 }));
  taskLed.position.set(0, 0.017, 0.02); drone.add(taskLed);
  const mPos = [[d, d], [d, -d], [-d, d], [-d, -d]];
  const props = mPos.map(([x, z], i) => {
    const can = new THREE.Mesh(new THREE.CylinderGeometry(0.0045, 0.0045, 0.02, 12), mat(0x888888)); can.position.set(x, 0.006, z); drone.add(can);
    const front = z < 0;
    const disc = new THREE.Mesh(new THREE.CircleGeometry(P.prop / 2, 24), new THREE.MeshBasicMaterial({ color: front ? 0xff8a2a : 0xdddddd, transparent: true, opacity: 0.15, side: THREE.DoubleSide, depthWrite: false }));
    disc.rotation.x = -Math.PI / 2; disc.position.set(x, 0.017, z); drone.add(disc);
    const blade = new THREE.Mesh(new THREE.BoxGeometry(P.prop, 0.001, 0.007), mat(front ? 0xff8a2a : 0xeeeeee)); blade.position.set(x, 0.017, z); drone.add(blade);
    return { disc, blade, dir: [1, -1, -1, 1][i] };
  });
  // 下视相机：挂在机身上，朝下，画面上方 = 机头
  const fpv = new THREE.PerspectiveCamera(48, 4 / 3, 0.01, 10);
  fpv.position.set(0, -0.012, -0.018); fpv.rotation.x = -Math.PI / 2;
  drone.add(fpv);
  // 激光：竖直向下的光束 + 地上的光斑
  const beamGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
  const beam = new THREE.Line(beamGeo, new THREE.LineBasicMaterial({ color: 0xff2a1a, transparent: true, opacity: 0.6 }));
  scene.add(beam);
  const spot = new THREE.Mesh(new THREE.CircleGeometry(0.02, 20), new THREE.MeshBasicMaterial({ color: 0xff2a1a, transparent: true, opacity: 0.9, depthWrite: false }));
  spot.rotation.x = -Math.PI / 2; scene.add(spot);
  const shadow = new THREE.Mesh(new THREE.CircleGeometry(0.07, 24), new THREE.MeshBasicMaterial({ color: 0, transparent: true, opacity: 0.35, depthWrite: false }));
  shadow.rotation.x = -Math.PI / 2; scene.add(shadow);
  // 目标点（任务机想去的位置）
  const ghost = new THREE.Mesh(new THREE.RingGeometry(0.05, 0.06, 32), new THREE.MeshBasicMaterial({ color: 0xd08a3c, side: THREE.DoubleSide, transparent: true, opacity: 0.8 }));
  ghost.rotation.x = -Math.PI / 2; scene.add(ghost);
  // 飞过的轨迹
  const TRAIL_MAX = 6000;
  const trailGeo = new THREE.BufferGeometry();
  trailGeo.setAttribute("position", new THREE.BufferAttribute(new Float32Array(TRAIL_MAX * 3), 3));
  const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xd08a3c, transparent: true, opacity: 0.9 }));   // 飞过的路线，投影在地面上
  trail.frustumCulled = false; scene.add(trail);
  // 标签包、小车
  const bag = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.025, 0.05), mat(0xf0b44c)); bag.visible = false; scene.add(bag);
  const car = new THREE.Group();
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.06, 0.14), mat(0x2b5fa8)); body.position.y = 0.05; car.add(body);
  [[0.07, 0.07], [0.07, -0.07], [-0.07, 0.07], [-0.07, -0.07]].forEach(([x, z]) => { const w = new THREE.Mesh(new THREE.CylinderGeometry(0.03, 0.03, 0.02, 14), mat(0x111111)); w.rotation.x = Math.PI / 2; w.position.set(x, 0.03, z); car.add(w); });
  const carLight = new THREE.Mesh(new THREE.SphereGeometry(0.015, 10, 10), new THREE.MeshBasicMaterial({ color: 0x333300 })); carLight.position.set(0, 0.095, 0); car.add(carLight);
  scene.add(car);

  // ---------- 相机 ----------
  let camMode = "field";
  const camPos = new THREE.Vector3(0, 3, 3.6);
  document.querySelectorAll("#cam [data-cam]").forEach((b) => b.addEventListener("click", () => {
    camMode = b.dataset.cam;
    document.querySelectorAll("#cam [data-cam]").forEach((x) => x.classList.toggle("on", x === b));
  }));
  function updateCamera(dt) {
    const p = drone.position;
    const w = view.clientWidth, h = view.clientHeight, side = w > 900 ? 372 : 0;
    const asp = (w - side) / h;
    // 让 4.4m 宽的场地刚好放进去（手机竖屏时相机拉远）
    const fit = (vfov, need) => need / Math.tan(Math.atan(asp * Math.tan((vfov * Math.PI) / 360)));
    if (camMode === "top") {
      camera.fov = 50;
      camera.position.set(0, Math.max(4.2, fit(50, 2.3), 1.75 / Math.tan((25 * Math.PI) / 180)), 0.001);
      camera.lookAt(0, 0, 0);
    } else if (camMode === "chase") {
      camera.fov = 65;
      const want = p.clone().add(new THREE.Vector3(0, 0.45, 0.75));
      camPos.lerp(want, 1 - Math.exp(-dt * 3));
      camera.position.copy(camPos);
      camera.lookAt(p);
    } else {
      camera.fov = 50;
      const dist = Math.max(4.6, fit(50, 2.5));
      const want = new THREE.Vector3(0.12, 0.6, 0.79).normalize().multiplyScalar(dist);
      camPos.lerp(want, 1 - Math.exp(-dt * 3));
      camera.position.copy(camPos);
      camera.lookAt(0.12 * p.x, 0, 0.12 * p.z + 0.15);
    }
    // 右边有面板时，把画面中心挪到面板左边的空白处
    if (w > 900) { camera.aspect = (w + 372) / h; camera.setViewOffset(w + 372, h, 372, 0, w, h); }
    else { camera.aspect = w / h; camera.clearViewOffset(); }
    camera.updateProjectionMatrix();
  }
  function resize() {
    const w = view.clientWidth, h = view.clientHeight;
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  const ro = new ResizeObserver(resize);
  ro.observe(view);

  // ---------- 仿真 ----------
  let sim, mission, speed = 1, paused = false;
  const report = new Map(store.get("score", []).map((r) => [r.k + r.what, r]));
  async function start() {
    try {
      const bytes = await (await fetch("fw.wasm")).arrayBuffer();
      sim = new DS.Sim(bytes, { onSerial: () => {}, onEvent: (e, v) => { if (e === "brownout") toast("ESP32 欠压复位！"); } });
      sim.P = P;
      sim.radio.loss = 0.01;
      mission = new N.Mission(sim, { seed: store.get("seed", 1), onEvent });
      window.mission = mission; window.droneSim = sim;   // 浏览器控制台里可以直接玩
      const fnd = store.get("found", null);
      if (fnd && fnd.seed === mission.seed) mission.found = fnd.f;
      Object.assign(mission.p, store.get("params", {}));
      await resetDrone();
    } catch (err) {
      $("bootMsg").textContent = "启动失败：" + err.message + "（浏览器需要支持 WebAssembly 和 WebGL）";
      return;
    }
    $("boot").remove();
    buildUi();
    fieldChanged();
    requestAnimationFrame(frame);
  }
  async function resetDrone() {
    sim.world.reset();
    mission.placeOnPad();
    sim.dead = false;
    await sim.boot();
    sim.playback = [];
    const keep = mission.found, car = mission.car;
    mission.resetRun();
    mission.found = keep; mission.car = null;
    lastTrail = -1;
  }
  function onEvent(e, v) {
    if (e === "log") appendLog(v);
    if (e === "found") { toast(`发现包裹 #${v.id} @ ${v.grid}`); saveFound(); drawGs(); renderGsList(); }
    if (e === "step") $("cStep").textContent = STEP_NAME[v.name] || v.name;
    if (e === "done" || e === "crash" || e === "bag" || e === "car") { updateScore(); if (e === "crash") toast("炸机！任务失败"); }
    if (e === "ctlerr") { $("ctlErr").textContent = "运行出错：" + v + "（已换回默认控制器）"; }
  }
  function saveFound() { store.set("found", { seed: mission.seed, f: mission.found }); }
  function fieldChanged() {
    drawField(); buildTags(); drawGs(); renderGsList(); fillDropIds();
    $("seed").value = mission.seed;
  }

  async function launch(code, pkg) {
    if (!sim) return;
    try { N.compileProgram(code, pkg); } catch (err) { toast("指令表有错：" + err.message); $("progErr").textContent = err.message; return; }
    await resetDrone();
    $("log").textContent = "";
    try { mission.start(code, pkg); }
    catch (err) { toast(err.message); return; }
    drawField();
    trailN = 0;
    toast("一键起飞！之后全程不能人为干预");
  }

  // ---------- 主循环 ----------
  let last = performance.now(), busy = false, spin = [0, 0, 0, 0], trailN = 0, lastTrail = -1, covN = 0, hudT = 0;
  async function frame(now) {
    requestAnimationFrame(frame);
    const dt = Math.min(0.05, (now - last) / 1000);
    last = now;
    if (busy) return;
    busy = true;
    if (!paused && !sim.dead) {
      let left = dt * speed;
      while (left > 0.0199) { await sim.run(0.02); mission.tick(0.02); left -= 0.02; }
      mission.leftover = (mission.leftover || 0) + left;
      if (mission.leftover >= 0.02) { mission.leftover -= 0.02; await sim.run(0.02); mission.tick(0.02); }
    }
    draw3d(dt);
    hudT += dt;
    if (hudT > 0.1) { hudT = 0; updateHud(); drawGs(); }
    busy = false;
  }
  function draw3d(dt) {
    const w = sim.world, q = w.q, m = mission;
    drone.position.set(w.pos[1], -w.pos[2], -w.pos[0]);
    drone.quaternion.set(q[2], -q[3], -q[1], q[0]);
    const h = -w.pos[2];
    shadow.position.set(w.pos[1], 0.004, -w.pos[0]);
    const s = 1 + h * 0.6; shadow.scale.set(s, s, s);
    props.forEach((pr, i) => {
      spin[i] += pr.dir * w.motor[i] * 60 * dt;
      pr.blade.rotation.y = spin[i];
      pr.blade.visible = w.motor[i] < 0.12;
      pr.disc.material.opacity = Math.min(0.45, w.motor[i] * 0.8);
    });
    // 激光
    if (m.laser) {
      const a = drone.position, b = W3(m.laser.x, m.laser.y, 0.5);
      const pa = beamGeo.attributes.position;
      pa.setXYZ(0, a.x, a.y - 0.01, a.z); pa.setXYZ(1, b.x, b.y, b.z); pa.needsUpdate = true;
      spot.position.copy(b); beam.visible = spot.visible = true;
    } else beam.visible = spot.visible = false;
    taskLed.material.color.setHex(m.led > 0 && Math.floor(m.led * 8) % 2 ? 0x4fb4ff : 0x113355);
    ghost.visible = !!(m.flying && m.tgt);
    if (ghost.visible) ghost.position.copy(W3(m.tgt.x, m.tgt.y, 0.6));
    // 轨迹
    if (m.trail.length !== lastTrail) {
      const arr = trailGeo.attributes.position.array, n = Math.min(m.trail.length, TRAIL_MAX);
      for (let i = trailN; i < n; i++) { const v = W3(m.trail[i][0], m.trail[i][1], 0.6); arr[i * 3] = v.x; arr[i * 3 + 1] = v.y; arr[i * 3 + 2] = v.z; }
      trailN = n; lastTrail = m.trail.length;
      trailGeo.setDrawRange(0, n);
      trailGeo.attributes.position.needsUpdate = true;
    }
    if (m.st && m.st.covered.size !== covN) { covN = m.st.covered.size; drawField(); }
    // 标签包
    if (m.bag) { bag.visible = true; bag.position.copy(W3(m.bag.x, m.bag.y, m.bag.z)); } else bag.visible = false;
    // 小车
    const c = m.car;
    if (c) { car.position.copy(W3(c.x, c.y, 0)); car.rotation.y = c.h; carLight.material.color.setHex(c.light ? 0xfff066 : 0x333300); }
    else { car.position.copy(W3(GARAGE.x, GARAGE.y, 0)); car.rotation.y = Math.PI / 2; carLight.material.color.setHex(0x333300); }
    // 主画面 + 下视相机小窗
    updateCamera(dt);
    renderer.setScissorTest(false);
    renderer.clear();
    renderer.setViewport(0, 0, view.clientWidth, view.clientHeight);
    renderer.render(scene, camera);
    const pc = $("pipCam").getBoundingClientRect(), H = view.clientHeight;
    if (pc.width > 0 && pc.bottom > 0) {
      const y = H - pc.bottom;
      renderer.setScissorTest(true);
      renderer.setScissor(pc.left, y, pc.width, pc.height);
      renderer.setViewport(pc.left, y, pc.width, pc.height);
      const bv = beam.visible; beam.visible = false;
      renderer.clear();
      renderer.render(scene, fpv);
      beam.visible = bv;
      renderer.setScissorTest(false);
    }
  }
  // ---------- 真识别：把机载相机画面渲染成 320×240，跑 vision.js 的 AprilTag / 色块 / 直线 ----------
  const VW = 320, VH = 240, VF = VH / 2 / Math.tan((24 * Math.PI) / 180);
  const vrt = new THREE.WebGLRenderTarget(VW, VH), vbuf = new Uint8Array(VW * VH * 4);
  const ovl = document.createElement("canvas");
  ovl.style.cssText = "position:absolute;inset:0;width:100%;height:100%;pointer-events:none";
  $("pipCam").appendChild(ovl);
  let visLast = null, visSeed = 0;
  function visionGrab() {
    const w = sim.world, q = w.q;
    drone.position.set(w.pos[1], -w.pos[2], -w.pos[0]);
    drone.quaternion.set(q[2], -q[3], -q[1], q[0]);
    drone.updateMatrixWorld(true);
    const hide = [beam, spot, ghost, trail, shadow], was = hide.map((o) => o.visible);
    hide.forEach((o) => (o.visible = false));
    renderer.setRenderTarget(vrt); renderer.setScissorTest(false); renderer.clear();
    renderer.render(scene, fpv);
    renderer.readRenderTargetPixels(vrt, 0, 0, VW, VH, vbuf);
    renderer.setRenderTarget(null);
    hide.forEach((o, i) => (o.visible = was[i]));
    const t0 = performance.now(), rgb = new Float32Array(VW * VH * 3);
    for (let y = 0; y < VH; y++) { const s = (VH - 1 - y) * VW * 4, d = y * VW * 3; for (let x = 0; x < VW; x++) { rgb[d + x * 3] = vbuf[s + x * 4]; rgb[d + x * 3 + 1] = vbuf[s + x * 4 + 1]; rgb[d + x * 3 + 2] = vbuf[s + x * 4 + 2]; } }
    const img = VIS.degrade({ w: VW, h: VH, rgb }, 'fast', 3, (visSeed = (visSeed + 1) % 997));   // 真相机的镜头模糊 + 噪声（和视觉课的画面同一个模型）
    const tags = VIS.findTags(img).tags;
    // 起降区：红色、近似方形，而且大小要和 TOF 高度对得上（40 cm 见方，贴着画面边的可以只露出一部分）
    const zc = Math.max(10, mission.est.z || 100), side = 40 * VF / zc, area = side * side;
    const pad = VIS.findBlobs(img, [0, 100, 25, 127, 5, 127], { pix: 120, close: true, merge: true, margin: 3 }).list.filter((b) => {
      const edge = b.x <= 1 || b.y <= 1 || b.x + b.w >= VW - 1 || b.y + b.h >= VH - 1;
      return b.n < 1.6 * area && (edge ? b.n > 0.08 * Math.min(area, VW * VH) : b.elong < 2.5 && b.n > 0.4 * area);
    }).sort((a, b) => b.n - a.n)[0] || null;
    const dark = VIS.labMask(img, [0, 22, -128, 127, -128, 127]), bl = VIS.blobs(dark, VW, VH, 60);
    const lines = [];
    bl.list.forEach((b) => {
      if (b.elong < 8) return;
      const m = new Uint8Array(dark.length); for (let i = 0; i < m.length; i++) m[i] = bl.labels[i] === b.id ? 1 : 0;
      const L = VIS.regression(m, VW, VH);
      if (L && L.spread < 4 && L.len > 60) lines.push(L);
    });
    const uw = (px, py) => ({ u: (px - VW / 2) / VF, w: -(py - VH / 2) / VF });
    visLast = { tags, pad, lines, ms: performance.now() - t0, img };
    drawOverlay();
    return {
      tags: tags.map((t) => Object.assign({ id: t.id }, uw(t.cx, t.cy))),
      pad: pad ? uw(pad.cx, pad.cy) : null,
      lines: lines.map((L) => ({ a: uw(L.cx - L.dx * 40, L.cy - L.dy * 40), b: uw(L.cx + L.dx * 40, L.cy + L.dy * 40) })),
    };
  }
  N.Mission.prototype.visionHook = visionGrab;
  window.visionLast = () => visLast;   // 控制台里看最近一帧的画面和识别结果
  function drawOverlay() {
    const r = ovl.getBoundingClientRect(), d = Math.min(2, devicePixelRatio || 1);
    if (ovl.width !== Math.round(r.width * d)) { ovl.width = Math.round(r.width * d); ovl.height = Math.round(r.height * d); }
    const g = ovl.getContext("2d"), s = ovl.width / VW;
    g.clearRect(0, 0, ovl.width, ovl.height);
    if (!visLast || !mission.p.realVision) return;
    g.lineWidth = 2 * d; g.font = `600 ${11 * d}px sans-serif`;
    visLast.lines.forEach((L) => { g.strokeStyle = "#21c7ff"; g.beginPath(); g.moveTo((L.cx - L.dx * L.len / 2) * s, (L.cy - L.dy * L.len / 2) * s); g.lineTo((L.cx + L.dx * L.len / 2) * s, (L.cy + L.dy * L.len / 2) * s); g.stroke(); });
    const p = visLast.pad;
    if (p) { g.strokeStyle = "#ffd400"; g.strokeRect(p.x * s, p.y * s, p.w * s, p.h * s); }
    visLast.tags.forEach((t) => {
      g.strokeStyle = "#36e07a"; g.beginPath(); t.corners.forEach((c, i) => (i ? g.lineTo(c[0] * s, c[1] * s) : g.moveTo(c[0] * s, c[1] * s))); g.closePath(); g.stroke();
      g.fillStyle = "rgba(10,110,50,.9)"; const tx = "ID " + t.id, tw = g.measureText(tx).width;
      g.fillRect(t.cx * s + 6 * d, t.cy * s - 14 * d, tw + 8 * d, 16 * d); g.fillStyle = "#fff"; g.fillText(tx, t.cx * s + 10 * d, t.cy * s - 2 * d);
    });
    g.fillStyle = "rgba(0,0,0,.55)"; const lab = `真识别 ${visLast.ms.toFixed(0)} ms`; g.fillRect(ovl.width - g.measureText(lab).width - 12 * d, ovl.height - 18 * d, g.measureText(lab).width + 12 * d, 18 * d);
    g.fillStyle = "#bfe8cf"; g.fillText(lab, ovl.width - g.measureText(lab).width - 6 * d, ovl.height - 5 * d);
  }
  function updateHud() {
    const m = mission, w = sim.world, st = sim.fwState(), tr = m.truth();
    const el = $("cState");
    el.textContent = "飞控 " + (STATE[st] || "?");
    el.className = "chip " + (st === 1 ? "ok" : st === 3 ? "bad" : "");
    $("cStep").className = "chip " + (m.running ? "run" : "");
    if (!m.running) $("cStep").textContent = m.st && m.st.crashed ? "炸机" : "待命";
    const tt = m.st && m.st.tStart != null ? (m.st.tEnd != null ? m.st.tEnd : m.t) - m.st.tStart : 0;
    $("cTime").textContent = tt.toFixed(1) + " s";
    $("cTime").className = "chip num " + (tt > 240 ? "bad" : "");
    $("cAlt").textContent = `高度 ${tr.z.toFixed(0)} cm`;
    $("cBat").textContent = `电池 ${w.vload.toFixed(2)} V`;
    $("cLed").className = "chip " + (m.led > 0 ? "run" : "");
    $("cLed").textContent = m.led > 0 ? "任务灯 闪：发现包裹" : "任务灯";
    const e = m.est;
    $("kErr").textContent = m.flying ? Math.hypot(tr.x - e.x, tr.y - e.y).toFixed(1) + " cm" : "—";
    $("kPos").textContent = `(${e.x.toFixed(0)},${e.y.toFixed(0)}) / (${tr.x.toFixed(0)},${tr.y.toFixed(0)})`;
    const seen = m.view ? m.view.seen.map((s) => "#" + s.id) : [];
    if (m.view && m.view.pad) seen.push("起降区");
    if (m.view && m.view.lines && m.view.lines.length) seen.push("标志线");
    $("kSeen").textContent = seen.length ? [...new Set(seen)].join(" ") : "—";
    if (m.running || (m.car && !m.car.done)) updateScore(true);
  }

  // ---------- 地面站地图 ----------
  const map = $("map"), mg = map.getContext("2d");
  let nfPick = null;
  function mapGeom() {
    const Wp = map.clientWidth, Hp = map.clientHeight, pad = 22;
    const k = Math.min((Wp - pad - 6) / FW, (Hp - pad - 20) / (FH + 60));
    return { k, ox: pad, oy: 8, Wp, Hp };
  }
  function drawGs() {
    if (!mission || !$("pGs").classList.contains("show")) return;
    const dpr = Math.min(devicePixelRatio, 2);
    map.width = map.clientWidth * dpr; map.height = map.clientHeight * dpr;
    const g = mg; g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const { k, ox, oy } = mapGeom(), m = mission;
    const X = (x) => ox + x * k, Y = (y) => oy + (FH - y) * k;
    g.clearRect(0, 0, map.clientWidth, map.clientHeight);
    for (let i = 1; i <= NX; i++) for (let j = 1; j <= NY; j++) {
      const kk = N.key(i, j);
      g.fillStyle = m.nofly.has(kk) ? "#6b7570" : m.st && m.st.covered.has(kk) ? "#2e6b4c" : "#12261e";
      if (nfPick && nfPick[0] === i && nfPick[1] === j) g.fillStyle = "#8a6a3a";
      g.fillRect(X((i - 1) * CELL) + 1, Y(j * CELL) + 1, CELL * k - 2, CELL * k - 2);
    }
    g.fillStyle = "#c8352b"; g.fillRect(X(PAD.x - 20), Y(PAD.y + 20), 40 * k, 40 * k);
    g.fillStyle = "#e6efe9"; g.fillRect(X(0), Y(FH) - 1, FW * k, 2); g.fillRect(X(FW) - 1, Y(FH), 2, FH * k);
    g.fillStyle = "#9fb3a8"; g.font = "11px sans-serif"; g.textAlign = "center"; g.textBaseline = "top";
    for (let i = 1; i <= NX; i++) g.fillText("A" + i, X((i - 0.5) * CELL), Y(0) + 3);
    g.textAlign = "right"; g.textBaseline = "middle";
    for (let j = 1; j <= NY; j++) g.fillText("B" + j, ox - 3, Y((j - 0.5) * CELL));
    // 车库
    g.strokeStyle = "#5b8fd8"; g.lineWidth = 1.5; g.strokeRect(X(GARAGE.x - 20), Y(GARAGE.y + 17), 40 * k, 34 * k);
    // 航线
    if (m.route) {
      g.strokeStyle = "rgba(208,138,60,.85)"; g.lineWidth = 2; g.beginPath();
      m.route.forEach((c, i) => { const p = N.center(...c); i ? g.lineTo(X(p.x), Y(p.y)) : g.moveTo(X(p.x), Y(p.y)); });
      g.stroke();
    }
    const truth = $("showTruth").checked;
    // 包裹真实位置
    if (truth) m.packages.forEach((pk) => { g.setLineDash([3, 3]); g.strokeStyle = "#9fb3a8"; g.lineWidth = 1; g.strokeRect(X(pk.x - 7.5), Y(pk.y + 7.5), 15 * k, 15 * k); g.setLineDash([]); });
    // 已上报的包裹
    Object.values(m.found).forEach((f) => {
      g.fillStyle = "#f3f1e8"; g.fillRect(X(f.x - 7.5), Y(f.y + 7.5), 15 * k, 15 * k);
      g.fillStyle = "#0b1612"; g.font = "bold 11px sans-serif"; g.textAlign = "center"; g.textBaseline = "middle"; g.fillText(f.id, X(f.x), Y(f.y) + 0.5);
    });
    // 标签包落点
    if (m.bag && m.bag.done) { g.fillStyle = "#f0b44c"; g.beginPath(); g.arc(X(m.bag.x), Y(m.bag.y), 4, 0, 7); g.fill(); }
    // 估计轨迹
    if (m.estTrail.length > 1) {
      g.strokeStyle = "rgba(240,180,76,.5)"; g.lineWidth = 1; g.beginPath();
      m.estTrail.forEach((p, i) => (i ? g.lineTo(X(p[0]), Y(p[1])) : g.moveTo(X(p[0]), Y(p[1]))));
      g.stroke();
    }
    // 小车
    const c = m.car;
    if (c) { g.fillStyle = c.light ? "#fff066" : "#5b8fd8"; g.beginPath(); g.arc(X(c.x), Y(c.y), 5, 0, 7); g.fill(); }
    // 飞机：估计位置（实心）、真实位置（空心）
    const tr = m.truth();
    g.fillStyle = "#d08a3c"; g.beginPath(); g.arc(X(m.est.x), Y(m.est.y), 5, 0, 7); g.fill();
    if (truth) { g.strokeStyle = "#fff"; g.lineWidth = 1.5; g.beginPath(); g.arc(X(tr.x), Y(tr.y), 7, 0, 7); g.stroke(); }
    if (m.laser) { g.fillStyle = "#ff3b2f"; g.beginPath(); g.arc(X(m.laser.x), Y(m.laser.y), 2.5, 0, 7); g.fill(); }
  }
  map.addEventListener("click", (ev) => {
    if ($("nfHint").hidden) return;
    const r = map.getBoundingClientRect(), { k, ox, oy } = mapGeom();
    const x = (ev.clientX - r.left - ox) / k, y = FH - (ev.clientY - r.top - oy) / k;
    const c = N.cellOf(x, y);
    if (!c) return;
    if (!nfPick) { nfPick = c; drawGs(); return; }
    if (Math.abs(nfPick[0] - c[0]) + Math.abs(nfPick[1] - c[1]) !== 1) { nfPick = c; drawGs(); toast("要两个相邻方格"); return; }
    if ([nfPick, c].some(([i, j]) => (i === 1 && j === 1) || (i === NX && j === 1))) { nfPick = null; drawGs(); toast("起降格和车库入口 A8B1 不能设禁飞"); return; }
    if (!mission.setNofly([nfPick, c])) toast("这样设会把场地隔断，换两个格");
    else { toast(`禁飞区：${N.gname(...nfPick)} ${N.gname(...c)}（包裹重新摆放）`); store.set("found", null); }
    nfPick = null; $("nfHint").hidden = true;
    resetDrone().then(fieldChanged);
  });
  function renderGsList() {
    const f = Object.values(mission.found).sort((a, b) => a.t - b.t);
    $("gsList").innerHTML = f.length ? f.map((x) => `<tr><td>#${esc(x.id)}</td><td>${esc(x.grid)}</td><td class="num">${x.x.toFixed(0)}, ${x.y.toFixed(0)}</td><td class="r num">${x.t.toFixed(1)} s</td></tr>`).join("") : `<tr><td colspan="4">还没有。跑一次基本要求。</td></tr>`;
    fillDropIds();
  }
  function fillDropIds() {
    const sel = $("dropId"), cur = sel.value;
    const known = new Set(Object.keys(mission.found).map(Number));
    sel.innerHTML = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9].map((i) => `<option value="${i}">#${i}${known.has(i) ? "（已知）" : ""}</option>`).join("");
    const first = mission.packages[0].id;
    sel.value = cur !== "" && cur != null ? cur : String(first);
  }

  // ---------- 成绩 ----------
  function updateScore(live) {
    mission.report().forEach((r) => report.set(r.k + r.what, Object.assign(r, { live: !!live && mission.running })));
    const rows = [...report.values()].sort((a, b) => a.k.localeCompare(b.k, "zh"));
    $("score").innerHTML = rows.length ? rows.map((r) => `<tr><td>${esc(r.k)}</td><td>${esc(r.what)}</td><td class="r ${r.ok ? "pass" : "fail"}">${r.ok ? "✓" : "✗"} ${esc(r.val)}</td></tr>`).join("") : `<tr><td colspan="3">跑一次就有。</td></tr>`;
    if (!live) store.set("score", rows);
  }

  // ---------- 日志 ----------
  function appendLog(line) {
    const el = $("log");
    el.textContent += line + "\n";
    if (el.textContent.length > 20000) el.textContent = el.textContent.slice(-15000);
    el.scrollTop = el.scrollHeight;
  }

  // ---------- 面板 ----------
  const PARAMS = [
    ["parA", "cruise", "巡航速度", 15, 90, 1, "cm/s"], ["parA", "vMax", "速度上限", 30, 120, 1, "cm/s"], ["parA", "posKp", "位置环 P", 0.2, 3, 0.05, ""],
    ["parA", "velKp", "速度环 P", 0.5, 6, 0.1, ""], ["parA", "velKi", "速度环 I", 0, 2, 0.05, ""], ["parA", "maxTilt", "最大倾角", 4, 25, 1, "°"],
    ["parB", "altKp", "高度 P", 0.001, 0.015, 0.0005, ""], ["parB", "altKd", "高度 D", 0, 0.008, 0.0005, ""], ["parB", "altKi", "高度 I", 0, 0.01, 0.0005, ""],
    ["parC", "flowNoise", "光流噪声", 0, 8, 0.5, "cm/s"], ["parC", "flowDrift", "光流漂移", 0, 1.5, 0.05, ""], ["parC", "misdetect", "读错码概率", 0, 0.3, 0.01, ""], ["parC", "camFps", "相机帧率", 5, 30, 1, "fps"],
  ];
  function buildUi() {
    document.querySelectorAll("#tabs button").forEach((b) => b.addEventListener("click", () => {
      document.querySelectorAll("#tabs button").forEach((x) => x.classList.toggle("on", x === b));
      document.querySelectorAll(".pane").forEach((p) => p.classList.toggle("show", p.id === b.dataset.p));
      drawGs();
    }));
    $("panelBtn").addEventListener("click", () => $("panel").classList.toggle("open"));
    document.querySelectorAll("#speed [data-sp]").forEach((b) => b.addEventListener("click", () => {
      speed = +b.dataset.sp;
      document.querySelectorAll("#speed [data-sp]").forEach((x) => x.classList.toggle("on", x === b));
    }));
    $("pause").onclick = () => { paused = !paused; $("pause").classList.toggle("on", paused); $("pause").textContent = paused ? "继续" : "暂停"; };
    // 开始按钮
    $("goBasic").onclick = () => launch(N.PROGRAMS.basic.code);
    $("goDrop").onclick = () => launch(N.PROGRAMS.drop.code, +$("dropId").value);
    $("goAct").onclick = () => launch(N.PROGRAMS[$("actSel").value].code);
    $("goCustom").onclick = () => launch($("progEd").value, +$("dropId").value);
    $("goStop").onclick = () => { if (mission.running) mission.abort("手动停止"); };
    // 场地
    $("newField").onclick = async () => { const s = 1 + Math.floor(Math.random() * 99999); mission.newField(s); store.set("seed", s); store.set("found", null); await resetDrone(); fieldChanged(); toast(`场地号 ${s}：禁飞区 ${[...mission.nofly].map((k) => N.gname(...k.split(",").map(Number))).join(" ")}`); };
    $("seed").addEventListener("change", async () => { const s = Math.max(1, Math.min(99999, Math.round(+$("seed").value) || 1)); mission.newField(s); store.set("seed", s); store.set("found", null); await resetDrone(); fieldChanged(); });
    // 地面站
    $("planBtn").onclick = () => { const r = mission.planRoute(); drawGs(); toast(r ? `航线 ${r.length} 步，覆盖 ${NX * NY - mission.nofly.size} 格` : "规划失败"); };
    $("setNf").onclick = () => { $("nfHint").hidden = false; nfPick = null; };
    $("showTruth").onchange = drawGs;
    $("clearFound").onclick = () => { mission.found = {}; saveFound(); renderGsList(); drawGs(); };
    // 代码
    $("progSel").innerHTML = Object.entries(N.PROGRAMS).map(([k, v]) => `<option value="${k}">${esc(v.name)}</option>`).join("");
    $("progEd").value = store.get("prog", N.PROGRAMS.basic.code);
    $("progLoad").onclick = () => { $("progEd").value = N.PROGRAMS[$("progSel").value].code; store.set("prog", $("progEd").value); $("progErr").textContent = ""; };
    $("progEd").addEventListener("input", () => {
      store.set("prog", $("progEd").value);
      try { N.compileProgram($("progEd").value, 0); $("progErr").textContent = ""; } catch (err) { $("progErr").textContent = err.message; }
    });
    $("cmdList").innerHTML = Object.values(N.CMDS).map((c) => `<li><code>${esc(c.split("：")[0])}</code>：${esc(c.split("：").slice(1).join("："))}</li>`).join("");
    const savedCtl = store.get("ctl", null);
    $("ctlEd").value = savedCtl || N.DEFAULT_CONTROL;
    const applyCtl = (quiet) => {
      try { mission.control = N.compileControl($("ctlEd").value); mission.controlCode = $("ctlEd").value; $("ctlErr").textContent = ""; store.set("ctl", $("ctlEd").value); if (!quiet) toast("控制器已更新"); }
      catch (err) { $("ctlErr").textContent = "编译出错：" + err.message; }
    };
    if (savedCtl) applyCtl(true);
    $("ctlApply").onclick = () => applyCtl(false);
    $("ctlReset").onclick = () => { $("ctlEd").value = N.DEFAULT_CONTROL; applyCtl(false); };
    [$("ctlEd"), $("progEd")].forEach((ta) => ta.addEventListener("keydown", (e) => {
      if (e.key === "Tab") { e.preventDefault(); const s = ta.selectionStart; ta.setRangeText("  ", s, ta.selectionEnd, "end"); }
    }));
    // 参数
    const fmt = (v, st) => (st < 0.01 ? v.toFixed(4) : st < 0.1 ? v.toFixed(2) : st < 1 ? v.toFixed(1) : String(v));
    PARAMS.forEach(([box, k, name, min, max, st, unit]) => {
      $(box).insertAdjacentHTML("beforeend", `<div class="sl"><span>${name}</span><input type="range" id="p_${k}" min="${min}" max="${max}" step="${st}" value="${mission.p[k]}"><output id="o_${k}">${fmt(+mission.p[k], st)} ${unit}</output></div>`);
      $("p_" + k).addEventListener("input", (e) => { mission.p[k] = +e.target.value; $("o_" + k).textContent = fmt(mission.p[k], st) + " " + unit; saveParams(); });
    });
    $("parC").insertAdjacentHTML("beforeend", `<div class="sl"><span>阵风</span><input type="range" id="p_wind" min="0" max="1" step="0.05" value="0"><output id="o_wind">无</output></div>`);
    $("p_wind").addEventListener("input", (e) => { sim.world.fault.wind = +e.target.value; $("o_wind").textContent = +e.target.value ? Math.round(e.target.value * 100) + "%" : "无"; });
    $("lineFix").checked = mission.p.lineFix; $("padAlign").checked = mission.p.padAlign; $("realVision").checked = mission.p.realVision;
    $("realVision").onchange = (e) => { mission.p.realVision = e.target.checked; saveParams(); drawOverlay(); };
    $("lineFix").onchange = (e) => { mission.p.lineFix = e.target.checked; saveParams(); };
    $("padAlign").onchange = (e) => { mission.p.padAlign = e.target.checked; saveParams(); };
    $("parReset").onclick = () => {
      Object.assign(mission.p, N.DEFAULT_PARAMS);
      PARAMS.forEach(([, k, , , , st, unit]) => { $("p_" + k).value = mission.p[k]; $("o_" + k).textContent = fmt(mission.p[k], st) + " " + unit; });
      $("lineFix").checked = true; $("padAlign").checked = true; $("realVision").checked = true; saveParams(); drawOverlay();
    };
    $("scoreClear").onclick = () => { report.clear(); store.set("score", []); updateScore(); };
    updateScore();
    new ResizeObserver(drawGs).observe(map);
  }
  function saveParams() { store.set("params", mission.p); }

  resize();
  start();
}
