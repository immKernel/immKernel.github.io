// mission.js —— 电赛模拟赛题的“任务机 + 传感器 + 场地 + 评分”
//
// 分工和解题方案（docs/13 第六节）一样：
//   飞控 = fw.wasm（firmware/drone_fc 原样编译，只管姿态）
//   任务机 = 这个文件里的 Mission：读光流/TOF/下视相机 → 状态机 → 位置环/速度环/高度环 → 期望角度+油门
//            → 打包成和遥控器一样格式的包（protocol.h 的 RcPacket）发给飞控
//   地面站 = 网页右侧的方格地图（规划航线、显示包裹）
//
// 坐标：场地左下角为原点，x 向右（A1→A8），y 向上（B1→B6），单位 cm；z 是离地高度 cm。
// 物理世界（sim.js）是 NED 米：北 = y 方向，东 = x 方向。
(function (root) {
  "use strict";
  const CELL = 50, NX = 8, NY = 6, FW = NX * CELL, FH = NY * CELL;
  const PAD = { x: 25, y: 25 };              // 红色起降区中心（A1B1）
  const GARAGE = { x: 375, y: -45 };         // 小车车库：A8 下方场地外
  const G = 981;                             // cm/s²
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const gname = (i, j) => `A${i}B${j}`;
  const key = (i, j) => i + "," + j;
  const center = (i, j) => ({ x: (i - 0.5) * CELL, y: (j - 0.5) * CELL });
  function cellOf(x, y) {
    if (x < 0 || y < 0 || x >= FW || y >= FH) return null;
    return [Math.floor(x / CELL) + 1, Math.floor(y / CELL) + 1];
  }
  function parseGrid(s) {
    const m = /^A([1-8])B([1-6])$/i.exec(String(s).trim());
    return m ? [+m[1], +m[2]] : null;
  }
  function rngOf(seed) {   // mulberry32：同一个种子 → 同一个场地，方便复现
    let a = seed >>> 0;
    return () => { a = (a + 0x6d2b79f5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1); t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
  }
  function gauss(r) { let u = 0; while (!u) u = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * r()); }

  // ---------- 地面站：航线规划（和 docs/13 里的 Python 一样：蛇形顺序 + BFS 绕开禁飞格）----------
  function bfs(a, b, nofly) {
    const prev = new Map([[key(...a), null]]), q = [a];
    while (q.length) {
      const c = q.shift();
      if (c[0] === b[0] && c[1] === b[1]) break;
      for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) {
        const n = [c[0] + dx, c[1] + dy];
        if (n[0] >= 1 && n[0] <= NX && n[1] >= 1 && n[1] <= NY && !nofly.has(key(...n)) && !prev.has(key(...n))) { prev.set(key(...n), c); q.push(n); }
      }
    }
    if (!prev.has(key(...b))) return null;
    const path = [];
    for (let c = b; c[0] !== a[0] || c[1] !== a[1]; c = prev.get(key(...c))) path.push(c);
    return path.reverse();
  }
  function plan(nofly, start = [1, 1]) {
    const order = [];
    for (let j = 1; j <= NY; j++) for (let k = 1; k <= NX; k++) { const i = j % 2 ? k : NX + 1 - k; if (!nofly.has(key(i, j))) order.push([i, j]); }
    const route = [start];
    for (const nx of order) {
      const last = route[route.length - 1];
      if (last[0] === nx[0] && last[1] === nx[1]) continue;
      const p = bfs(last, nx, nofly);
      if (!p) return null;
      route.push(...p);
    }
    return route;
  }
  function drawNofly(r) {
    for (;;) {
      const i = 1 + Math.floor(r() * NX), j = 1 + Math.floor(r() * NY), h = r() < 0.5;
      const b = h ? [i + 1, j] : [i, j + 1];
      if (b[0] > NX || b[1] > NY) continue;
      const cells = [[i, j], b];
      if (cells.some(([x, y]) => (x === 1 && y === 1) || (x === NX && y === 1))) continue;   // 起降格、车库入口不抽
      const s = new Set(cells.map((c) => key(...c)));
      if (plan(s)) return s;
    }
  }
  function placePackages(nofly, r, n = 3) {
    const ids = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9].sort(() => r() - 0.5).slice(0, n);
    const out = [];
    while (out.length < n) {
      const x = 12 + r() * (FW - 24), y = 12 + r() * (FH - 24), c = cellOf(x, y);
      if (nofly.has(key(...c)) || (c[0] === 1 && c[1] === 1)) continue;
      if (out.some((p) => Math.hypot(p.x - x, p.y - y) < 70)) continue;
      out.push({ id: ids[out.length], x, y, rot: r() * Math.PI * 2 });
    }
    return out;
  }

  // ---------- 默认代码（网页“代码”页可以改）----------
  const DEFAULT_CONTROL = `// 位置控制器：任务机每 20ms（50Hz）调用一次
// s 状态估计（光流积分 + TOF）：x y z（cm）、vx vy vz（cm/s）、yaw（弧度，机头朝向）、hover（悬停油门前馈，已做电池电压补偿）
// t 目标：x y z（cm）、vx vy（前馈速度 cm/s）、ax ay（前馈加速度 cm/s²，画圆时是向心加速度）
// p 参数（“参数”页的滑块）   m 你自己的记忆（积分器等），每次起飞清零   dt = 0.02
// 返回 { roll, pitch（度，±30 以内，飞控自稳模式的角度）, thr（油门 0~1） }
function control(s, t, p, m, dt) {
  // ① 位置环 P：位置误差 → 期望速度
  let vx = t.vx + p.posKp * (t.x - s.x);
  let vy = t.vy + p.posKp * (t.y - s.y);
  const v = Math.hypot(vx, vy);
  if (v > p.vMax) { vx *= p.vMax / v; vy *= p.vMax / v; }

  // ② 速度环 PI：速度误差 → 期望加速度（cm/s²）
  const ex = vx - s.vx, ey = vy - s.vy;
  m.ix = clamp((m.ix || 0) + ex * dt, -40, 40);
  m.iy = clamp((m.iy || 0) + ey * dt, -40, 40);
  const ax = (t.ax || 0) + p.velKp * ex + p.velKi * m.ix;
  const ay = (t.ay || 0) + p.velKp * ey + p.velKi * m.iy;

  // ③ 加速度 → 倾角（a = g·tanθ），再按机头朝向从场地坐标转到机体坐标
  //    场地 y 是“北”，x 是“东”；yaw=0 时机头朝 +y
  const fwd = ay * Math.cos(s.yaw) + ax * Math.sin(s.yaw);
  const right = -ay * Math.sin(s.yaw) + ax * Math.cos(s.yaw);
  const lim = p.maxTilt;
  const pitch = clamp(-Math.atan2(fwd, 981) * 57.3, -lim, lim);   // 低头往前飞，所以取负
  const roll = clamp(Math.atan2(right, 981) * 57.3, -lim, lim);

  // ④ 高度环 PID + 悬停油门前馈
  const ez = t.z - s.z;
  m.iz = clamp((m.iz || 0) + ez * dt, -60, 60);
  const thr = s.hover + p.altKp * ez - p.altKd * s.vz + p.altKi * m.iz;
  return { roll, pitch, thr: clamp(thr, 0, 0.95) };
}`;

  const PROGRAMS = {
    basic: { name: "基本要求：巡查 + 识别 + 返航", code: `// 指令表：从上往下执行（和 docs/13 第 10 节“现场只改表”一样）
[
  ["takeoff", 100],   // 一键起飞到 100cm
  ["route"],          // 沿地面站规划的航线巡查；下视相机一路找包裹
  ["home"],           // 沿方格（绕开禁飞区）回到起降区上空
  ["land"],           // 看到红色起降区就对准，慢慢降落
]` },
    drop: { name: "发挥 (1)(2)：投放 + 派小车", code: `// 地面站输入的包裹编号会替换下面的 PKG
// 编号已知（基本要求巡查过）就直接飞过去；不知道就边巡查边找
[
  ["takeoff", 100],
  ["drop", PKG],      // 飞到包裹上空 → 降到 50cm → 视觉对准 → 悬停 3s → 投放 → 升回 100cm
  ["car", PKG],       // 把包裹坐标发给地面小车（小车自己开，飞机同时返航）
  ["home"],
  ["land"],
]` },
    circle: { name: "发挥 (3)：绕 A4B3 画圆", code: `[
  ["takeoff", 100],
  ["grid", "A4B3"],   // 飞到 A4B3 中心
  ["circle", 50, 1],  // 以当前点为圆心，半径 50cm，画 1 圈
  ["home"],
  ["land"],
]` },
    square: { name: "发挥 (3)：飞正方形", code: `[
  ["takeoff", 100],
  ["grid", "A3B2"],
  ["square", 150],    // 从当前点出发，边长 150cm，逆时针一圈
  ["home"],
  ["land"],
]` },
    visit: { name: "发挥 (3)：按序访问 3 个方格", code: `[
  ["takeoff", 100],
  ["visit", ["A6B5", "A2B4", "A7B2"], 1],   // 依次到达，每格悬停 1s（路径自动绕开禁飞区）
  ["home"],
  ["land"],
]` },
  };
  const CMDS = {
    takeoff: "takeoff 高度cm：一键起飞（解锁 → 爬升）",
    route: "route：沿地面站规划的覆盖航线飞，激光扫过每个非禁飞格",
    home: "home：沿方格绕开禁飞区回到起降区上空",
    land: "land：视觉对准起降区，降落、上锁",
    goto: "goto x y：直线飞到坐标（cm）",
    grid: "grid \"A4B3\"：飞到方格中心（绕开禁飞区）",
    alt: "alt 高度cm：改高度",
    hover: "hover 秒：原地悬停",
    circle: "circle 半径cm 圈数：以当前点为圆心画圆",
    square: "square 边长cm：从当前点出发飞正方形",
    visit: "visit [\"A2B3\", …] 秒：按序访问方格，每格悬停",
    drop: "drop 编号：飞往包裹，降到 50cm 对准，悬停 3s 投放",
    car: "car 编号：把包裹坐标发给地面小车",
  };
  const DEFAULT_PARAMS = {
    cruise: 45, vMax: 70, posKp: 1.3, velKp: 2.4, velKi: 0.6, maxTilt: 14,
    altKp: 0.006, altKd: 0.0035, altKi: 0.003,
    flowNoise: 2, flowDrift: 0.15, lineFix: true, padAlign: true, misdetect: 0.03, camFps: 15, realVision: true,
  };

  function compileControl(code) {
    const f = new Function("clamp", '"use strict";\n' + code + "\nreturn control;")(clamp);
    if (typeof f !== "function") throw new Error("代码里要有 function control(s, t, p, m, dt)");
    return f;
  }
  function compileProgram(code, pkg) {
    const src = code.replace(/\bPKG\b/g, String(pkg == null ? 0 : pkg));
    const prog = new Function('"use strict";\nreturn (' + src + "\n);")();
    if (!Array.isArray(prog)) throw new Error("指令表要是一个数组 [ … ]");
    prog.forEach((s, i) => {
      if (!Array.isArray(s) || !CMDS[s[0]]) throw new Error(`第 ${i + 1} 条指令看不懂：${JSON.stringify(s)}。可用：${Object.keys(CMDS).join("、")}`);
    });
    return prog.map((s) => s.slice());
  }

  // ---------------------------------------------------------------------------
  class Mission {
    constructor(sim, opts = {}) {
      this.sim = sim;
      this.p = Object.assign({}, DEFAULT_PARAMS);
      this.controlCode = DEFAULT_CONTROL;
      this.control = compileControl(DEFAULT_CONTROL);
      this.onEvent = opts.onEvent || (() => {});
      this.cmd = { arm: false, roll: 0, pitch: 0, yaw: 0, thr: 0 };
      this.rng = Math.random;
      this.lines = [];
      // 任务机取代遥控器：同样 14 字节的 RcPacket，只是不经过摇杆死区和 expo
      const me = this, R = sim.remote;
      R.packet = function (pad, tMs) {
        const c = me.cmd;
        this.armed = c.arm;
        const b = new Uint8Array(14), v = new DataView(b.buffer);
        v.setUint16(0, 0x2e5a, true);
        v.setUint16(2, this.seq++ & 0xffff, true);
        v.setInt16(4, Math.round(clamp(c.roll / 30, -1, 1) * 1000), true);
        v.setInt16(6, Math.round(clamp(c.pitch / 30, -1, 1) * 1000), true);
        v.setInt16(8, Math.round(clamp(c.yaw, -1, 1) * 1000), true);
        v.setUint16(10, Math.round(clamp(c.thr, 0, 1) * 1000), true);
        b[12] = c.arm ? 1 : 0;
        let k = 0;
        for (let i = 0; i < 13; i++) k ^= b[i];
        b[13] = k;
        return b;
      };
      this.newField(opts.seed || 1);
    }

    // ---------- 场地 ----------
    newField(seed) {
      this.seed = seed;
      const r = rngOf(seed);
      this.nofly = drawNofly(r);
      this.packages = placePackages(this.nofly, r);
      this.route = null;
      this.found = {};
      this.onEvent("field");
    }
    setNofly(cells) {   // 手动设禁飞区（地面站按键）
      const s = new Set(cells.map((c) => key(...c)));
      if (!plan(s)) return false;
      this.nofly = s;
      const r = rngOf(this.seed + 7);
      this.packages = placePackages(s, r);
      this.route = null; this.found = {};
      this.onEvent("field");
      return true;
    }
    planRoute() {
      this.route = plan(this.nofly);
      this.onEvent("route");
      return this.route;
    }

    // ---------- 坐标换算 ----------
    truth() {
      const w = this.sim.world;
      return { x: w.pos[1] * 100 + FW / 2, y: w.pos[0] * 100 + FH / 2, z: -w.pos[2] * 100, vx: w.vel[1] * 100, vy: w.vel[0] * 100, vz: -w.vel[2] * 100 };
    }
    static toNED(x, y) { return [(y - FH / 2) / 100, (x - FW / 2) / 100]; }
    placeOnPad() {
      const w = this.sim.world;
      const [n, e] = Mission.toNED(PAD.x, PAD.y);
      w.pos = [n, e, 0]; w.vel = [0, 0, 0];
    }

    // ---------- 开始 / 停止 ----------
    resetRun() {
      this.t = 0; this.camT = 0;
      this.running = false; this.flying = false;
      this.prog = []; this.pc = 0; this.step = null;
      this.mem = {}; this.tgt = null;
      this.cmd = Object.assign(this.cmd, { arm: false, roll: 0, pitch: 0, yaw: 0, thr: 0 });
      // 光流：每次上电零偏、比例误差都不一样
      const r = this.rng;
      this.flow = { bx: 0, by: 0, sx: 1 + 0.01 * gauss(r), sy: 1 + 0.01 * gauss(r) };
      const tr = this.truth();
      this.est = { x: tr.x, y: tr.y, z: 0, vx: 0, vy: 0, vz: 0, yaw: 0, hover: 0.5 };
      this.lastTof = 0;
      this.det = {};          // 每个编号连续几帧看到
      this.found = this.keepFound || {};
      this.keepFound = null;
      this.led = 0;
      this.trail = []; this.estTrail = [];
      this.bag = null; this.car = this.car && this.car.done ? this.car : null;
      this.view = { seen: [], pad: null };
      this.st = {
        tStart: null, tEnd: null, covered: new Set(), noflyHits: new Set(), routeDone: false,
        hIn: 0, hAll: 0, landErr: null, crashed: false, drop: null, dropHover: null, reports: [],
      };
      this.gsMsgs = [];
    }
    start(progCode, pkg) {
      const prog = compileProgram(progCode, pkg);
      if (prog.some((s) => s[0] === "route") && !this.route) this.planRoute();
      const keep = this.found;
      this.resetRun();
      this.found = keep;     // 已经找到的包裹（地面站存着）留着，发挥 (1) 要用
      this.prog = prog; this.pc = 0; this.running = true;
      this.log(`任务开始：${prog.length} 条指令`);
      this.nextStep();
    }
    abort(reason) {
      if (!this.running) return;
      this.log("中止：" + reason);
      // 还在天上就原地降落
      if (this.flying) { this.prog = [["land"]]; this.pc = 0; this.nextStep(); }
      else { this.running = false; this.cmd.arm = false; this.cmd.thr = 0; }
    }
    log(msg) {
      const line = `[${(this.t || 0).toFixed(1).padStart(5)}s] ${msg}`;
      this.lines.push(line);
      if (this.lines.length > 400) this.lines.shift();
      this.onEvent("log", line);
    }

    // ---------- 指令表执行 ----------
    insert(steps) { this.prog.splice(this.pc, 0, ...steps); }
    nextStep() {
      if (this.pc >= this.prog.length) {
        this.step = null; this.running = false;
        this.log("指令表执行完");
        this.onEvent("done");
        return;
      }
      const s = this.prog[this.pc++];
      this.step = { name: s[0], a: s.slice(1), t0: this.t, d: {} };
      this.onEvent("step", this.step);
      const fn = this["s_" + s[0]];
      if (fn && fn.start) fn.start.call(this, this.step);
    }
    holdHere() { const e = this.est; this.tgt = { x: this.tgt ? this.tgt.x : e.x, y: this.tgt ? this.tgt.y : e.y, z: this.tgt ? this.tgt.z : e.z, vx: 0, vy: 0 }; }
    pathTo(points, opts = {}) {   // 把路径交给航线跟踪器
      const pts = [{ x: this.tgt.x, y: this.tgt.y }, ...points];
      // 去掉共线的中间点，转弯点才减速
      const out = [pts[0]];
      for (let i = 1; i < pts.length; i++) {
        const a = out[out.length - 1], b = pts[i], c = pts[i + 1];
        if (Math.hypot(b.x - a.x, b.y - a.y) < 1) continue;
        if (c && Math.abs((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)) < 1e-6 && (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y) > 0) continue;
        out.push(b);
      }
      this.path = { pts: out, i: 0, v: 0, scan: !!opts.scan, settle: 0 };
    }
    cellPath(toCell) {   // 从当前所在格沿方格走到目标格（BFS，绕开禁飞）
      const here = cellOf(clamp(this.tgt.x, 1, FW - 1), clamp(this.tgt.y, 1, FH - 1));
      const p = bfs(here, toCell, this.nofly) || [toCell];
      return p.map((c) => center(...c));
    }
    followPath(dt) {   // 返回 true 表示到达终点并稳住
      const P = this.path, p = this.p, t = this.tgt;
      if (P.i < P.pts.length - 1) {
        const a = P.pts[P.i], b = P.pts[P.i + 1];
        const L = Math.hypot(b.x - a.x, b.y - a.y), ux = (b.x - a.x) / L, uy = (b.y - a.y) / L;
        const rem = Math.hypot(b.x - t.x, b.y - t.y);
        let vEnd = 0;
        const c = P.pts[P.i + 2];
        if (c) {   // 下一段的转角越大，过弯越慢
          const L2 = Math.hypot(c.x - b.x, c.y - b.y);
          const cos = ((c.x - b.x) * ux + (c.y - b.y) * uy) / L2;
          vEnd = p.cruise * clamp(0.25 + 0.75 * cos, 0.25, 1);
        }
        const acc = 70;
        let v = Math.min(p.cruise, Math.sqrt(vEnd * vEnd + 2 * acc * rem), P.v + acc * dt);
        // 目标点别跑得离飞机太远（被风吹开时等一等）
        const lag = Math.hypot(t.x - this.est.x, t.y - this.est.y);
        if (lag > 30) v = Math.min(v, Math.max(0, P.v - acc * dt));
        P.v = v;
        let step = v * dt;
        if (step >= rem) { t.x = b.x; t.y = b.y; P.i++; }
        else { t.x += ux * step; t.y += uy * step; }
        t.vx = ux * v; t.vy = uy * v;
        return false;
      }
      t.vx = 0; t.vy = 0;
      const e = this.est;
      const ok = Math.hypot(t.x - e.x, t.y - e.y) < 8 && Math.hypot(e.vx, e.vy) < 15;
      P.settle = ok ? P.settle + dt : 0;
      return P.settle > 0.3;
    }

    // ---------- 主循环（50Hz）----------
    tick(dt) {
      if (this.t == null) this.resetRun();
      this.t += dt;
      this.sense(dt);
      this.camT += dt;
      if (this.camT >= 1 / this.p.camFps) { this.camT = 0; this.camera(); }
      if (this.led > 0) this.led -= dt;
      const fs = this.sim.fwState();
      if (fs === 3 && this.running) { this.st.crashed = true; this.running = false; this.flying = false; this.cmd.arm = false; this.cmd.thr = 0; this.log("飞控判定炸机，任务失败"); this.onEvent("crash"); }
      if (this.tgt) { this.tgt.ax = 0; this.tgt.ay = 0; }
      if (this.running && this.step) {
        const fn = this["s_" + this.step.name];
        let done = true;
        try { done = fn.update.call(this, this.step, dt); }
        catch (err) { this.log("指令出错：" + err.message); done = true; }
        if (done) this.nextStep();
      }
      if (this.flying) this.fly(dt);
      this.record(dt);
      this.tickBag(dt);
      this.tickCar(dt);
    }
    fly(dt) {
      const e = this.est, t = this.tgt;
      let out;
      try {
        out = this.control(e, t, this.p, this.mem, dt) || {};
        if (![out.roll, out.pitch, out.thr].every(Number.isFinite)) throw new Error("control() 返回了 NaN");
      } catch (err) {
        this.log("你的控制器出错：" + err.message + " —— 换回默认控制器");
        this.onEvent("ctlerr", err.message);
        this.control = compileControl(DEFAULT_CONTROL);
        out = this.control(e, t, this.p, this.mem, dt);
      }
      let { roll, pitch, thr } = out;
      if (e.z < 6 && t.z > e.z + 3 && this.step && this.step.name === "takeoff") { roll = 0; pitch = 0; }   // 还没离地，不要倾斜
      this.cmd.roll = clamp(roll, -30, 30);
      this.cmd.pitch = clamp(pitch, -30, 30);
      this.cmd.thr = clamp(thr, 0, 1);
      this.cmd.yaw = clamp(-2 * e.yaw / Math.PI, -0.3, 0.3);   // 偏航保持机头朝 +y
    }

    // ---------- 传感器 ----------
    sense(dt) {
      const r = this.rng, p = this.p, tr = this.truth(), e = this.est;
      const att = this.sim.fwAttitude();          // 飞控自己估计的姿态（通过串口发给任务机）
      e.roll = att[0]; e.pitch = att[1]; e.yaw = att[2];
      // TOF（VL53L1X）：量的是斜距，要乘 cos 补偿成垂直高度
      const eu = this.sim.world.euler();
      const tilt = Math.cos(eu[0]) * Math.cos(eu[1]);
      const tof = clamp(tr.z / Math.max(0.3, tilt) + 0.8 * gauss(r), 0, 400);
      const z = tof * Math.cos(e.roll) * Math.cos(e.pitch);
      const vzRaw = (z - this.lastTof) / dt;
      this.lastTof = z;
      e.vz += 0.15 * (vzRaw - e.vz);
      e.z += 0.5 * (z - e.z);
      // 光流（PMW3901）：速度 = 真实 × 比例误差 + 慢慢漂的零偏 + 噪声；积分得到位置 → 会累积漂移
      const f = this.flow, sd = Math.sqrt(dt) * p.flowDrift;
      f.bx = clamp(f.bx + sd * gauss(r) - 0.2 * f.bx * dt, -8, 8);
      f.by = clamp(f.by + sd * gauss(r) - 0.2 * f.by * dt, -8, 8);
      const ok = tr.z > 8;
      const mvx = ok ? tr.vx * f.sx + f.bx + p.flowNoise * gauss(r) : 0;
      const mvy = ok ? tr.vy * f.sy + f.by + p.flowNoise * gauss(r) : 0;
      e.vx += 0.5 * (mvx - e.vx); e.vy += 0.5 * (mvy - e.vy);
      e.x += mvx * dt; e.y += mvy * dt;
      // 悬停油门前馈：按电池电压补偿（任务机知道的推力系数比真实值低估 4%，剩下的靠积分）
      const tl = this.sim.remote.tele, vb = tl ? tl.vbat : 4.1;
      const P = this.sim.P || (root.DroneSim && root.DroneSim.P);
      const k = (Math.max(3, vb) / P.vFull) ** 2;
      e.hover = clamp((P.mass * 9.81 / (4 * P.Tmax * 0.96 * k) - 0.05) / 0.95, 0.2, 0.9);
    }
    // 下视相机：把地面上的点投影到相机里（用真实姿态），再用“飞控估计的姿态 + TOF 高度”算回地面偏移
    project(gx, gy, tr, R) {
      const dN = (gy - tr.y) / 100, dE = (gx - tr.x) / 100, dD = tr.z / 100;
      const bx = R[0][0] * dN + R[1][0] * dE + R[2][0] * dD;
      const by = R[0][1] * dN + R[1][1] * dE + R[2][1] * dD;
      const bz = R[0][2] * dN + R[1][2] * dE + R[2][2] * dD;
      if (bz < 0.05) return null;
      return { u: by / bz, w: bx / bz, dist: bz };
    }
    unproject(u, w) {
      const e = this.est, h = Math.max(5, e.z);
      const { qToR, eulerToQ } = root.DroneSim || require("./sim.js");
      const R = qToR(eulerToQ(e.roll, e.pitch, e.yaw));
      const vN = R[0][0] * w + R[0][1] * u + R[0][2], vE = R[1][0] * w + R[1][1] * u + R[1][2], vD = R[2][0] * w + R[2][1] * u + R[2][2];
      return { dx: (vE / vD) * h, dy: (vN / vD) * h };
    }
    camera() {
      const DS = root.DroneSim || require("./sim.js");
      const w = this.sim.world, tr = this.truth(), R = DS.qToR(w.q), r = this.rng, p = this.p;
      const TU = Math.tan((31 * Math.PI) / 180), TW = Math.tan((24 * Math.PI) / 180);
      const spin = Math.hypot(w.w[0], w.w[1]);
      const blur = spin > 1.5 ? 0.3 : 1;
      const inView = (o, half) => o && Math.abs(o.u) + half / o.dist < TU && Math.abs(o.w) + half / o.dist < TW;
      // 真识别：app.js 把机载相机画面渲染出来，用 vision.js（和视觉课同一份算法）识别；在 Node 里跑没有画面，自动退回几何模式
      const real = p.realVision && this.visionHook ? this.visionHook() : null;
      if (real) { this.cameraReal(real, tr); } else {
      const seen = [];
      if (tr.z > 15) {
        for (const pk of this.packages) {
          const o = this.project(pk.x, pk.y, tr, R);
          if (!inView(o, 0.075) || o.dist > 2.5) continue;
          if (r() > 0.9 * blur) continue;
          let id = pk.id;
          if (r() < p.misdetect) id = Math.floor(r() * 10);   // 误检：码读错（3 帧确认能挡掉）
          const m = this.unproject(o.u + 0.004 * gauss(r), o.w + 0.004 * gauss(r));
          seen.push({ id, x: this.est.x + m.dx, y: this.est.y + m.dy, dx: m.dx, dy: m.dy });
        }
      }
      this.view.seen = seen;
      // 起降区（红色圆）：降落时用来对准
      this.view.pad = null;
      if (tr.z > 12) {
        const o = this.project(PAD.x, PAD.y, tr, R);
        if (inView(o, 0.1) && r() < 0.95 * blur) this.view.pad = this.unproject(o.u + 0.004 * gauss(r), o.w + 0.004 * gauss(r));
      }
      // 标志线：上边 y=300、右边 x=400 各一条黑线，看到就修正光流累积的位置漂移
      this.view.lines = [];
      if (p.lineFix && tr.z > 30) {
        const oy = this.project(tr.x, FH, tr, R);
        if (inView(oy, 0) && r() < 0.9 * blur) {
          const m = this.unproject(o_u(oy), oy.w + 0.004 * gauss(r));
          const yMeas = FH - m.dy;
          this.est.y += 0.3 * (yMeas - this.est.y);
          this.view.lines.push("y");
        }
        const ox = this.project(FW, tr.y, tr, R);
        if (inView(ox, 0) && r() < 0.9 * blur) {
          const m = this.unproject(ox.u + 0.004 * gauss(r), ox.w);
          const xMeas = FW - m.dx;
          this.est.x += 0.3 * (xMeas - this.est.x);
          this.view.lines.push("x");
        }
      }
      function o_u(o) { return o.u + 0.004 * gauss(r); }
      }
      const seen = this.view.seen;
      // 3 帧确认 + 编号去重
      const ids = new Set(seen.map((s) => s.id));
      for (const id of Object.keys(this.det)) if (!ids.has(+id)) delete this.det[id];
      for (const s of seen) {
        const d = this.det[s.id] || (this.det[s.id] = { n: 0, xs: [] });
        d.n++; d.xs.push(s);
        if (d.xs.length > 3) d.xs.shift();
        if (d.n >= 3 && !this.found[s.id]) {
          const x = d.xs.reduce((a, b) => a + b.x, 0) / d.xs.length, y = d.xs.reduce((a, b) => a + b.y, 0) / d.xs.length;
          const c = cellOf(clamp(x, 0, FW - 0.01), clamp(y, 0, FH - 0.01));
          this.found[s.id] = { id: s.id, x, y, grid: gname(...c), t: this.t };
          this.led = 1.5;
          this.sendGs(this.found[s.id]);
          this.onEvent("found", this.found[s.id]);
        }
      }
    }
    // 真识别的结果 → 场地坐标（像素已经在 app.js 里换成了归一化的 u = 右/下、w = 前/下）
    cameraReal(v, tr) {
      const p = this.p, seen = [];
      const cy = 1.8 * Math.cos(this.est.yaw || 0), sx = 1.8 * Math.sin(this.est.yaw || 0);   // 相机装在机身中心前方 1.8 cm
      const off = (o) => { o.dx += sx; o.dy += cy; return o; };
      if (tr.z > 15) for (const t of v.tags) { const m = off(this.unproject(t.u, t.w)); seen.push({ id: t.id, x: this.est.x + m.dx, y: this.est.y + m.dy, dx: m.dx, dy: m.dy }); }
      this.view.seen = seen;
      this.view.pad = v.pad && tr.z > 12 ? off(this.unproject(v.pad.u, v.pad.w)) : null;
      this.view.lines = [];
      if (p.lineFix && tr.z > 30) for (const L of v.lines) {
        const a = off(this.unproject(L.a.u, L.a.w)), b = off(this.unproject(L.b.u, L.b.w)), dx = b.dx - a.dx, dy = b.dy - a.dy, l2 = dx * dx + dy * dy;
        if (l2 < 100) continue;
        const k = -(a.dx * dx + a.dy * dy) / l2, fx = a.dx + k * dx, fy = a.dy + k * dy;   // 飞机正下方到这条线的垂足
        if (Math.abs(dx) > 2 * Math.abs(dy)) {        // 东西向：上边那条 y = FH
          const yMeas = FH - fy;
          if (Math.abs(yMeas - this.est.y) < 45) { this.est.y += 0.3 * (yMeas - this.est.y); this.view.lines.push("y"); }
        } else if (Math.abs(dy) > 2 * Math.abs(dx)) { // 南北向：右边那条 x = FW
          const xMeas = FW - fx;
          if (Math.abs(xMeas - this.est.x) < 45) { this.est.x += 0.3 * (xMeas - this.est.x); this.view.lines.push("x"); }
        }
      }
    }
    sendGs(f) {   // ESP-NOW 发给地面站：必须等 ACK，没收到 100ms 重发
      let n = 1;
      while (this.rng() < 0.12 && n < 10) n++;
      const msg = { ...f, tries: n, tRx: this.t + n * 0.1 };
      this.gsMsgs.push(msg);
      this.st.reports.push(msg);
      this.log(`发现包裹 #${f.id} @ ${f.grid}（${f.x.toFixed(0)}, ${f.y.toFixed(0)}）→ 地面站，发了 ${n} 次收到 ACK`);
    }

    // ---------- 记录 / 评分用的数据 ----------
    record(dt) {
      const tr = this.truth(), w = this.sim.world;
      if (this.trailT === undefined) this.trailT = 0;
      this.trailT += dt;
      if (this.flying && this.trailT > 0.1) {
        this.trailT = 0;
        this.trail.push([tr.x, tr.y, tr.z]);
        this.estTrail.push([this.est.x, this.est.y]);
        if (this.trail.length > 6000) { this.trail.shift(); this.estTrail.shift(); }
      }
      // 激光光斑：机体正下方（Z 轴）打到地面的点
      const DS = root.DroneSim || require("./sim.js");
      const R = DS.qToR(w.q);
      this.laser = null;
      if (this.flying && tr.z > 5 && R[2][2] > 0.5) {
        const h = tr.z;
        const lx = tr.x + (R[1][2] / R[2][2]) * h, ly = tr.y + (R[0][2] / R[2][2]) * h;
        this.laser = { x: lx, y: ly };
        const c = cellOf(lx, ly);
        if (c) {
          if (this.nofly.has(key(...c))) this.st.noflyHits.add(gname(...c));
          else if (this.step && this.step.name === "route") this.st.covered.add(key(...c));
        }
      }
      if (this.step && this.step.name === "route" && this.step.d.started) {
        this.st.hAll++;
        if (Math.abs(tr.z - 100) <= 10) this.st.hIn++;
      }
    }

    // ---------- 投放的标签包 ----------
    tickBag(dt) {
      const b = this.bag;
      if (!b || b.done) return;
      b.vz -= G * dt;
      b.vx *= 0.995; b.vy *= 0.995;
      b.x += b.vx * dt; b.y += b.vy * dt; b.z += b.vz * dt;
      if (b.z <= 1.5) {
        b.z = 1.5; b.done = true;
        const pk = this.packages.find((q) => q.id === b.id);
        const err = pk ? Math.hypot(b.x - pk.x, b.y - pk.y) : null;
        this.st.drop = { id: b.id, err, x: b.x, y: b.y };
        this.log(`标签包落地：离 #${b.id} 码中心 ${err == null ? "?" : err.toFixed(1)} cm`);
        this.onEvent("bag", this.st.drop);
      }
    }

    // ---------- 地面小车（发挥 2）：MSPM0 + 编码器 + 陀螺仪，沿方格走 ----------
    startCar(f) {
      const r = this.rng;
      const pc = cellOf(clamp(f.x, 0, FW - 0.01), clamp(f.y, 0, FH - 0.01));
      // 停在包裹所在格的相邻（非禁飞）格，离包裹最近、路最短的那个
      const entry = [NX, 1];
      let best = null;
      for (const [dx, dy] of [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]]) {
        const c = [pc[0] + dx, pc[1] + dy];
        if (c[0] < 1 || c[0] > NX || c[1] < 1 || c[1] > NY || this.nofly.has(key(...c))) continue;
        const cc = center(...c);
        const dPk = Math.hypot(cc.x - f.x, cc.y - f.y);
        if (dx === 0 && dy === 0 && dPk < 20) continue;   // 包裹就在格中心：别压上去
        const p = c[0] === entry[0] && c[1] === entry[1] ? [] : bfs(entry, c, this.nofly);
        if (!p) continue;
        const cost = p.length * CELL + dPk;
        if (!best || cost < best.cost) best = { c, p, cost };
      }
      if (!best) { this.log("小车：找不到不压禁飞区的路"); return; }
      const wps = [center(...entry), ...best.p.map((c) => center(...c))];
      // 最后一段：朝包裹直线开，停在 22cm 外
      const last = wps[wps.length - 1], d = Math.hypot(f.x - last.x, f.y - last.y);
      if (d > 22) wps.push({ x: last.x + (f.x - last.x) * (1 - 22 / d), y: last.y + (f.y - last.y) * (1 - 22 / d) });
      this.car = {
        x: GARAGE.x, y: GARAGE.y, h: Math.PI / 2, xo: GARAGE.x, yo: GARAGE.y, ho: Math.PI / 2,
        wps, i: 0, t: 0, done: false, light: false, target: f, pkgId: f.id, hits: new Set(),
        scale: 1 + 0.015 * gauss(r), gyro: 0.004 * gauss(r),
      };
      this.log(`小车出发：${wps.length} 个路点（绕开禁飞区），目标包裹 #${f.id}`);
    }
    tickCar(dt) {
      const c = this.car;
      if (!c || c.done) return;
      c.t += dt;
      const wp = c.wps[c.i];
      // 小车用里程计（编码器 × 比例误差、陀螺仪零偏）算自己在哪：xo, yo, ho
      const want = Math.atan2(wp.y - c.yo, wp.x - c.xo), dist = Math.hypot(wp.x - c.xo, wp.y - c.yo);
      let dh = Math.atan2(Math.sin(want - c.ho), Math.cos(want - c.ho));
      let w = 0, v = 0;
      if (dist > 1.5) {
        if (Math.abs(dh) > 0.05) w = clamp(dh * 6, -3, 3);
        else { w = clamp(dh * 6, -3, 3); v = Math.min(45, dist * 3 + 8); }
      } else if (++c.i >= c.wps.length) {
        c.done = true; c.light = true;
        const pk = this.packages.find((q) => q.id === c.pkgId);
        c.err = pk ? Math.hypot(pk.x - c.x, pk.y - c.y) : null;
        this.log(`小车到达，亮灯：用时 ${c.t.toFixed(1)}s，离包裹 ${c.err == null ? "?" : c.err.toFixed(0)} cm`);
        this.onEvent("car", c);
        return;
      }
      c.ho += w * dt; c.xo += v * Math.cos(c.ho) * dt; c.yo += v * Math.sin(c.ho) * dt;
      c.h += w * dt * (1 + c.gyro); c.x += v * c.scale * Math.cos(c.h) * dt; c.y += v * c.scale * Math.sin(c.h) * dt;
      const cc = cellOf(c.x, c.y);
      if (cc && this.nofly.has(key(...cc))) c.hits.add(gname(...cc));
    }

    // ---------- 评分（自测，按题目评分表的指标）----------
    report() {
      const S = this.st || {}, items = [];
      const route = this.route;
      const okCells = NX * NY - this.nofly.size;
      if (route) {
        const bad = route.some((c) => this.nofly.has(key(...c)));
        const cover = new Set(route.map((c) => key(...c))).size;
        items.push({ k: "基本(1)", what: "航线覆盖全部非禁飞格、不经过禁飞区", ok: !bad && cover === okCells, val: `${cover}/${okCells} 格，${route.length} 步` });
      }
      if (S.routeDone || S.covered && S.covered.size) {
        const hp = S.hAll ? (100 * S.hIn) / S.hAll : 0;
        const tt = S.tEnd != null && S.tStart != null ? S.tEnd - S.tStart : this.t - (S.tStart || 0);
        items.push({ k: "基本(2)", what: "激光扫过每个非禁飞格", ok: S.covered.size === okCells, val: `${S.covered.size}/${okCells} 格` });
        items.push({ k: "基本(2)", what: "巡查高度 100±10cm", ok: hp >= 95, val: `${hp.toFixed(0)}% 时间在范围内` });
        items.push({ k: "基本(2)", what: "全程 ≤240s", ok: S.tEnd != null && tt <= 240, val: S.tEnd != null ? `${tt.toFixed(1)} s` : `进行中 ${tt.toFixed(0)} s` });
        items.push({ k: "基本(2)", what: "激光没进禁飞区", ok: S.noflyHits.size === 0, val: S.noflyHits.size ? [...S.noflyHits].join(" ") : "没有" });
      }
      if (S.reports && S.routeDone) {
        const good = this.packages.filter((pk) => {
          const f = S.reports.find((m) => m.id === pk.id);
          return f && f.grid === gname(...cellOf(pk.x, pk.y));
        }).length;
        const wrong = S.reports.filter((m) => !this.packages.some((pk) => pk.id === m.id)).length;
        items.push({ k: "基本(3)", what: "3 个包裹：编号 + 方格代码都对", ok: good === 3 && !wrong, val: `${good}/3 对${wrong ? `，${wrong} 个误报` : ""}` });
      }
      if (S.landErr != null) items.push({ k: "基本(4)", what: "降落偏差 ≤10cm", ok: S.landErr <= 10, val: `${S.landErr.toFixed(1)} cm` });
      if (S.dropHover) items.push({ k: "发挥(1)", what: "降到 50cm 悬停 3s", ok: S.dropHover.ok, val: `平均 ${S.dropHover.h.toFixed(0)} cm，${S.dropHover.t.toFixed(1)} s` });
      if (S.drop) items.push({ k: "发挥(1)", what: "标签包落在码中心 15cm 内", ok: S.drop.err != null && S.drop.err <= 15, val: S.drop.err == null ? "—" : `${S.drop.err.toFixed(1)} cm` });
      const c = this.car;
      if (c) items.push({ k: "发挥(2)", what: "小车 ≤40s 停在包裹 30cm 内、不压禁飞区", ok: c.done && c.t <= 40 && c.err <= 30 && !c.hits.size, val: c.done ? `${c.t.toFixed(1)} s，${c.err.toFixed(0)} cm${c.hits.size ? "，压了 " + [...c.hits].join(" ") : ""}` : `行驶中 ${c.t.toFixed(0)} s` });
      if (S.circle) items.push({ k: "发挥(3)", what: `画圆（半径 ${S.circle.r}cm）轨迹误差`, ok: S.circle.max <= 10, val: `均方根 ${S.circle.rms.toFixed(1)} cm，最大 ${S.circle.max.toFixed(1)} cm` });
      if (S.crashed) items.push({ k: "—", what: "炸机", ok: false, val: "任务失败" });
      return items;
    }
  }

  // ---------- 各条指令 ----------
  const P = Mission.prototype;
  P.s_takeoff = {
    start(st) { st.d.h = +st.a[0] || 100; st.d.phase = 0; if (this.st.tStart == null) this.st.tStart = this.t; this.log(`一键起飞 → ${st.d.h} cm`); },
    update(st, dt) {
      const d = st.d, c = this.cmd;
      if (d.phase === 0) {          // 先确认上锁、油门最低
        c.arm = false; c.thr = 0;
        if (this.t - st.t0 > 0.3) { d.phase = 1; d.t1 = this.t; }
      } else if (d.phase === 1) {   // 拨解锁开关
        c.arm = true; c.thr = 0;
        if (this.sim.fwState() === 1) {
          d.phase = 2; this.mem = {}; this.flying = true;
          this.tgt = { x: this.est.x, y: this.est.y, z: 0, vx: 0, vy: 0 };
          this.log("飞控已解锁");
        } else if (this.t - d.t1 > 2) { this.log("解锁失败（飞机不水平或没信号）"); this.running = false; return true; }
      } else {
        this.tgt.z = Math.min(d.h, this.tgt.z + 50 * dt);
        if (this.tgt.z >= d.h && Math.abs(this.est.z - d.h) < 5) { d.ok = (d.ok || 0) + dt; if (d.ok > 0.5) return true; } else d.ok = 0;
      }
      return false;
    },
  };
  P.s_alt = {
    start(st) { st.d.h = +st.a[0]; },
    update(st, dt) {
      const t = this.tgt, h = st.d.h, s = Math.sign(h - t.z);
      t.z = s > 0 ? Math.min(h, t.z + 40 * dt) : Math.max(h, t.z - 40 * dt);
      if (t.z === h && Math.abs(this.est.z - h) < 4) { st.d.ok = (st.d.ok || 0) + dt; return st.d.ok > 0.4; }
      st.d.ok = 0;
      return false;
    },
  };
  P.s_hover = { start(st) {}, update(st) { this.tgt.vx = this.tgt.vy = 0; return this.t - st.t0 >= (+st.a[0] || 1); } };
  P.s_goto = { start(st) { this.pathTo([{ x: +st.a[0], y: +st.a[1] }]); }, update(st, dt) { return this.followPath(dt); } };
  P.s_grid = {
    start(st) {
      const c = parseGrid(st.a[0]);
      if (!c) throw new Error("方格代码写法是 \"A4B3\"");
      this.pathTo(this.cellPath(c));
    },
    update(st, dt) { return this.followPath(dt); },
  };
  P.s_route = {
    start(st) {
      if (!this.route) this.planRoute();
      const pts = this.route.map((c) => center(...c));
      // 先到航线起点
      this.pathTo([...this.cellPath(this.route[0]).slice(-1), ...pts.slice(1)], { scan: true });
      st.d.started = true;
      this.log(`巡查航线：${this.route.length} 格`);
    },
    update(st, dt) {
      const done = this.followPath(dt);
      if (done) { this.st.routeDone = true; this.log(`巡查完成，激光扫过 ${this.st.covered.size} 格`); }
      return done;
    },
  };
  P.s_home = { start(st) { this.pathTo([...this.cellPath([1, 1]), PAD]); this.log("返航"); }, update(st, dt) { return this.followPath(dt); } };
  P.s_land = {
    start(st) { st.d.phase = 0; this.log("降落"); },
    update(st, dt) {
      const t = this.tgt, e = this.est, d = st.d;
      if (d.phase === 0) {
        t.vx = t.vy = 0;
        // 看得见起降区就慢慢把目标点挪到它正上方
        const pv = this.view.pad;
        if (this.p.padAlign && pv && e.z > 20) {
          const px = e.x + pv.dx, py = e.y + pv.dy;
          t.x += clamp(px - t.x, -25 * dt, 25 * dt); t.y += clamp(py - t.y, -25 * dt, 25 * dt);
          d.seenPad = true;
        }
        const rate = e.z > 35 ? 30 : 12;
        t.z = Math.max(-10, t.z - rate * dt);
        if (e.z < 4 && t.z < 2) { d.phase = 1; d.t1 = this.t; this.flying = false; this.cmd.thr = 0; this.cmd.roll = this.cmd.pitch = 0; }
        return false;
      }
      this.cmd.thr = 0;
      if (this.t - d.t1 > 0.4) {
        this.cmd.arm = false;
        const tr = this.truth();
        this.st.landErr = Math.hypot(tr.x - PAD.x, tr.y - PAD.y);
        this.st.tEnd = this.t;
        this.log(`着陆、上锁。离起降区中心 ${this.st.landErr.toFixed(1)} cm${d.seenPad ? "（视觉对准过）" : ""}`);
        return true;
      }
      return false;
    },
  };
  P.s_circle = {
    start(st) {
      const r = +st.a[0] || 50;
      st.d = { r, turns: +st.a[1] || 1, cx: this.tgt.x, cy: this.tgt.y, th: 0, phase: 0 };
      this.pathTo([{ x: st.d.cx + r, y: st.d.cy }]);
    },
    update(st, dt) {
      const d = st.d, t = this.tgt;
      if (d.phase === 0) { if (this.followPath(dt)) d.phase = 1; return false; }
      d.v = Math.min(Math.min(this.p.cruise, 35), (d.v || 0) + 30 * dt);
      const v = d.v, w = v / d.r;
      d.th = Math.min(d.th + w * dt, d.turns * 2 * Math.PI);
      t.x = d.cx + d.r * Math.cos(d.th); t.y = d.cy + d.r * Math.sin(d.th);
      t.vx = -w * d.r * Math.sin(d.th); t.vy = w * d.r * Math.cos(d.th);
      t.ax = -w * w * d.r * Math.cos(d.th); t.ay = -w * w * d.r * Math.sin(d.th);   // 向心加速度前馈
      const tr = this.truth(), dev = Math.abs(Math.hypot(tr.x - d.cx, tr.y - d.cy) - d.r);
      d.n = (d.n || 0) + 1; d.ss = (d.ss || 0) + dev * dev; d.mx = Math.max(d.mx || 0, dev);
      this.st.circle = { r: d.r, rms: Math.sqrt(d.ss / d.n), max: d.mx };
      if (d.th >= d.turns * 2 * Math.PI) { t.vx = t.vy = 0; return true; }
      return false;
    },
  };
  P.s_square = {
    start(st) {
      const s = +st.a[0] || 100, x = this.tgt.x, y = this.tgt.y;
      this.pathTo([{ x: x + s, y }, { x: x + s, y: y + s }, { x, y: y + s }, { x, y }]);
    },
    update(st, dt) { return this.followPath(dt); },
  };
  P.s_visit = {
    start(st) {
      const list = st.a[0] || [], hold = st.a[1] == null ? 1 : +st.a[1], steps = [];
      list.forEach((g) => { steps.push(["grid", g]); if (hold > 0) steps.push(["hover", hold]); });
      this.insert(steps);
    },
    update() { return true; },
  };
  P.s_drop = {
    start(st) {
      const id = +st.a[0];
      const f = this.found[id];
      if (!f) {
        if (st.a[1] === "searched") { this.log(`巡查完也没找到 #${id}，跳过投放`); st.d.skip = true; return; }
        this.log(`#${id} 位置未知：边巡查边找`);
        this.insert([["search", id], ["drop", id, "searched"]]);
        st.d.skip = true;
        return;
      }
      const c = cellOf(clamp(f.x, 0, FW - 0.01), clamp(f.y, 0, FH - 0.01));
      this.log(`飞往 #${id}（${f.grid}）投放`);
      this.insert([["grid", gname(...c)], ["goto", f.x, f.y], ["alt", 50], ["align", id], ["release", id], ["alt", 100]]);
      st.d.skip = true;
    },
    update(st) { return true; },
  };
  P.s_search = {   // 和 route 一样飞，找到指定编号就停
    start(st) { st.d.searchId = +st.a[0]; P.s_route.start.call(this, st); st.d.started = false; },
    update(st, dt) {
      if (this.found[st.d.searchId]) { this.log(`找到 #${st.d.searchId}，停止巡查`); return true; }
      return this.followPath(dt);
    },
  };
  P.s_align = {   // 降到 50cm 后，用码的像素偏差直接做位置环输入；误差 <3cm 持续，凑满 3s 悬停
    start(st) { st.d = { id: +st.a[0], ok: 0, hs: [], tAll: 0 }; },
    update(st, dt) {
      const d = st.d, t = this.tgt, e = this.est;
      t.vx = t.vy = 0;
      const s = this.view.seen.find((q) => q.id === d.id);
      if (s) {
        const px = e.x + s.dx, py = e.y + s.dy;
        t.x += clamp(px - t.x, -20 * dt, 20 * dt); t.y += clamp(py - t.y, -20 * dt, 20 * dt);
        d.err = Math.hypot(s.dx, s.dy);
      }
      d.tAll += dt;
      d.hs.push(this.truth().z);
      if (d.err != null && d.err < 3) d.ok += dt; else if (d.err != null && d.err > 6) d.ok = Math.max(0, d.ok - dt);
      if ((d.ok > 1 && d.tAll >= 3) || d.tAll > 12) {
        const h = d.hs.slice(-150);
        const avg = h.reduce((a, b) => a + b, 0) / h.length;
        this.st.dropHover = { h: avg, t: d.tAll, ok: d.tAll >= 3 && Math.abs(avg - 50) <= 10 };
        if (d.tAll > 12) this.log("对准超时，直接投放");
        return true;
      }
      return false;
    },
  };
  P.s_release = {
    start(st) {
      const tr = this.truth(), r = this.rng;
      // 桨风会把软包往随机方向吹一点（约 2cm）
      this.bag = { id: +st.a[0], x: tr.x, y: tr.y, z: tr.z - 3, vx: tr.vx + 6 * gauss(r), vy: tr.vy + 6 * gauss(r), vz: tr.vz - 40, done: false };
      this.log(`投放标签包（高度 ${tr.z.toFixed(0)} cm）`);
    },
    update(st) { return this.t - st.t0 > 0.6; },
  };
  P.s_car = {
    start(st) {
      const f = this.found[+st.a[0]];
      if (!f) { this.log(`没有 #${st.a[0]} 的坐标，小车不出发`); return; }
      this.startCar(f);
    },
    update() { return true; },
  };

  const api = { Mission, PROGRAMS, CMDS, DEFAULT_CONTROL, DEFAULT_PARAMS, plan, bfs, drawNofly, placePackages, cellOf, center, gname, parseGrid, compileControl, compileProgram, rngOf, CELL, NX, NY, FW, FH, PAD, GARAGE, key };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.Nuedc = api;
})(this);
