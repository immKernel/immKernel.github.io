// sim.js —— “真实世界”：四轴物理 + 虚拟硬件（MPU6050、电机 MOS 管、电池、3.3V 稳压、ADC、ESP-NOW 无线）
//
// 飞控本身不在这里：飞控是 fw.wasm，由 firmware/drone_fc/src 原样编译而来。
// 这个文件只负责回答固件的问题：“I2C 读 0x3B 寄存器是多少？”“现在几微秒？”“PWM 写到 M1 了”……
//
// 坐标系和 sim/quadsim.py 一样：机体 FRD（前、右、下），世界 NED（北、东、地），地面 z=0，向上是负。
(function (root) {
  "use strict";
  const G = 9.81;
  const PHYS_US = 500;            // 物理步长 0.5ms（2kHz）
  const LOOP_US = 2000;           // 飞控 500Hz
  const PIN_M = [4, 5, 6, 7], PIN_VBAT = 1, PIN_LED_R = 15, PIN_LED_G = 16;
  const ROOM = { x: 4.0, y: 3.0, h: 2.8 };   // 房间半长、半宽、高（米）

  // 机型参数。都是估算值，不是实测。
  // s300：和 sim/quadsim.py 的 Params 一致（300 元方案：8520 空心杯 + 65mm 桨 + 1S 500mAh，约 45g）
  // e1：琛光 E1 Mini（立创开源 songge8）。按公开资料估算：PCB 当机架 + 插上去的 ESP32 30 针开发板（比自制板重几克）、
  //     MPU6500、4×AO3416 + 8520 空心杯、65mm 桨（乾丰）、1S 600mAh 25C。估计起飞重量约 55g，对角电机距约 120mm。
  //     比 300 元方案更重、转动惯量更大，推重比稍低（约 1.9），所以手感更“肉”、油门更靠上。
  const MODELS = {
    s300: {
      name: "300 元自制方案", short: "300 元方案",
      mass: 0.045, arm: 0.05, Ixx: 2.5e-5, Iyy: 2.5e-5, Izz: 4.5e-5,
      Tmax: 0.22, km: 0.006, tau: 0.03, drag: 0.04, vFull: 4.2,
      gyroNoise: 0.02, accNoise: 0.6, capacity: 500, rpmMax: 52000, Imax: 8.0, rInt: 0.06,
      prop: 0.065, assist: true,
    },
    e1: {
      name: "琛光 E1 Mini（参数为估算）", short: "琛光 E1 Mini",
      mass: 0.055, arm: 0.06, Ixx: 4.2e-5, Iyy: 4.4e-5, Izz: 7.8e-5,
      Tmax: 0.265, km: 0.006, tau: 0.032, drag: 0.045, vFull: 4.2,
      gyroNoise: 0.022, accNoise: 0.7, capacity: 600, rpmMax: 50000, Imax: 9.0, rInt: 0.07,
      prop: 0.065, assist: false,
    },
  };
  const P = Object.assign({ id: "s300" }, MODELS.s300);
  function setModel(id) {
    if (!MODELS[id]) id = "s300";
    Object.assign(P, MODELS[id], { id });
    return P;
  }

  function gauss(rng) {
    let u = 0, v = 0;
    while (u === 0) u = rng();
    v = rng();
    return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  }
  function qToR(q) {
    const [w, x, y, z] = q;
    return [
      [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ];
  }
  function qToEuler(q) {
    const [w, x, y, z] = q;
    return [
      Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
      Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))),
      Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    ];
  }
  function eulerToQ(r, p, y) {
    const cr = Math.cos(r / 2), sr = Math.sin(r / 2), cp = Math.cos(p / 2), sp = Math.sin(p / 2);
    const cy = Math.cos(y / 2), sy = Math.sin(y / 2);
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
  }

  // ---------------------------------------------------------------------------
  class World {
    constructor() {
      this.rng = Math.random;
      // 故障 / 环境（网页上的开关改的就是这些）
      this.fault = {
        wind: 0,            // 阵风强度 0~1
        motorGain: [1, 1, 1, 1],
        imuLoose: false,    // MPU6050 的线松了
        rInt: P.rInt,        // 电池内阻（欧）：新电池 0.06，老电池 0.2+
        cgOffset: 0,        // 重心偏移（mm，向右）
      };
      this.t = 0;           // 微秒
      this.reset();
    }
    reset() {
      this.pos = [0, 0, 0]; this.vel = [0, 0, 0];
      this.q = eulerToQ(0, 0, 0); this.w = [0, 0, 0];
      this.motor = [0, 0, 0, 0]; this.duty = [0, 0, 0, 0];
      this.mah = 0; this.vocv = 4.15; this.vload = 4.15; this.current = 0; this.rail = 3.3;
      this.accWorld = [0, 0, 0];
      this.windF = [0, 0, 0]; this.windT = [0, 0, 0];
      this.onGround = true; this.impact = 0;
      this.newSensorBias();
    }
    newSensorBias() {
      // 每次上电 MPU6050 的零偏都不一样；温度变化还会让它慢慢漂
      this.gyroBias = [0, 1, 2].map(() => 0.03 * gauss(this.rng));
      this.accBias = [0, 1, 2].map(() => 0.15 * gauss(this.rng));
      this.gF = [0, 0, 0]; this.aF = [0, 0, -G];   // 芯片内部 98Hz 数字低通的状态
    }
    thrusts() {
      const k = (this.vload / P.vFull) ** 2;
      return this.motor.map((w, i) => P.Tmax * k * w * w * this.fault.motorGain[i]);
    }
    step(dt) {
      const f = this.fault;
      // 电机：一阶惯性（转子要时间加速）。MOS 管关断时续流二极管让电流平滑，这里简化成平均值
      for (let i = 0; i < 4; i++) this.motor[i] += (this.duty[i] - this.motor[i]) * (dt / P.tau);
      const T = this.thrusts();
      const d = P.arm / Math.SQRT2;
      const mpos = [[-d, d], [d, d], [-d, -d], [d, -d]];   // M1 右后 M2 右前 M3 左后 M4 左前
      const mdir = [1, -1, -1, 1];
      let tau = [0, 0, 0], Tsum = 0;
      for (let i = 0; i < 4; i++) {
        tau[0] += -mpos[i][1] * T[i];
        tau[1] += mpos[i][0] * T[i];
        tau[2] += -mdir[i] * P.km * T[i];
        Tsum += T[i];
      }
      // 重心偏到右边：右边那一侧“更重”，相当于一个持续的横滚力矩
      tau[0] += f.cgOffset * 1e-3 * P.mass * G;
      // 阵风：Ornstein-Uhlenbeck 随机过程（有惯性的随机风）
      const a = dt / 0.6, s = Math.sqrt(dt) * 0.09 * f.wind;
      for (let k = 0; k < 2; k++) this.windF[k] += -a * this.windF[k] + s * gauss(this.rng);
      for (let k = 0; k < 3; k++) this.windT[k] += -dt / 0.15 * this.windT[k] + Math.sqrt(dt) * 6e-5 * f.wind * gauss(this.rng);
      for (let k = 0; k < 3; k++) tau[k] += this.windT[k];
      const R = qToR(this.q);
      const acc = [0, 0, 0];
      for (let k = 0; k < 3; k++) acc[k] = (R[k][2] * -Tsum + this.windF[k] - P.drag * this.vel[k]) / P.mass;
      acc[2] += G;
      // 地面
      if (this.pos[2] >= 0 && acc[2] > 0) {
        if (!this.onGround && this.vel[2] > 0.5) this.impact = this.vel[2];
        acc[2] = 0;
        this.vel[2] = Math.min(this.vel[2], 0);
        this.vel[0] *= 0.995; this.vel[1] *= 0.995;
        this.onGround = true;
      } else if (this.pos[2] < -0.005) this.onGround = false;
      this.accWorld = acc;
      for (let k = 0; k < 3; k++) { this.vel[k] += acc[k] * dt; this.pos[k] += this.vel[k] * dt; }
      if (this.pos[2] > 0) this.pos[2] = 0;
      // 墙和天花板：撞上去会反弹，桨叶打到墙会让飞机猛地一歪
      const lim = [ROOM.x - 0.06, ROOM.y - 0.06];
      for (let k = 0; k < 2; k++) {
        if (Math.abs(this.pos[k]) > lim[k]) {
          this.pos[k] = Math.sign(this.pos[k]) * lim[k];
          if (Math.abs(this.vel[k]) > 0.3) { this.impact = Math.abs(this.vel[k]); this.w[0] += 12 * gauss(this.rng); this.w[1] += 12 * gauss(this.rng); }
          this.vel[k] *= -0.3;
        }
      }
      if (this.pos[2] < -ROOM.h + 0.05) {
        this.pos[2] = -ROOM.h + 0.05;
        if (this.vel[2] < -0.3) this.impact = -this.vel[2];
        this.vel[2] *= -0.3;
      }
      // 转动
      const I = [P.Ixx, P.Iyy, P.Izz], w = this.w;
      const Iw = [I[0] * w[0], I[1] * w[1], I[2] * w[2]];
      const gyroT = [w[1] * Iw[2] - w[2] * Iw[1], w[2] * Iw[0] - w[0] * Iw[2], w[0] * Iw[1] - w[1] * Iw[0]];
      for (let k = 0; k < 3; k++) w[k] += (tau[k] - gyroT[k] - 2e-7 * w[k]) / I[k] * dt;
      // 在地上、推力不够起飞：脚架把飞机“扶”平（翻了就是肚皮朝天躺平）
      if (this.onGround && Tsum < 0.8 * P.mass * G) {
        for (let k = 0; k < 3; k++) w[k] *= 0.9;
        const e = qToEuler(this.q);
        const tr = R[2][2] > 0 ? 0 : Math.PI;
        const dr = Math.atan2(Math.sin(tr - e[0]), Math.cos(tr - e[0]));
        this.q = eulerToQ(e[0] + dr * 0.02, e[1] * 0.98, e[2]);
        this.vel[0] *= 0.98; this.vel[1] *= 0.98;
      } else {
        const q = this.q, h = 0.5 * dt;
        const [q0, q1, q2, q3] = q;
        q[0] += (-q1 * w[0] - q2 * w[1] - q3 * w[2]) * h;
        q[1] += (q0 * w[0] + q2 * w[2] - q3 * w[1]) * h;
        q[2] += (q0 * w[1] - q1 * w[2] + q3 * w[0]) * h;
        q[3] += (q0 * w[2] + q1 * w[1] - q2 * w[0]) * h;
        const n = Math.hypot(q[0], q[1], q[2], q[3]);
        for (let k = 0; k < 4; k++) q[k] /= n;
      }
      // 电池：满油门 4 个电机共约 8A，加 ESP32 约 0.12A；放电曲线带“末端跳水”
      const mw = (this.motor[0] + this.motor[1] + this.motor[2] + this.motor[3]) / 4;
      this.current = P.Imax * mw * mw + 0.12;
      this.mah += this.current * dt / 3.6;
      const fr = Math.min(this.mah / P.capacity, 1.2);
      this.vocv = 4.15 - 0.6 * fr - 1.2 * Math.max(0, fr - 0.85) ** 2 / 0.15;
      this.vload = Math.max(0, this.vocv - f.rInt * this.current);
      // AP2112K-3.3 稳压：输入比 3.3V 高 ~0.05V 以上才稳得住，否则输出跟着输入往下掉
      this.rail = Math.min(3.3, this.vload - 0.05);
      // MPU6050 内部：数字低通 98Hz（固件里 write8(0x1A, 0x02) 设的）
      const al = dt / (dt + 1 / (2 * Math.PI * 98));
      const fs = [0, 0, 0];
      for (let r = 0; r < 3; r++) for (let k = 0; k < 3; k++) fs[r] += R[k][r] * (acc[k] - (k === 2 ? G : 0));
      for (let k = 0; k < 3; k++) {
        this.gF[k] += al * (w[k] - this.gF[k]);
        this.aF[k] += al * (fs[k] - this.aF[k]);
        this.gyroBias[k] += Math.sqrt(dt) * 2e-4 * gauss(this.rng);   // 温漂
      }
    }
    // MPU6050 的 14 字节原始数据（和真芯片寄存器 0x3B~0x48 格式一样：大端 int16）
    imuRegs() {
      const vib = 0.25 + (this.motor[0] + this.motor[1] + this.motor[2] + this.motor[3]) / 4;   // 电机越快振动越大
      const AS = 9.80665 / 4096, GS = 0.0174533 / 16.4;
      const ax = this.aF[0] + this.accBias[0] + P.accNoise * vib * gauss(this.rng);
      const ay = this.aF[1] + this.accBias[1] + P.accNoise * vib * gauss(this.rng);
      const az = this.aF[2] + this.accBias[2] + P.accNoise * vib * gauss(this.rng);
      const g = [0, 1, 2].map((k) => this.gF[k] + this.gyroBias[k] + P.gyroNoise * vib * gauss(this.rng));
      // FRD -> 芯片轴（imu.h 里 ay=-r1、az=-r2、gy=-r5、gz=-r6 的反过来）
      const raw = [ax / AS, -ay / AS, -az / AS, (36.5 - 36.53) * 340, g[0] / GS, -g[1] / GS, -g[2] / GS];
      const out = new Uint8Array(14);
      raw.forEach((v, i) => {
        const r = Math.max(-32768, Math.min(32767, Math.round(v))) & 0xffff;   // 量程饱和 + 量化
        out[2 * i] = r >> 8; out[2 * i + 1] = r & 0xff;
      });
      return out;
    }
    euler() { return qToEuler(this.q); }
  }

  // ---------------------------------------------------------------------------
  // 遥控器：逻辑照抄 firmware/xbox_bridge（RT 油门、左摇杆 X 偏航、右摇杆横滚/俯仰、A 解锁、B 上锁、Y 切模式、长按 X 校准）
  class Remote {
    constructor() {
      this.seq = 0; this.armed = false; this.acro = false;
      this.prev = { a: false, y: false, x: false }; this.xPressT = 0;
      this.on = true;
      this.tele = null; this.teleT = -1e9;
    }
    static shape(v) {          // 和 xbox_bridge.ino 的 shape() 一样：死区 + 0.35 expo
      const DB = 0.06;
      if (Math.abs(v) < DB) return 0;
      let x = (v > 0 ? v - DB : v + DB) / (1 - DB);
      x = Math.max(-1, Math.min(1, x));
      x = 0.65 * x + 0.35 * x * x * x;
      return Math.round(x * 1000);
    }
    // pad: {thr 0~1, yaw, roll, pitch(往前推为 +1) -1~1, a, b, x, y}
    packet(pad, tMs) {
      const thr = Math.round(Math.max(0, Math.min(1, pad.thr)) * 1000);
      if (pad.a && !this.prev.a && thr < 50) this.armed = true;
      if (pad.b) this.armed = false;
      if (pad.y && !this.prev.y) this.acro = !this.acro;
      if (pad.x && !this.prev.x) this.xPressT = tMs;
      const calib = pad.x && !this.armed && tMs - this.xPressT > 3000;
      this.prev = { a: pad.a, y: pad.y, x: pad.x };
      const b = new Uint8Array(14), v = new DataView(b.buffer);
      v.setUint16(0, 0x2e5a, true);
      v.setUint16(2, this.seq++ & 0xffff, true);
      v.setInt16(4, Remote.shape(pad.roll), true);
      v.setInt16(6, -Remote.shape(pad.pitch), true);     // 往前推 = 低头 = 俯仰为负
      v.setInt16(8, Remote.shape(pad.yaw), true);
      v.setUint16(10, thr, true);
      b[12] = (this.armed ? 1 : 0) | (this.acro ? 2 : 0) | (calib ? 4 : 0);
      let c = 0;
      for (let i = 0; i < 13; i++) c ^= b[i];
      b[13] = c;
      return b;
    }
  }

  // ---------------------------------------------------------------------------
  // 飞控宿主：加载 fw.wasm，把 hal_* 接到 World 上
  class Sim {
    constructor(wasmBytes, opts = {}) {
      this.bytes = wasmBytes;
      this.world = new World();
      this.remote = new Remote();
      this.radio = { loss: 0.02, latency: 2, jitter: 1.5, queue: [] };
      this.serialOut = opts.onSerial || (() => {});
      this.onEvent = opts.onEvent || (() => {});
      this.prefs = opts.prefs || {};
      this.pad = { thr: 0, yaw: 0, roll: 0, pitch: 0, a: false, b: false, x: false, y: false };
      this.led = { r: 0, g: 0 };
      this.playback = [];
      this.recording = false;
      this.boots = 0;
      this.dec = new TextDecoder();
      this.loopCalls = 0;
      this.dead = false;
    }
    async boot() {
      const w = this.world;
      w.duty = [0, 0, 0, 0];             // 复位瞬间 GPIO 变成输入，10k 下拉电阻让 MOS 管关断，电机停
      this.radio.queue = [];
      const imports = { hal: this.hal(), wasi_snapshot_preview1: new Proxy({}, { get: () => () => 0 }) };
      const { instance } = await WebAssembly.instantiate(this.bytes, imports);
      this.fw = instance.exports;
      this.mem = this.fw.memory;
      this.fw._initialize();
      this.boots++;
      this.advance((LOOP_US - (w.t % LOOP_US)) % LOOP_US);   // 对齐到 2ms 节拍
      this.recording = true;       // setup() 里的 delay 会推进物理，录下来回放，免得画面“跳一下”
      this.lastRec = w.t;
      this.inSetup = true;
      this.fw.fw_setup();
      this.inSetup = false;
      this.recording = false;
      this.advance((LOOP_US - (w.t % LOOP_US)) % LOOP_US);
      this.nextLoop = w.t;
      this.nextPkt = w.t;
      this.brownout = false;
    }
    u8(p, n) { return new Uint8Array(this.mem.buffer, p, n); }
    cstr(p) { const m = new Uint8Array(this.mem.buffer); let e = p; while (m[e]) e++; return this.dec.decode(m.subarray(p, e)); }
    hal() {
      const w = this.world;
      let regPtr = 0;
      return {
        micros: () => {
          // 固件在 loop() 开头“忙等”到下一个 2ms 时刻；正常情况下我们已经对齐好了。
          // 万一被问很多次还没到，就把时间往前推，防止网页卡死
          if (++this.loopCalls > 200) this.advance(10);
          return w.t >>> 0;
        },
        delay: (ms) => this.advance(ms * 1000),
        gpio_write: (pin, v) => { if (pin === PIN_LED_R) this.led.r = v; if (pin === PIN_LED_G) this.led.g = v; },
        adc_mv: (pin) => {
          if (pin !== PIN_VBAT) return 0;
          // 100k/100k 分压 -> ESP32 ADC（带 ~8mV 噪声，量程上限约 3.1V）
          return Math.max(0, Math.min(3100, Math.round(w.vload / 2 * 1000 + 8 * gauss(Math.random))));
        },
        pwm_write: (pin, v) => { const i = PIN_M.indexOf(pin); if (i >= 0) w.duty[i] = v / 4095; },
        serial_write: (p, n) => this.serialOut(this.dec.decode(this.u8(p, n).slice())),
        i2c_write: (addr, p, n, stop) => {
          if (addr !== 0x68 || w.fault.imuLoose) return 2;     // NACK：没人应答
          const b = this.u8(p, n);
          if (n >= 1) regPtr = b[0];
          return 0;
        },
        i2c_read: (addr, p, n) => {
          if (addr !== 0x68 || w.fault.imuLoose) return 0;
          const dst = this.u8(p, n);
          if (regPtr === 0x75) dst[0] = 0x68;                    // WHO_AM_I
          else if (regPtr === 0x3b) dst.set(w.imuRegs().subarray(0, n));
          else dst.fill(0);
          return n;
        },
        espnow_send: (mac, p, n) => {
          if (n === 13 && Math.random() > this.radio.loss) {
            const v = new DataView(this.u8(p, n).slice().buffer);
            this.remote.tele = { vbat: v.getUint16(2, true) / 1000, roll: v.getInt16(4, true) / 100, pitch: v.getInt16(6, true) / 100, yaw: v.getInt16(8, true) / 100, armed: v.getUint8(10), lq: v.getUint8(11) };
            this.remote.teleT = w.t;
          }
          return 0;
        },
        prefs_get: (k, p, n) => {
          const key = this.cstr(k), s = this.prefs[key];
          if (!s) return -1;
          const b = Uint8Array.from(atob(s), (c) => c.charCodeAt(0));
          if (n > 0) this.u8(p, Math.min(n, b.length)).set(b.subarray(0, n));
          return b.length;
        },
        prefs_put: (k, p, n) => {
          const key = this.cstr(k);
          this.prefs[key] = btoa(String.fromCharCode(...this.u8(p, n)));
          this.onEvent("prefs", this.prefs);
        },
      };
    }
    // 推进物理（不调用飞控）——给 delay() 和 micros() 用
    advance(us) {
      const w = this.world, end = w.t + us;
      while (w.t < end) {
        w.t = Math.min((Math.floor(w.t / PHYS_US) + 1) * PHYS_US, end);
        if (w.t % PHYS_US === 0) {
          w.step(PHYS_US * 1e-6);
          this.radioTick();
          this.checkPower();
        }
        if (this.recording && w.t - this.lastRec >= 16667) {
          this.lastRec = w.t;
          this.playback.push({ pos: w.pos.slice(), q: w.q.slice(), motor: w.motor.slice(), led: { ...this.led } });
        }
      }
    }
    radioTick() {
      const w = this.world, r = this.radio;
      // 遥控器每 20ms 发一包（50Hz）
      if (w.t >= this.nextPkt) {
        this.nextPkt += 20000;
        if (this.remote.on && !this.inSetup) {
          const pkt = this.remote.packet(this.pad, w.t / 1000);
          if (Math.random() > r.loss) r.queue.push({ t: w.t + (r.latency + r.jitter * Math.random()) * 1000, pkt });
        }
      }
      while (r.queue.length && r.queue[0].t <= w.t && this.fw && !this.inSetup) {
        const { pkt } = r.queue.shift();
        this.u8(this.fw.fw_rx_buf(), 14).set(pkt);
        this.fw.fw_espnow_deliver(14);
      }
    }
    checkPower() {
      const w = this.world;
      if (w.rail < 2.75 && !this.inSetup) this.brownout = true;   // ESP32 欠压复位阈值约 2.7V
    }
    // 网页每一帧调用：推进 dt 秒真实时间
    async run(dtSec) {
      if (this.playback.length) return;   // 正在回放重启过程
      const w = this.world, end = w.t + Math.min(dtSec, 0.05) * 1e6;
      while (w.t < end) {
        this.advance(Math.max(0, Math.min(this.nextLoop, end) - w.t));
        if (w.t >= this.nextLoop) {
          this.loopCalls = 0;
          this.fw.fw_loop();
          // 固件 loop() 里如果做了耗时操作（比如校准加速度计 1 秒），时间已经往前走了
          this.nextLoop = w.t > this.nextLoop ? w.t + LOOP_US : this.nextLoop + LOOP_US;
        }
        if (w.impact) { this.onEvent("impact", w.impact); w.impact = 0; }
        if (this.brownout) {
          this.onEvent("brownout", w.rail);
          if (w.vocv < 3.0) { this.dead = true; w.duty = [0, 0, 0, 0]; this.onEvent("dead"); return; }
          await this.boot();
          return;
        }
      }
    }
    serialSend(line) { for (const c of new TextEncoder().encode(line + "\n")) this.fw.fw_serial_push(c); }
    fwState() { return this.fw.fw_state(); }
    fwAttitude() { const p = this.fw.fw_attitude(); return Array.from(new Float32Array(this.mem.buffer, p, 3)); }
    hoverThrottle() {   // 估计悬停需要的油门（0~1，遥控器上的值），给“定高辅助”做前馈
      const k = (this.world.vload / P.vFull) ** 2;
      const m = P.mass * G / (4 * P.Tmax * k);
      return Math.max(0, Math.min(1, (m - 0.05) / 0.95));
    }
  }

  const api = { World, Remote, Sim, P, MODELS, setModel, ROOM, qToEuler, qToR, eulerToQ };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.DroneSim = api;
})(this);
