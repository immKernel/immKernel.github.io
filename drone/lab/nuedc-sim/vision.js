/* ===================== VIS：一个能真跑的小视觉库 =====================
   课程里所有“摄像头画面”都是它按小孔相机模型逐像素算出来的，识别算法也全是真算的，
   电赛模拟赛题 3D 仿真（nuedc_sim）也用同一份代码识别 Three.js 渲染出来的下视画面。
   坐标：世界 X 向东、Y 向北，单位 cm；相机朝下，画面上方 = 机头方向。 */
var VIS = (function () {
  /* ---------- AprilTag tag36h11（编码来自 AprilRobotics/apriltag 的 tag36h11.c，前 30 个） ---------- */
  var HEX = ['d7e00984b', 'dda664ca7', 'dc4a1c821', 'e17b470e9', 'ef91d01b1', 'f429cdd73', '5da29225', '1106cba43', '223bed79d', '21f51213c', '33eb19ca6', '3f76eb0f8', '469a97414', '45dcfe0b0', '4a6465f72', '51801db96', '5eb946b4e', '68a7cc2ec', '6f0ba2652', '78765559d', '87b83d129', '86cc4a5c5', '8b64df90f', '9c577b611', 'a3810f2f5', 'af4d75b83', 'b59a03fef', 'bb1096f85', 'd1b92fc76', 'd0dd509d2'];
  var BX = [1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4, 1, 1, 1, 1, 1, 2, 2, 2, 3];
  var BY = [1, 1, 1, 1, 1, 2, 2, 2, 3, 1, 2, 3, 4, 5, 2, 3, 4, 3, 6, 6, 6, 6, 6, 5, 5, 5, 4, 6, 5, 4, 3, 2, 5, 4, 3, 4];
  function hexBits(h) { var s = ''; for (var i = 0; i < h.length; i++) { var b = parseInt(h[i], 16).toString(2); s += '0000'.slice(b.length) + b; } while (s.length < 36) s = '0' + s; return s.slice(-36); }
  var CODES = HEX.map(hexBits);
  /* 8×8 格（含黑边框），1 = 白 */
  var GRID = CODES.map(function (bits) { var g = new Uint8Array(64); for (var i = 0; i < 36; i++) g[BY[i] * 8 + BX[i]] = bits[i] === '1' ? 1 : 0; return g; });
  function tagCell(id, gx, gy) { /* gx,gy ∈ 0..9（含白色静区） */ if (gx <= 0 || gy <= 0 || gx >= 9 || gy >= 9) return 1; return GRID[id % GRID.length][(gy - 1) * 8 + (gx - 1)]; }

  /* ---------- 地面：一个函数，给世界坐标返回颜色 ---------- */
  function mix(a, b, t) { return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]; }
  function segDist(px, py, L) { var dx = L[2] - L[0], dy = L[3] - L[1], l2 = dx * dx + dy * dy, t = l2 ? ((px - L[0]) * dx + (py - L[1]) * dy) / l2 : 0; t = Math.max(0, Math.min(1, t)); return Math.hypot(px - L[0] - t * dx, py - L[1] - t * dy); }
  function ground(S, X, Y) {
    var c = S.floor || [205, 200, 186];
    if (S.grid) { var gc = S.grid.cell, gw = S.grid.w / 2, mx = ((X % gc) + gc) % gc, my = ((Y % gc) + gc) % gc; if (Math.min(mx, gc - mx) < gw || Math.min(my, gc - my) < gw) c = S.grid.col || [90, 95, 91]; }
    if (S.paper) for (var p = 0; p < S.paper.length; p++) { var q = S.paper[p]; if (X >= q[0] && X <= q[2] && Y >= q[1] && Y <= q[3]) c = q[4]; }
    if (S.lines) for (var i = 0; i < S.lines.length; i++) { var L = S.lines[i]; if (segDist(X, Y, L) < L[4] / 2) c = L[5] || [24, 24, 26]; }
    if (S.disks) for (var d = 0; d < S.disks.length; d++) { var D = S.disks[d]; if ((X - D[0]) * (X - D[0]) + (Y - D[1]) * (Y - D[1]) < D[2] * D[2]) c = D[3]; }
    if (S.boxes) for (var b = 0; b < S.boxes.length; b++) { var B = S.boxes[b], cs = Math.cos(-(B[4] || 0)), sn = Math.sin(-(B[4] || 0)), lx = (X - B[0]) * cs - (Y - B[1]) * sn, ly = (X - B[0]) * sn + (Y - B[1]) * cs; if (Math.abs(lx) < B[2] / 2 && Math.abs(ly) < B[3] / 2) c = B[5]; }
    if (S.raster) { var Ra = S.raster, ix = Math.floor((X - Ra.x0) / Ra.cell), iy = Math.floor((Y - Ra.y0) / Ra.cell); if (ix >= 0 && iy >= 0 && ix < Ra.w && iy < Ra.h && Ra.m[iy * Ra.w + ix]) c = Ra.col || [24, 24, 26]; }
    if (S.arcs) for (var a = 0; a < S.arcs.length; a++) { var A = S.arcs[a], r = Math.hypot(X - A[0], Y - A[1]), th = Math.atan2(Y - A[1], X - A[0]); if (Math.abs(r - A[2]) < A[5] / 2 && angIn(th, A[3], A[4])) c = A[6] || [24, 24, 26]; }
    if (S.tags) for (var t = 0; t < S.tags.length; t++) {
      var T = S.tags[t], h = T.size / 2, ct = Math.cos(-(T.rot || 0)), st = Math.sin(-(T.rot || 0)), ux = (X - T.x) * ct - (Y - T.y) * st, uy = (X - T.x) * st + (Y - T.y) * ct;
      if (Math.abs(ux) < h && Math.abs(uy) < h) { var cell = T.size / 10, gx = Math.floor((ux + h) / cell), gy = Math.floor((h - uy) / cell); c = tagCell(T.id, gx, gy) ? [236, 236, 232] : [22, 22, 24]; }
    }
    return c;
  }
  function angIn(th, a0, a1) { var d = th - a0; while (d < 0) d += 2 * Math.PI; while (d >= 2 * Math.PI) d -= 2 * Math.PI; return d <= a1 - a0; }
  function light(S, X, Y) {
    var L = S.light || {}, g = (L.gain == null ? 1 : L.gain) * (1 + (L.grad || 0) * (X - (L.gx || 0)) / 100);
    if (L.shadow) { var s = L.shadow; if (X > s[0] && X < s[2] && Y > s[1] && Y < s[3]) g *= s[4]; }
    if (L.spot) { var sp = L.spot, r2 = ((X - sp[0]) * (X - sp[0]) + (Y - sp[1]) * (Y - sp[1])) / (sp[2] * sp[2]); g *= 1 + sp[3] * Math.exp(-r2); }
    return g;
  }
  /* ---------- 相机 ---------- */
  /* cam: x y（cm）h 高度（cm）yaw（rad，0 = 机头朝北）roll pitch（rad，右滚为正、抬头为正）hfov（°）
     rgb 用 Float32Array 存，范围 0~255；返回 {w,h,rgb,f}，f = 以像素计的焦距 */
  function rayOf(cam, W, H, px, py) {
    var f = (W / 2) / Math.tan((cam.hfov || 62) * Math.PI / 360), u = (px - W / 2) / f, v = (py - H / 2) / f;
    var d = [u, -v, 1]; /* 机体系：右、前、下 */
    var r = cam.roll || 0, p = cam.pitch || 0;
    var y1 = d[1] * Math.cos(p) - d[2] * Math.sin(p), z1 = d[1] * Math.sin(p) + d[2] * Math.cos(p); d = [d[0], y1, z1];        /* 抬头：画面看向身后 */
    var x2 = d[0] * Math.cos(r) - d[2] * Math.sin(r), z2 = d[0] * Math.sin(r) + d[2] * Math.cos(r); d = [x2, d[1], z2];        /* 右滚：画面看向左边 */
    var yw = cam.yaw || 0, cy = Math.cos(yw), sy = Math.sin(yw);
    return { e: d[0] * cy + d[1] * sy, n: -d[0] * sy + d[1] * cy, dn: d[2], f: f };
  }
  function render(S, cam, W, H, o) {
    o = o || {};
    var ss = o.ss || 2, rgb = new Float32Array(W * H * 3), ex = o.ex == null ? 1 : o.ex, f = 0, blurN = o.blur ? Math.max(2, Math.round(o.blur)) : 1;
    for (var py = 0; py < H; py++) for (var px = 0; px < W; px++) {
      var acc = [0, 0, 0], n = 0;
      for (var b = 0; b < blurN; b++) {
        var cb = cam; if (blurN > 1) { var k = b / (blurN - 1) - 0.5; cb = { x: cam.x + (o.vx || 0) * k, y: cam.y + (o.vy || 0) * k, h: cam.h, yaw: cam.yaw, roll: cam.roll, pitch: cam.pitch, hfov: cam.hfov }; }
        for (var sy = 0; sy < ss; sy++) for (var sx = 0; sx < ss; sx++) {
          var R = rayOf(cb, W, H, px + (sx + 0.5) / ss, py + (sy + 0.5) / ss); f = R.f;
          if (R.dn <= 0.05) { n++; continue; }
          var t = cb.h / R.dn, X = cb.x + R.e * t, Y = cb.y + R.n * t, c = ground(S, X, Y), L = light(S, X, Y);
          acc[0] += c[0] * L; acc[1] += c[1] * L; acc[2] += c[2] * L; n++;
        }
      }
      var i3 = (py * W + px) * 3, vig = o.vig ? 1 - o.vig * (Math.pow((px - W / 2) / W, 2) + Math.pow((py - H / 2) / H, 2)) * 2 : 1;
      for (var ch = 0; ch < 3; ch++) {
        var v = acc[ch] / n * ex * vig;
        if (o.noise) v += o.noise * gauss(px * 3 + ch, py, o.seed || 0);
        rgb[i3 + ch] = Math.max(0, Math.min(255, v));
      }
    }
    var sft = o.soft == null ? 1 : o.soft; if (sft) soften(rgb, W, H, sft);
    return { w: W, h: H, rgb: rgb, f: f };
  }
  /* 镜头和去马赛克带来的模糊：可分离高斯 */
  function soften(rgb, W, H, sg) {
    var r = Math.ceil(sg * 2.5), k = [], s = 0; for (var i = -r; i <= r; i++) { var v = Math.exp(-i * i / (2 * sg * sg)); k.push(v); s += v; } k = k.map(function (v) { return v / s; });
    var tmp = new Float32Array(rgb.length);
    for (var y = 0; y < H; y++) for (var x = 0; x < W; x++) for (var c = 0; c < 3; c++) { var a = 0; for (var j = -r; j <= r; j++) { var xx = Math.max(0, Math.min(W - 1, x + j)); a += rgb[(y * W + xx) * 3 + c] * k[j + r]; } tmp[(y * W + x) * 3 + c] = a; }
    for (var y2 = 0; y2 < H; y2++) for (var x2 = 0; x2 < W; x2++) for (var c2 = 0; c2 < 3; c2++) { var b = 0; for (var j2 = -r; j2 <= r; j2++) { var yy = Math.max(0, Math.min(H - 1, y2 + j2)); b += tmp[(yy * W + x2) * 3 + c2] * k[j2 + r]; } rgb[(y2 * W + x2) * 3 + c2] = b; }
  }
  function gauss(a, b, s) { var x = Math.sin(a * 12.9898 + b * 78.233 + s * 37.719) * 43758.5453; x -= Math.floor(x); var y = Math.sin(a * 39.346 + b * 11.135 + s * 83.155) * 24634.6345; y -= Math.floor(y); return Math.sqrt(-2 * Math.log(x + 1e-9)) * Math.cos(2 * Math.PI * y); }
  /* 地面点 → 像素（只处理不倾斜的情况，课程里画标注用） */
  function toPix(cam, W, H, X, Y) { var f = (W / 2) / Math.tan((cam.hfov || 62) * Math.PI / 360), dx = X - cam.x, dy = Y - cam.y, cy = Math.cos(cam.yaw || 0), sy = Math.sin(cam.yaw || 0), r = dx * cy - dy * sy, fw = dx * sy + dy * cy; return [W / 2 + r / cam.h * f, H / 2 - fw / cam.h * f]; }
  function fromPix(cam, W, H, px, py) { var R = rayOf(cam, W, H, px, py), t = cam.h / R.dn; return [cam.x + R.e * t, cam.y + R.n * t]; }

  /* ---------- 颜色 ---------- */
  var LIN = new Float32Array(256); for (var i = 0; i < 256; i++) { var c = i / 255; LIN[i] = c <= 0.04045 ? c / 12.92 : Math.pow((c + 0.055) / 1.055, 2.4); }
  function lab1(r, g, b) {
    var R = LIN[r | 0], G = LIN[g | 0], B = LIN[b | 0];
    var X = (0.4124 * R + 0.3576 * G + 0.1805 * B) / 0.95047, Y = 0.2126 * R + 0.7152 * G + 0.0722 * B, Z = (0.0193 * R + 0.1192 * G + 0.9505 * B) / 1.08883;
    function f(t) { return t > 0.008856 ? Math.cbrt(t) : 7.787 * t + 16 / 116; }
    var fx = f(X), fy = f(Y), fz = f(Z);
    return [116 * fy - 16, 500 * (fx - fy), 200 * (fy - fz)];
  }
  function toLab(img) { if (img.lab) return img.lab; var n = img.w * img.h, L = new Float32Array(n * 3); for (var i = 0; i < n; i++) { var l = lab1(img.rgb[i * 3], img.rgb[i * 3 + 1], img.rgb[i * 3 + 2]); L[i * 3] = l[0]; L[i * 3 + 1] = l[1]; L[i * 3 + 2] = l[2]; } img.lab = L; return L; }
  function toGray(img) { if (img.gray) return img.gray; var n = img.w * img.h, G = new Float32Array(n); for (var i = 0; i < n; i++) G[i] = 0.299 * img.rgb[i * 3] + 0.587 * img.rgb[i * 3 + 1] + 0.114 * img.rgb[i * 3 + 2]; img.gray = G; return G; }
  /* OpenMV 格式的 LAB 阈值 (Lmin,Lmax,amin,amax,bmin,bmax) */
  function labMask(img, T, roi) {
    var L = toLab(img), n = img.w * img.h, m = new Uint8Array(n);
    for (var i = 0; i < n; i++) {
      if (roi) { var x = i % img.w, y = (i / img.w) | 0; if (x < roi[0] || y < roi[1] || x >= roi[0] + roi[2] || y >= roi[1] + roi[3]) continue; }
      var l = L[i * 3], a = L[i * 3 + 1], b = L[i * 3 + 2];
      m[i] = l >= T[0] && l <= T[1] && a >= T[2] && a <= T[3] && b >= T[4] && b <= T[5] ? 1 : 0;
    }
    return m;
  }
  function grayMask(img, lo, hi) { var G = toGray(img), m = new Uint8Array(G.length); for (var i = 0; i < G.length; i++) m[i] = G[i] >= lo && G[i] <= hi ? 1 : 0; return m; }
  /* 形态学：3×3 腐蚀 / 膨胀 */
  function morph(m, W, H, dil) {
    var o = new Uint8Array(m.length);
    for (var y = 0; y < H; y++) for (var x = 0; x < W; x++) {
      var v = dil ? 0 : 1;
      for (var dy = -1; dy <= 1; dy++) for (var dx = -1; dx <= 1; dx++) { var xx = x + dx, yy = y + dy, q = xx < 0 || yy < 0 || xx >= W || yy >= H ? (dil ? 0 : 1) : m[yy * W + xx]; if (dil) v |= q; else v &= q; }
      o[y * W + x] = v;
    }
    return o;
  }
  function open(m, W, H) { return morph(morph(m, W, H, false), W, H, true); }
  function close(m, W, H) { return morph(morph(m, W, H, true), W, H, false); }

  /* ---------- 连通域（广度优先，8 邻域） ---------- */
  function blobs(m, W, H, minPix, conn4) {
    var lab = new Int32Array(m.length), out = [], q = new Int32Array(m.length);
    for (var s = 0; s < m.length; s++) {
      if (!m[s] || lab[s]) continue;
      var id = out.length + 1, head = 0, tail = 0, n = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, x0 = 1e9, y0 = 1e9, x1 = -1, y1 = -1;
      q[tail++] = s; lab[s] = id;
      while (head < tail) {
        var p = q[head++], x = p % W, y = (p / W) | 0;
        n++; sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y;
        if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y;
        for (var dy = -1; dy <= 1; dy++) for (var dx = -1; dx <= 1; dx++) {
          if (!dx && !dy) continue; if (conn4 && dx && dy) continue;
          var xx = x + dx, yy = y + dy; if (xx < 0 || yy < 0 || xx >= W || yy >= H) continue;
          var k = yy * W + xx; if (m[k] && !lab[k]) { lab[k] = id; q[tail++] = k; }
        }
      }
      var cx = sx / n, cy = sy / n, mxx = sxx / n - cx * cx, myy = syy / n - cy * cy, mxy = sxy / n - cx * cy;
      var tr = mxx + myy, det = Math.sqrt(Math.max(0, (mxx - myy) * (mxx - myy) / 4 + mxy * mxy)), l1 = tr / 2 + det, l2 = tr / 2 - det;
      out.push({ id: id, n: n, cx: cx + 0.5, cy: cy + 0.5, x: x0, y: y0, w: x1 - x0 + 1, h: y1 - y0 + 1, density: n / ((x1 - x0 + 1) * (y1 - y0 + 1)), angle: 0.5 * Math.atan2(2 * mxy, mxx - myy), elong: l2 > 1e-6 ? Math.sqrt(l1 / l2) : 99, roundness: l1 > 1e-6 ? l2 / l1 : 1 });
    }
    return { labels: lab, list: out.filter(function (b) { return b.n >= (minPix || 1); }), all: out };
  }
  /* find_blobs 的样子：阈值 + 连通域 + 面积过滤 + 可选合并 */
  function findBlobs(img, T, o) {
    o = o || {}; var m = labMask(img, T, o.roi); if (o.open) m = open(m, img.w, img.h); if (o.close) m = close(m, img.w, img.h);
    var r = blobs(m, img.w, img.h, o.pix || 1), L = r.list;
    if (o.merge) { var changed = true; while (changed) { changed = false; for (var i = 0; i < L.length && !changed; i++) for (var j = i + 1; j < L.length; j++) { var a = L[i], b = L[j], m2 = o.margin || 0; if (a.x - m2 <= b.x + b.w && b.x - m2 <= a.x + a.w && a.y - m2 <= b.y + b.h && b.y - m2 <= a.y + a.h) { var n = a.n + b.n, x0 = Math.min(a.x, b.x), y0 = Math.min(a.y, b.y), x1 = Math.max(a.x + a.w, b.x + b.w), y1 = Math.max(a.y + a.h, b.y + b.h); L[i] = { id: a.id, n: n, cx: (a.cx * a.n + b.cx * b.n) / n, cy: (a.cy * a.n + b.cy * b.n) / n, x: x0, y: y0, w: x1 - x0, h: y1 - y0, density: n / ((x1 - x0) * (y1 - y0)), roundness: Math.min(a.roundness, b.roundness), elong: (a.n >= b.n ? a : b).elong, angle: (a.n >= b.n ? a : b).angle, merged: true }; L.splice(j, 1); changed = true; break; } } } }
    return { mask: m, list: L, labels: r.labels };
  }

  /* ---------- 直线：最小二乘（总体最小二乘 / PCA）和霍夫变换 ---------- */
  function regression(m, W, H, roi) {
    var n = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
    for (var y = 0; y < H; y++) for (var x = 0; x < W; x++) {
      if (!m[y * W + x]) continue; if (roi && (x < roi[0] || y < roi[1] || x >= roi[0] + roi[2] || y >= roi[1] + roi[3])) continue;
      n++; sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y;
    }
    if (n < 4) return null;
    var cx = sx / n, cy = sy / n, a = sxx / n - cx * cx, b = syy / n - cy * cy, c = sxy / n - cx * cy;
    var th = 0.5 * Math.atan2(2 * c, a - b), det = Math.sqrt((a - b) * (a - b) / 4 + c * c), l1 = (a + b) / 2 + det, l2 = (a + b) / 2 - det;
    return { cx: cx + 0.5, cy: cy + 0.5, th: th, dx: Math.cos(th), dy: Math.sin(th), n: n, spread: Math.sqrt(Math.max(0, l2)), len: Math.sqrt(Math.max(0, l1)) * 3.46, mag: l1 > 0 ? 1 - l2 / l1 : 0 };
  }
  /* 普通最小二乘 x = k·y + b（竖直方向的线，巡线常用） */
  function olsXY(m, W, H) { var n = 0, sy = 0, sx = 0, syy = 0, sxy = 0; for (var y = 0; y < H; y++) for (var x = 0; x < W; x++) if (m[y * W + x]) { n++; sy += y; sx += x; syy += y * y; sxy += x * y; } if (n < 3) return null; var d = n * syy - sy * sy; if (Math.abs(d) < 1e-9) return null; var k = (n * sxy - sx * sy) / d; return { k: k, b: (sx - k * sy) / n, n: n }; }
  function edges(img, thr) { var G = toGray(img), W = img.w, H = img.h, m = new Uint8Array(W * H), mag = new Float32Array(W * H); for (var y = 1; y < H - 1; y++) for (var x = 1; x < W - 1; x++) { var i = y * W + x, gx = G[i - W + 1] + 2 * G[i + 1] + G[i + W + 1] - G[i - W - 1] - 2 * G[i - 1] - G[i + W - 1], gy = G[i + W - 1] + 2 * G[i + W] + G[i + W + 1] - G[i - W - 1] - 2 * G[i - W] - G[i - W + 1]; mag[i] = Math.hypot(gx, gy) / 4; m[i] = mag[i] > thr ? 1 : 0; } return { m: m, mag: mag }; }
  /* 霍夫：ρ = x·cosθ + y·sinθ，原点在画面中心；θ 0~179° */
  function hough(m, W, H, o) {
    o = o || {}; var nt = 180, R = Math.ceil(Math.hypot(W, H) / 2), nr = 2 * R + 1, acc = new Uint16Array(nt * nr), CS = [], SN = [];
    for (var t = 0; t < nt; t++) { CS.push(Math.cos(t * Math.PI / 180)); SN.push(Math.sin(t * Math.PI / 180)); }
    for (var y = 0; y < H; y++) for (var x = 0; x < W; x++) if (m[y * W + x]) { var xx = x + 0.5 - W / 2, yy = y + 0.5 - H / 2; for (var t2 = 0; t2 < nt; t2++) acc[t2 * nr + Math.round(xx * CS[t2] + yy * SN[t2]) + R]++; }
    /* 找峰：非极大值抑制 */
    var peaks = [], thr = o.thr || 20, sup = o.sup || 6;
    for (var t3 = 0; t3 < nt; t3++) for (var r = 0; r < nr; r++) {
      var v = acc[t3 * nr + r]; if (v < thr) continue; var best = true;
      for (var dt = -sup; dt <= sup && best; dt++) for (var dr = -sup; dr <= sup; dr++) { var tt = t3 + dt, rr = r + dr; if (tt < 0) { tt += nt; rr = nr - 1 - rr; } if (tt >= nt) { tt -= nt; rr = nr - 1 - rr; } if (rr < 0 || rr >= nr) continue; var u = acc[tt * nr + rr]; if (u > v || (u === v && (dt < 0 || (dt === 0 && dr < 0)))) { best = false; break; } }
      if (best) peaks.push({ t: t3, rho: r - R, v: v });
    }
    peaks.sort(function (a, b) { return b.v - a.v; });
    return { acc: acc, nt: nt, nr: nr, R: R, peaks: peaks.slice(0, o.max || 8) };
  }

  /* ---------- AprilTag 检测（tag36h11） ---------- */
  /* 1 自适应阈值：4×4 小块求最小/最大，再在 3×3 块邻域里取极值；对比度不够的像素记为“不确定”
     2 黑色连通域 → 凸包 → 拟合四边形
     3 四个角 → 单应矩阵 → 在 10×10 格的中心采样
     4 读 36 位，转 4 个方向，和码表比汉明距离 */
  function adaptive(img, minC) {
    var G = toGray(img), W = img.w, H = img.h, ts = 4, tw = Math.ceil(W / ts), th = Math.ceil(H / ts), mn = new Float32Array(tw * th), mx = new Float32Array(tw * th);
    for (var ty = 0; ty < th; ty++) for (var tx = 0; tx < tw; tx++) { var a = 255, b = 0; for (var y = ty * ts; y < Math.min(H, ty * ts + ts); y++) for (var x = tx * ts; x < Math.min(W, tx * ts + ts); x++) { var v = G[y * W + x]; if (v < a) a = v; if (v > b) b = v; } mn[ty * tw + tx] = a; mx[ty * tw + tx] = b; }
    var out = new Uint8Array(W * H); /* 0 黑 1 白 2 不确定 */
    for (var ty2 = 0; ty2 < th; ty2++) for (var tx2 = 0; tx2 < tw; tx2++) {
      var a2 = 255, b2 = 0;
      for (var dy = -1; dy <= 1; dy++) for (var dx = -1; dx <= 1; dx++) { var yy = ty2 + dy, xx = tx2 + dx; if (yy < 0 || xx < 0 || yy >= th || xx >= tw) continue; a2 = Math.min(a2, mn[yy * tw + xx]); b2 = Math.max(b2, mx[yy * tw + xx]); }
      var mid = (a2 + b2) / 2, ok = b2 - a2 >= (minC == null ? 20 : minC);
      for (var y2 = ty2 * ts; y2 < Math.min(H, ty2 * ts + ts); y2++) for (var x2 = tx2 * ts; x2 < Math.min(W, tx2 * ts + ts); x2++) { var i = y2 * W + x2; out[i] = ok ? (G[i] > mid ? 1 : 0) : 2; }
    }
    return out;
  }
  function hull(P) {
    P = P.slice().sort(function (a, b) { return a[0] - b[0] || a[1] - b[1]; });
    function cr(o, a, b) { return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]); }
    var lo = [], up = [];
    for (var i = 0; i < P.length; i++) { while (lo.length >= 2 && cr(lo[lo.length - 2], lo[lo.length - 1], P[i]) <= 0) lo.pop(); lo.push(P[i]); }
    for (var j = P.length - 1; j >= 0; j--) { while (up.length >= 2 && cr(up[up.length - 2], up[up.length - 1], P[j]) <= 0) up.pop(); up.push(P[j]); }
    up.pop(); lo.pop(); return lo.concat(up);
  }
  function quadOf(pts) {
    var h = hull(pts); if (h.length < 4) return null;
    var bi = 0, bj = 0, bd = -1;
    for (var i = 0; i < h.length; i++) for (var j = i + 1; j < h.length; j++) { var d = (h[i][0] - h[j][0]) * (h[i][0] - h[j][0]) + (h[i][1] - h[j][1]) * (h[i][1] - h[j][1]); if (d > bd) { bd = d; bi = i; bj = j; } }
    var A = h[bi], C = h[bj], best1 = null, best2 = null, d1 = 0, d2 = 0;
    for (var k = 0; k < h.length; k++) { var s = (C[0] - A[0]) * (h[k][1] - A[1]) - (C[1] - A[1]) * (h[k][0] - A[0]); if (s > d1) { d1 = s; best1 = h[k]; } if (-s > d2) { d2 = -s; best2 = h[k]; } }
    if (!best1 || !best2) return null;
    var q = [A, best1, C, best2];
    /* 统一成画面里顺时针（y 向下） */
    var ar = 0; for (var m = 0; m < 4; m++) { var p = q[m], n = q[(m + 1) % 4]; ar += p[0] * n[1] - n[0] * p[1]; }
    if (ar < 0) q = [q[0], q[3], q[2], q[1]];
    /* 像素中心在边内侧半个像素：沿对角线往外推 0.5√2 像素 */
    var cx = (q[0][0] + q[1][0] + q[2][0] + q[3][0]) / 4, cy = (q[0][1] + q[1][1] + q[2][1] + q[3][1]) / 4;
    return q.map(function (p) { var dx = p[0] - cx, dy = p[1] - cy, l = Math.hypot(dx, dy) || 1; return [p[0] + dx / l * 0.7, p[1] + dy / l * 0.7]; });
  }
  /* 求单应：src[i]（格坐标）→ dst[i]（像素） */
  function homog(src, dst) {
    var A = [], b = [];
    for (var i = 0; i < 4; i++) { var x = src[i][0], y = src[i][1], u = dst[i][0], v = dst[i][1]; A.push([x, y, 1, 0, 0, 0, -u * x, -u * y]); b.push(u); A.push([0, 0, 0, x, y, 1, -v * x, -v * y]); b.push(v); }
    for (var c = 0; c < 8; c++) { var p = c; for (var r = c + 1; r < 8; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r; var t = A[c]; A[c] = A[p]; A[p] = t; var tb = b[c]; b[c] = b[p]; b[p] = tb; if (Math.abs(A[c][c]) < 1e-12) return null; for (var r2 = 0; r2 < 8; r2++) { if (r2 === c) continue; var f = A[r2][c] / A[c][c]; for (var k = c; k < 8; k++) A[r2][k] -= f * A[c][k]; b[r2] -= f * b[c]; } }
    var h = b.map(function (v, i) { return v / A[i][i]; }); h.push(1); return h;
  }
  function hmap(h, x, y) { var w = h[6] * x + h[7] * y + 1; return [(h[0] * x + h[1] * y + h[2]) / w, (h[3] * x + h[4] * y + h[5]) / w]; }
  function bil(G, W, H, x, y) { x -= 0.5; y -= 0.5; var x0 = Math.floor(x), y0 = Math.floor(y), fx = x - x0, fy = y - y0; function at(a, b) { a = Math.max(0, Math.min(W - 1, a)); b = Math.max(0, Math.min(H - 1, b)); return G[b * W + a]; } return at(x0, y0) * (1 - fx) * (1 - fy) + at(x0 + 1, y0) * fx * (1 - fy) + at(x0, y0 + 1) * (1 - fx) * fy + at(x0 + 1, y0 + 1) * fx * fy; }
  var ROT = [function (x, y) { return [x, y]; }, function (x, y) { return [8 - y, x]; }, function (x, y) { return [8 - x, 8 - y]; }, function (x, y) { return [y, 8 - x]; }];
  function decodeQuad(G, W, H, q, maxHam) {
    var h = homog([[0, 0], [8, 0], [8, 8], [0, 8]], q); if (!h) return null;
    var S = function (x, y) { var p = hmap(h, x, y); return bil(G, W, H, p[0], p[1]); };
    var blk = 0, nb = 0, wht = 0, nw = 0;
    for (var k = 0; k < 8; k++) { [[k + .5, .5], [k + .5, 7.5], [.5, k + .5], [7.5, k + .5]].forEach(function (c) { blk += S(c[0], c[1]); nb++; }); [[k + .5, -.5], [k + .5, 8.5], [-.5, k + .5], [8.5, k + .5]].forEach(function (c) { wht += S(c[0], c[1]); nw++; }); }
    blk /= nb; wht /= nw; if (wht - blk < 15) return { fail: '对比度不够' };
    var mid = (blk + wht) / 2, best = null;
    for (var r = 0; r < 4; r++) {
      var bits = '', conf = 0;
      for (var i = 0; i < 36; i++) { var c = ROT[r](BX[i] + 0.5, BY[i] + 0.5), v = S(c[0], c[1]); bits += v > mid ? '1' : '0'; conf += Math.abs(v - mid); }
      for (var id = 0; id < CODES.length; id++) { var d = 0, cd = CODES[id]; for (var j = 0; j < 36 && d <= maxHam; j++) if (bits[j] !== cd[j]) d++; if (d <= maxHam && (!best || d < best.ham)) best = { id: id, ham: d, rot: r, bits: bits, margin: conf / 36 / (wht - blk) }; }
    }
    if (!best) return { fail: '码表里查不到', h: h };
    var R = ROT[best.rot], c0 = hmap(h, 4, 4), ax = R(8, 4), ay = R(0, 4), pa = hmap(h, ax[0], ax[1]), pb = hmap(h, ay[0], ay[1]);
    best.cx = c0[0]; best.cy = c0[1]; best.h = h; best.yaw = Math.atan2(pa[1] - pb[1], pa[0] - pb[0]);
    best.corners = [[0, 0], [8, 0], [8, 8], [0, 8]].map(function (p) { var s = R(p[0], p[1]); return hmap(h, s[0], s[1]); });
    best.side = (Math.hypot(q[1][0] - q[0][0], q[1][1] - q[0][1]) + Math.hypot(q[2][0] - q[1][0], q[2][1] - q[1][1]) + Math.hypot(q[3][0] - q[2][0], q[3][1] - q[2][1]) + Math.hypot(q[0][0] - q[3][0], q[0][1] - q[3][1])) / 4;
    return best;
  }
  function findTags(img, o) {
    o = o || {}; var W = img.w, H = img.h, G = toGray(img), th = o.global != null ? (function () { var t = new Uint8Array(W * H); for (var i = 0; i < t.length; i++) t[i] = G[i] > o.global ? 1 : 0; return t; })() : adaptive(img, o.minC), blackM = new Uint8Array(W * H);
    for (var i = 0; i < W * H; i++) blackM[i] = th[i] === 0 ? 1 : 0;
    var r = blobs(blackM, W, H, o.minPix || 24, true), out = [], cands = [];
    var pts = {}; r.list.forEach(function (b) { pts[b.id] = []; });
    /* 只取边界像素拟合凸包 */
    for (var y = 0; y < H; y++) for (var x = 0; x < W; x++) { var id = r.labels[y * W + x]; if (!pts[id]) continue; var e = x === 0 || y === 0 || x === W - 1 || y === H - 1 || r.labels[y * W + x - 1] !== id || r.labels[y * W + x + 1] !== id || r.labels[(y - 1) * W + x] !== id || r.labels[(y + 1) * W + x] !== id; if (e) pts[id].push([x + 0.5, y + 0.5]); }
    r.list.forEach(function (b) {
      if (b.w < 6 || b.h < 6 || b.x <= 0 || b.y <= 0 || b.x + b.w >= W || b.y + b.h >= H) return;
      var q = quadOf(pts[b.id]); if (!q) return;
      var area = 0; for (var m = 0; m < 4; m++) area += q[m][0] * q[(m + 1) % 4][1] - q[(m + 1) % 4][0] * q[m][1]; area = Math.abs(area) / 2;
      /* 边框是一圈黑：像素数大约是面积的 0.44~0.8；太实心（色块）或太稀（线）都不是 */
      var fill = b.n / area, cand = { q: q, blob: b, fill: fill };
      cands.push(cand);
      if (fill < 0.3 || fill > 0.9) { cand.fail = '不像一圈边框'; return; }
      var d = decodeQuad(G, W, H, q, o.maxHam == null ? 2 : o.maxHam);
      if (!d || d.fail) { cand.fail = d ? d.fail : '四边形畸形'; return; }
      cand.det = d; out.push(d);
    });
    return { tags: out, cands: cands, th: th };
  }
  /* 给外部来的画面（比如 Three.js 渲染的）加上真相机的镜头模糊和噪声 */
  /* 快速版：[1 2 1]/4 可分离核（σ ≈ 0.7 像素），给每帧都要算的场合用 */
  function soft121(rgb, W, H) {
    var tmp = new Float32Array(rgb.length), S = W * 3;
    for (var y = 0; y < H; y++) { var o = y * S; for (var x = 0; x < S; x++) { var l = x >= 3 ? x - 3 : x, r = x < S - 3 ? x + 3 : x; tmp[o + x] = (rgb[o + l] + 2 * rgb[o + x] + rgb[o + r]) * 0.25; } }
    for (var y2 = 0; y2 < H; y2++) { var u = (y2 > 0 ? y2 - 1 : 0) * S, c = y2 * S, d = (y2 < H - 1 ? y2 + 1 : y2) * S; for (var x2 = 0; x2 < S; x2++) rgb[c + x2] = (tmp[u + x2] + 2 * tmp[c + x2] + tmp[d + x2]) * 0.25; }
  }
  function degrade(img, sg, noise, seed) { if (sg === 'fast') soft121(img.rgb, img.w, img.h); else if (sg) soften(img.rgb, img.w, img.h, sg); if (noise) { var s0 = (seed || 0) * 7919 + 1; for (var i = 0; i < img.rgb.length; i++) { s0 = (s0 * 16807) % 2147483647; var u1 = s0 / 2147483647; s0 = (s0 * 16807) % 2147483647; var u2 = s0 / 2147483647; img.rgb[i] = Math.max(0, Math.min(255, img.rgb[i] + noise * 1.7 * (u1 + u2 - 1))); } } img.lab = img.gray = null; return img; }
  return { degrade: degrade, CODES: CODES, GRID: GRID, tagCell: tagCell, ground: ground, render: render, rayOf: rayOf, toPix: toPix, fromPix: fromPix, lab1: lab1, toLab: toLab, toGray: toGray, labMask: labMask, grayMask: grayMask, morph: morph, open: open, close: close, blobs: blobs, findBlobs: findBlobs, regression: regression, olsXY: olsXY, edges: edges, hough: hough, adaptive: adaptive, hull: hull, quadOf: quadOf, homog: homog, hmap: hmap, decodeQuad: decodeQuad, findTags: findTags, gauss: gauss };
})();
if (typeof module !== 'undefined') module.exports = VIS;
