/* 扫地机器人工程师 v2 —— 自写 Canvas 2D 伪 3D 渲染器（无外部依赖）
   近似透视相机 + 画家算法排序 + 平面着色盒子 / 棱柱 / 地面扇形（传感器视场）
   坐标：x 向右、y 向上、z 朝向观察者；机器人车头朝 -z；安装角 a：0° 正前，顺时针为正
   方向向量 dir(a) = (sin a, 0, -cos a)
   用法：RLRobot3D.render(ctx, W, H, { build, yaw, pitch, dist, selected, height }) */
(function (global) {
  'use strict';

  const DIR_SENSORS = ['sensor-bump', 'sensor-ir', 'sensor-cliff', 'sensor-tof', 'sensor-camera'];
  const HALF = { 'sensor-bump': 60, 'sensor-ir': 35, 'sensor-cliff': 45, 'sensor-tof': 15, 'sensor-camera': 30 };
  const FOV = {
    'sensor-bump': { r: 0.17, a: 60, fill: 'rgba(38,43,51,.20)', line: 'rgba(38,43,51,.55)' },
    'sensor-ir': { r: 0.40, a: 35, fill: 'rgba(224,49,49,.26)', line: 'rgba(224,49,49,.72)' },
    'sensor-tof': { r: 0.85, a: 15, fill: 'rgba(28,126,214,.22)', line: 'rgba(28,126,214,.7)' },
    'sensor-camera': { r: 0.65, a: 30, fill: 'rgba(112,72,232,.20)', line: 'rgba(112,72,232,.68)' },
    'sensor-cliff': { r: 0.42, a: 45, fill: 'rgba(112,72,232,.26)', line: 'rgba(112,72,232,.7)', band: 0.30 }
  };
  const COL = {
    bump: [38, 43, 51], ir: [224, 49, 49], cliff: [112, 72, 232], tof: [28, 126, 214],
    camera: [52, 58, 64], lidar: [59, 68, 80], lidarWin: [99, 230, 190], encoder: [245, 159, 0],
    imu: [232, 89, 12], dust: [18, 184, 134], dock: [31, 138, 112],
    base: [63, 72, 84], shell: [244, 247, 248], accent: [14, 138, 109],
    wheel: [32, 36, 42], track: [45, 50, 58], roller: [91, 100, 112], brush: [232, 163, 23],
    chip: [27, 31, 36], heatsink: [184, 196, 208]
  };
  const BATTERY = { 'battery-nimh': [138, 151, 166], 'battery-li': [47, 125, 209], 'battery-big': [22, 78, 156] };
  const PCB = { 'board-mcu8': [59, 143, 99], 'board-mcu32': [45, 127, 94], 'board-soc': [31, 111, 122] };

  const R_BODY = 0.325;
  const LIGHT = norm3([-0.45, 0.85, -0.35]);
  /* 各传感器的可装层（与 data.js 的 layers 一致）与厚度（米） */
  const SENSOR_LAYERS = {
    'sensor-bump': ['low'], 'sensor-ir': ['low', 'high'], 'sensor-cliff': ['low'],
    'sensor-tof': ['mid', 'high'], 'sensor-camera': ['mid', 'high'], 'sensor-lidar': ['tower'], 'sensor-dock': ['high']
  };
  const SENSOR_SY = { 'sensor-bump': 0.036, 'sensor-ir': 0.032, 'sensor-tof': 0.036, 'sensor-camera': 0.048 };
  const LAYER_Y = { low: 0.02, mid: 0.05, high: 0.08, tower: 0.095 };   // 安装层高度（米），与 sim.LAYER_H 对应

  function norm3(v) { const l = Math.hypot(v[0], v[1], v[2]) || 1; return [v[0] / l, v[1] / l, v[2] / l]; }
  function cross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
  function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
  function deg2rad(d) { return d * Math.PI / 180; }
  function normDeg(a) { a = a % 360; if (a > 180) a -= 360; if (a < -180) a += 360; return a; }
  function validFacing(id, deg) { const h = HALF[id]; return h != null && Math.abs(normDeg(deg || 0)) <= h + 1e-6; }
  function facingText(deg) {
    const d = ((Math.round((deg || 0) / 45) * 45) % 360 + 360) % 360;
    const names = ['正前', '右前', '正右', '右后', '正后', '左后', '正左', '左前'];
    return names[d / 45] + (d ? ' ' + d + '°' : '');
  }
  function dirOf(deg) { const a = deg2rad(deg || 0); return [Math.sin(a), 0, -Math.cos(a)]; }
  function rgba(c, a) { return 'rgba(' + c[0] + ',' + c[1] + ',' + c[2] + ',' + (a == null ? 1 : a) + ')'; }
  function shade(c, k) {
    return [Math.max(0, Math.min(255, Math.round(c[0] * k))), Math.max(0, Math.min(255, Math.round(c[1] * k))), Math.max(0, Math.min(255, Math.round(c[2] * k)))];
  }

  /* ---------- 相机 ---------- */
  function makeCam(opts, W, H) {
    const yaw = opts.yaw == null ? Math.PI - 0.62 : opts.yaw;
    const pitch = opts.pitch == null ? 0.56 : opts.pitch;
    const dist = opts.dist == null ? 2.5 : opts.dist;
    const cy = opts.cy == null ? 0.52 : opts.cy;
    const ty = opts.height == null ? 0.10 : opts.height;
    const cam = [dist * Math.cos(pitch) * Math.sin(yaw), ty + dist * Math.sin(pitch), dist * Math.cos(pitch) * Math.cos(yaw)];
    const f = norm3([-cam[0], ty - cam[1], -cam[2]]);
    const r = norm3([-f[2], 0, f[0]]);
    const u = cross(r, f);
    const focal = Math.min(W * 0.9, H * 1.42) * (opts.zoom || 1);
    function view(p) {
      const v = [p[0] - cam[0], p[1] - cam[1], p[2] - cam[2]];
      return [dot(v, r), dot(v, u), dot(v, f)];
    }
    function proj(v) {
      const s = focal / v[2];
      return [W / 2 + v[0] * s, H * cy - v[1] * s];
    }
    function project(p) {
      const v = view(p);
      if (v[2] < 0.12) return null;
      return { p: proj(v), d: v[2] };
    }
    return { cam: cam, focal: focal, cy: cy, view: view, proj: proj, project: project };
  }

  /* ---------- 场景构建：把 build 翻译成 3D 图元 ---------- */
  function buildScene(build, opts) {
    const prims = [];   // 3D 图元（盒子 / 棱柱 / 多边形）
    const ground = [];  // 地面层（扇形 / 光圈 / 阴影），后画
    const labels = [];  // 文字标签
    const sel = opts.selected || null;
    const b = build || {};
    const sensors = b.sensors || [];
    function has(id) { return sensors.some(function (s) { return s && s.id === id; }); }
    function posOf(id) { return (b.pos && typeof b.pos[id] === 'number') ? b.pos[id] : 0; }

    function box(x, y, z, sx, sy, sz, c, opt) {
      prims.push({ t: 'box', x: x, y: y, z: z, sx: sx, sy: sy, sz: sz, c: c, ao: opt && opt.ao });
    }
    function cyl(x, y, z, r, h, c, opt) {
      prims.push({ t: 'cyl', x: x, y: y, z: z, r: r, h: h, c: c, seg: (opt && opt.seg) || 18, ao: opt && opt.ao, line: opt && opt.line });
    }
    function disc(x, y, z, r, c, opt) {
      prims.push({ t: 'disc', x: x, y: y, z: z, r: r, c: c, seg: (opt && opt.seg) || 18, ao: opt && opt.ao, line: opt && opt.line });
    }
    /* 沿车头某个角度方向、距圆心 r 的位置放一个朝向传感器的盒子（长 sz 沿径向） */
    function radialBox(deg, r, y, sw, sy, sd, c) {
      const d = dirOf(deg);
      // 顺时针旋转 deg 后的“切向”
      const tx = Math.cos(deg2rad(deg || 0)), tz = Math.sin(deg2rad(deg || 0));
      box(d[0] * r, y, d[2] * r, Math.abs(tx) * sw + Math.abs(d[0]) * sd, sy, Math.abs(tz) * sw + Math.abs(d[2]) * sd, c);
    }

    /* --- 机身形态 / 高度：body = {shape, L, W, H, tower} --- */
    const body = b.body || {};
    const shape = body.shape || 'disc';
    const H = body.H || 0.096;
    const hs = H / 0.096;                       // 高度比例（低矮机整机压扁）
    const baseH = 0.056 * hs, shellH = 0.034 * hs, topY = baseH + shellH;
    const bx = (shape === 'disc') ? (R_BODY * ((body.L || 0.35) / 0.35)) : (R_BODY * ((body.W || 0.35) / 0.35) * 0.96);
    const bz = (shape === 'disc') ? bx : (R_BODY * ((body.L || 0.35) / 0.35) * 0.96);
    const SX = bx / R_BODY, SZ = bz / R_BODY;
    /* 外形轮廓在某个方向上的半径（传感器贴边用；圆盘恒定，方形/长方形是射线打到矩形边的距离） */
    function rimR(deg) {
      if (shape === 'disc') return bx;
      const t = deg2rad(deg || 0);
      const s = Math.abs(Math.sin(t)), c = Math.abs(Math.cos(t));
      const tx = s > 1e-6 ? bx / s : 1e9, tz = c > 1e-6 ? bz / c : 1e9;
      return Math.min(tx, tz);
    }
    const bodyR = Math.max(bx, bz);
    function layerOf(id) {
      const def = SENSOR_LAYERS[id];
      if (!def) return null;
      const ch = b.layers && b.layers[id];
      return (ch && def.indexOf(ch) >= 0) ? ch : def[0];
    }

    /* --- 底盘与上壳 --- */
    if (shape === 'disc') {
      cyl(0, 0, 0, bx, baseH, COL.base, { seg: 26 });
      cyl(0, baseH, 0, bx - 0.012, shellH, COL.shell, { seg: 26, line: true });
      disc(0, topY, 0, bx * 0.57, COL.accent, { seg: 24 });
      disc(0, topY + 0.0007, 0, bx * 0.41, shade(COL.shell, 0.98), { seg: 20 });
    } else {
      box(0, baseH / 2, 0, bx * 2, baseH, bz * 2, COL.base);
      box(0, baseH + shellH / 2, 0, (bx - 0.012) * 2, shellH, (bz - 0.012) * 2, COL.shell);
      // 方形 / 长方形：顶面一圈绿色饰带 + 浅色面板（代替圆盘装饰环）
      box(0, topY + 0.0006, -0.02, (bx - 0.012) * 2 * 0.82, 0.0012, (bz - 0.012) * 2 * 0.78, COL.accent);
      box(0, topY + 0.0013, -0.02, (bx - 0.012) * 2 * 0.62, 0.0012, (bz - 0.012) * 2 * 0.58, shade(COL.shell, 0.98));
    }

    /* --- 轮组（按机身外形缩放） --- */
    const wheel = b.wheel && b.wheel.id;
    if (wheel === 'wheel-diff') {
      box(-SX * 0.315, 0.034, SZ * 0.05, 0.052, 0.058, 0.115, COL.wheel);
      box(SX * 0.315, 0.034, SZ * 0.05, 0.052, 0.058, 0.115, COL.wheel);
      cyl(0, 0.004, -SZ * 0.25, 0.04, 0.03, COL.wheel, { seg: 10 });
    } else if (wheel === 'wheel-4wd') {
      [-0.135, 0.135].forEach(function (z) {
        box(-SX * 0.315, 0.034, SZ * z, 0.052, 0.058, 0.105, COL.wheel);
        box(SX * 0.315, 0.034, SZ * z, 0.052, 0.058, 0.105, COL.wheel);
      });
    } else if (wheel === 'wheel-mecanum') {
      [-0.135, 0.135].forEach(function (z) {
        box(-SX * 0.318, 0.036, SZ * z, 0.056, 0.062, 0.10, COL.wheel);
        box(SX * 0.318, 0.036, SZ * z, 0.056, 0.062, 0.10, COL.wheel);
        // 斜辊示意：橙色小块
        box(-SX * 0.347, 0.036, SZ * z, 0.012, 0.03, 0.075, [217, 130, 43]);
        box(SX * 0.347, 0.036, SZ * z, 0.012, 0.03, 0.075, [217, 130, 43]);
      });
    } else if (wheel === 'wheel-track') {
      box(-SX * 0.312, 0.04, 0.0, 0.066, 0.074, SZ * 0.44, COL.track);
      box(SX * 0.312, 0.04, 0.0, 0.066, 0.074, SZ * 0.44, COL.track);
      [-0.12, 0, 0.12].forEach(function (z) {
        box(-SX * 0.349, 0.04, SZ * z, 0.012, 0.03, 0.05, shade(COL.track, 1.5));
        box(SX * 0.349, 0.04, SZ * z, 0.012, 0.03, 0.05, shade(COL.track, 1.5));
      });
    }
    /* 编码器：轮毂外圈 */
    if (has('sensor-encoder') && wheel) {
      const zs = wheel === 'wheel-4wd' || wheel === 'wheel-mecanum' ? [-0.135, 0.135] : (wheel === 'wheel-track' ? [-0.2, 0.2] : [0.05]);
      zs.forEach(function (z) {
        box(-SX * 0.345, 0.034, SZ * z, 0.012, 0.036, 0.062, COL.encoder);
        box(SX * 0.345, 0.034, SZ * z, 0.012, 0.036, 0.062, COL.encoder);
      });
    }

    /* --- 主控板 --- */
    const board = b.board && b.board.id;
    if (board) {
      const pc = PCB[board] || [45, 127, 94];
      box(-0.115, 0.098 * hs, 0.115, 0.155, 0.014, 0.105, pc, { ao: true });
      box(-0.115, 0.098 * hs, 0.115, 0.075, 0.0145, 0.055, shade(pc, 1.22));
      if (board === 'board-mcu8') {
        box(-0.135, 0.108 * hs, 0.105, 0.05, 0.012, 0.045, COL.chip);
      } else if (board === 'board-mcu32') {
        box(-0.135, 0.108 * hs, 0.105, 0.052, 0.012, 0.046, COL.chip);
        box(-0.075, 0.108 * hs, 0.12, 0.02, 0.012, 0.05, shade(COL.chip, 1.6));
      } else {
        box(-0.14, 0.108 * hs, 0.105, 0.058, 0.014, 0.05, COL.chip);
        box(-0.14, 0.118 * hs, 0.105, 0.07, 0.012, 0.055, COL.heatsink);
        box(-0.06, 0.108 * hs, 0.125, 0.022, 0.016, 0.055, shade(COL.chip, 1.7));
        box(-0.06, 0.108 * hs, 0.085, 0.03, 0.014, 0.02, [214, 170, 60]);
      }
      if (has('sensor-imu')) {
        box(-0.165, 0.113 * hs, 0.152, 0.028, 0.016, 0.028, COL.imu);
      }
    }

    /* --- 电池 --- */
    const bty = b.battery && b.battery.id;
    if (bty) {
      const bc = BATTERY[bty] || [47, 125, 209];
      if (bty === 'battery-big') {
        box(0.0, 0.101 * hs, 0.195, 0.24, 0.034, 0.115, bc, { ao: true });
        box(0.0, 0.119 * hs, 0.195, 0.18, 0.006, 0.07, shade(bc, 1.3));
      } else if (bty === 'battery-nimh') {
        box(0.0, 0.101 * hs, 0.205, 0.15, 0.026, 0.085, bc, { ao: true });
        box(0.0, 0.115 * hs, 0.205, 0.10, 0.005, 0.05, shade(bc, 1.22));
      } else {
        box(0.0, 0.101 * hs, 0.195, 0.20, 0.03, 0.10, bc, { ao: true });
        box(0.0, 0.117 * hs, 0.195, 0.14, 0.005, 0.06, shade(bc, 1.28));
      }
    }

    /* --- 清洁模块 --- */
    const cleaner = b.cleaner && b.cleaner.id;
    if (cleaner === 'clean-basic') {
      box(0, 0.032 * hs, -SZ * 0.305, 0.28 * SX, 0.036, 0.05, [28, 32, 39], { ao: true });
    } else if (cleaner === 'clean-roller' || cleaner === 'clean-power') {
      box(0, 0.05 * hs, -SZ * 0.3, 0.30 * SX, 0.036, 0.058, [74, 82, 95], { ao: true });
      box(0, 0.07 * hs, -SZ * 0.302, 0.26 * SX, 0.008, 0.04, [126, 138, 154]);
    }
    if (cleaner === 'clean-power') {
      [-SX * 0.285, SX * 0.285].forEach(function (x) {
        disc(x, 0.012, -SZ * 0.235, 0.072, COL.brush, { seg: 14, ao: true });
        [0, 60, 120].forEach(function (a) {
          const ar = deg2rad(a), dx = Math.cos(ar) * 0.045, dz = Math.sin(ar) * 0.045;
          box(x + dx, 0.018, -SZ * 0.235 + dz, 0.1, 0.008, 0.022, shade(COL.brush, 0.86));
        });
      });
    }
    if (has('sensor-dust')) {
      box(0.1 * SX, 0.04 * hs, -SZ * 0.292, 0.034, 0.024, 0.024, COL.dust);
    }
    if (has('sensor-dock')) {
      const dly = LAYER_Y[layerOf('sensor-dock') || 'high'] || 0.08;
      box(-0.14 * SX, dly + 0.01, -SZ * 0.285, 0.04, 0.026, 0.022, COL.dock);
    }

    /* --- 激光雷达塔（低矮机没有塔位 → 不画） --- */
    if (has('sensor-lidar') && body.tower !== false) {
      cyl(0, topY - 0.001, -0.04, 0.07, 0.016, [78, 88, 102], { seg: 20 });
      cyl(0, topY + 0.015, -0.04, 0.05, 0.038, COL.lidar, { seg: 18, line: true });
      cyl(0, topY + 0.024, -0.04, 0.052, 0.014, COL.lidarWin, { seg: 18 });
      cyl(0, topY + 0.053, -0.04, 0.046, 0.012, [78, 88, 102], { seg: 18 });
    } else {
      disc(0, topY + 0.0025, -0.04, 0.052, shade(COL.shell, 0.9), { seg: 14 });
    }

    /* --- 传感器（有朝向的绕环安装；高度跟随安装层） --- */
    sensors.forEach(function (s) {
      if (!s) return;
      const id = s.id, deg = posOf(id), d = dirOf(deg), rr = rimR(deg);
      const isSel = sel === id;
      const lyr = layerOf(id) || 'low';
      const ly = LAYER_Y[lyr] == null ? 0.02 : LAYER_Y[lyr];
      const ctr = ly + (SENSOR_SY[id] || 0.034) / 2;   // 传感器底面落在安装层高度上
      if (id === 'sensor-bump') {
        for (let a = -45; a <= 45; a += 22.5) radialBox(deg + a, rimR(deg + a) + 0.014, ctr, 0.115, 0.036, 0.03, COL.bump);
      } else if (id === 'sensor-ir') {
        radialBox(deg, rr + 0.012, ctr, 0.05, 0.032, 0.026, COL.ir);
        radialBox(deg, rr + 0.026, ctr, 0.02, 0.014, 0.01, shade(COL.ir, 1.5));
      } else if (id === 'sensor-tof') {
        radialBox(deg, rr + 0.012, ctr, 0.05, 0.036, 0.026, COL.tof);
        radialBox(deg, rr + 0.026, ctr, 0.022, 0.016, 0.008, shade(COL.tof, 1.55));
      } else if (id === 'sensor-camera') {
        radialBox(deg, rr - 0.01, ctr, 0.062, 0.048, 0.036, COL.camera);
        radialBox(deg, rr + 0.006, ctr, 0.024, 0.024, 0.01, [76, 110, 245]);
      } else if (id === 'sensor-cliff') {
        radialBox(deg, rr - 0.008, 0.018, 0.06, 0.026, 0.03, COL.cliff);
        radialBox(deg, rr - 0.022, 0.008, 0.022, 0.012, 0.022, shade(COL.cliff, 1.45));
      }
    });

    /* --- 地面层：地面圆盘、阴影、FOV、高亮 --- */
    ground.push({ t: 'floor', r: 0.95 });
    sensors.forEach(function (s) {
      if (!s) return;
      const id = s.id;
      if (FOV[id]) {
        const f = FOV[id], deg = posOf(id);
        ground.push({ t: 'fan', deg: deg, r: f.r, r0: rimR(deg) + 0.015, a: f.a, fill: f.fill, line: f.line, band: f.band, dim: !validFacing(id, deg) });
      }
    });
    if (has('sensor-dock')) ground.push({ t: 'halo', r: bodyR + 0.035, c: 'rgba(31,138,112,.42)' });
    ground.push({ t: 'shadow', r: shape === 'disc' ? 0.36 * SX : Math.max(bx, bz) * 1.12 });
    if (sel && DIR_SENSORS.indexOf(sel) >= 0 && has(sel)) {
      const degS = posOf(sel), d = dirOf(degS);
      ground.push({ t: 'ring', x: d[0] * (rimR(degS) + 0.015), z: d[2] * (rimR(degS) + 0.015), r: 0.095 });
    }
    ground.push({ t: 'arrow' });
    return { prims: prims, ground: ground, labels: labels, sel: sel, bx: bx, bz: bz, topY: topY, bodyR: bodyR, hs: hs };
  }

  /* ---------- 绘制 ---------- */
  function render(ctx, W, H, opts) {
    opts = opts || {};
    const build = opts.build || {};
    const cam = makeCam(opts, W, H);
    const scene = buildScene(build, opts);
    const sensors = build.sensors || [];

    /* 背景 */
    const bg = ctx.createLinearGradient(0, 0, 0, H);
    bg.addColorStop(0, '#f3faf6');
    bg.addColorStop(0.62, '#e6f2ec');
    bg.addColorStop(1, '#d5e6df');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, W, H);

    function polyPath(pts) {
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) { if (i === 0) ctx.moveTo(pts[i][0], pts[i][1]); else ctx.lineTo(pts[i][0], pts[i][1]); }
      ctx.closePath();
    }
    function circlePts(cx, y, cz, r, seg, a0, a1) {
      const pts = [];
      const n = seg || 28;
      for (let i = 0; i < n; i++) {
        const t = (a0 == null ? i / n * Math.PI * 2 : a0 + (a1 - a0) * i / (n - 1));
        pts.push(cam.project([cx + Math.cos(t) * r, y, cz + Math.sin(t) * r]));
      }
      return pts;
    }
    function drawGroundPoly(pts, fill, line, lw) {
      const ok = [];
      for (let i = 0; i < pts.length; i++) { if (!pts[i]) return; ok.push(pts[i].p); }
      polyPath(ok);
      if (fill) { ctx.fillStyle = fill; ctx.fill(); }
      if (line) { ctx.strokeStyle = line; ctx.lineWidth = lw || 1; ctx.stroke(); }
    }

    /* 地面层，按类型顺序绘制 */
    scene.ground.forEach(function (g) {
      if (g.t === 'floor') {
        const pts = circlePts(0, 0, 0, g.r, 44);
        drawGroundPoly(pts, '#c9ded6', 'rgba(80,110,100,.35)', 1.2);
        // 地砖网格环
        for (let k = 1; k <= 3; k++) {
          const ring = circlePts(0, 0.001, 0, g.r * k / 3.3, 40);
          drawGroundPoly(ring, null, 'rgba(255,255,255,.42)', 1);
        }
      } else if (g.t === 'fan') {
        const a0 = deg2rad(g.deg - g.a), a1 = deg2rad(g.deg + g.a);
        // 角度基准：0° 指向 -z → 极角 θ 对应点 (sinθ, -cosθ)
        const pts = [cam.project([Math.sin(deg2rad(g.deg)) * g.r0, 0.004, -Math.cos(deg2rad(g.deg)) * g.r0])];
        const n = 14;
        for (let i = 0; i <= n; i++) {
          const t = a0 + (a1 - a0) * i / n;
          const r = g.band ? g.r : g.r;
          pts.push(cam.project([Math.sin(t) * r, 0.004, -Math.cos(t) * r]));
        }
        drawGroundPoly(pts, g.fill, g.line, 1.2);
      } else if (g.t === 'halo') {
        drawGroundPoly(circlePts(0, 0.002, 0, g.r, 34), g.c, null);
      } else if (g.t === 'shadow') {
        drawGroundPoly(circlePts(0.03, 0.003, 0.03, g.r, 26), 'rgba(25,40,35,.20)', null);
      } else if (g.t === 'ring') {
        drawGroundPoly(circlePts(g.x, 0.006, g.z, g.r, 22), 'rgba(255,107,26,.22)', '#ff6b1a', 2.2);
      } else if (g.t === 'arrow') {
        const pts = [
          cam.project([-0.07, 0.005, -0.62]), cam.project([0.07, 0.005, -0.62]),
          cam.project([0.07, 0.005, -0.74]), cam.project([0, 0.005, -0.86]), cam.project([-0.07, 0.005, -0.74])
        ];
        drawGroundPoly(pts, 'rgba(14,138,109,.42)', 'rgba(14,138,109,.8)', 1);
      }
    });

    /* 3D 图元 → 面列表 */
    const faces = [];
    const camP = cam.cam;
    function pushFace(pts3, normal, base, ao, line) {
      const c3 = [(pts3[0][0] + pts3[1][0] + pts3[2][0]) / 3, (pts3[0][1] + pts3[1][1] + pts3[2][1]) / 3, (pts3[0][2] + pts3[1][2] + pts3[2][2]) / 3];
      // 背面剔除
      const toCam = sub(camP, c3);
      if (dot(normal, toCam) <= 0) return;
      const pts2 = [];
      let depth = 0;
      for (let i = 0; i < pts3.length; i++) {
        const q = cam.project(pts3[i]);
        if (!q) return;
        pts2.push(q.p); depth += q.d;
      }
      depth /= pts3.length;
      const k = 0.62 + 0.46 * Math.max(0, dot(normal, LIGHT)) + (normal[1] > 0.9 ? 0.06 : 0);
      faces.push({ pts: pts2, fill: rgba(shade(base, k), 1), depth: depth, line: line === false ? null : 'rgba(28,38,36,.32)', ao: ao });
    }
    function boxFaces(p) {
      const hx = p.sx / 2, hy = p.sy / 2, hz = p.sz / 2;
      const x0 = p.x - hx, x1 = p.x + hx, y0 = p.y - hy, y1 = p.y + hy, z0 = p.z - hz, z1 = p.z + hz;
      const v = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
      pushFace([v[4], v[5], v[6], v[7]], [0, 0, 1], p.c, p.ao);
      pushFace([v[1], v[0], v[3], v[2]], [0, 0, -1], p.c, p.ao);
      pushFace([v[5], v[1], v[2], v[6]], [1, 0, 0], p.c, p.ao);
      pushFace([v[0], v[4], v[7], v[3]], [-1, 0, 0], p.c, p.ao);
      pushFace([v[3], v[7], v[6], v[2]], [0, 1, 0], p.c, p.ao);
      pushFace([v[0], v[1], v[5], v[4]], [0, -1, 0], p.c, p.ao);
    }
    function cylFaces(p) {
      const n = p.seg, y0 = p.y, y1 = p.y + p.h;
      const pt = function (i, y) { const t = i / n * Math.PI * 2; return [p.x + Math.cos(t) * p.r, y, p.z + Math.sin(t) * p.r]; };
      for (let i = 0; i < n; i++) {
        const a = i / n * Math.PI * 2 + Math.PI / n;
        const c = [pt(i, y0), pt(i + 1, y0), pt(i + 1, y1), pt(i, y1)];
        pushFace(c, [Math.cos(a), 0, Math.sin(a)], p.c, p.ao, p.line);
      }
      const top = [];
      for (let i = 0; i < n; i++) top.push(pt(i, y1));
      pushFace(top, [0, 1, 0], p.c, p.ao, p.line);
    }
    function discFaces(p) {
      const n = p.seg, top = [];
      for (let i = 0; i < n; i++) { const t = i / n * Math.PI * 2; top.push([p.x + Math.cos(t) * p.r, p.y, p.z + Math.sin(t) * p.r]); }
      pushFace(top, [0, 1, 0], p.c, p.ao, p.line);
    }
    scene.prims.forEach(function (p) {
      if (p.t === 'box') boxFaces(p);
      else if (p.t === 'cyl') cylFaces(p);
      else if (p.t === 'disc') discFaces(p);
    });
    faces.sort(function (a, b) { return b.depth - a.depth; });
    for (let i = 0; i < faces.length; i++) {
      const f = faces[i];
      polyPath(f.pts);
      ctx.fillStyle = f.fill;
      ctx.fill();
      if (f.ao) {
        // 轻微接触阴影：底部面稍微压暗
      }
      if (f.line) {
        ctx.strokeStyle = f.line; ctx.lineWidth = 0.9; ctx.lineJoin = 'round'; ctx.stroke();
      }
    }

    /* 文字标签：车头 + 选中传感器 */
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    const headP = W >= 400 ? cam.project([0, 0.02, -0.98]) : null;
    if (headP) {
      const t = '车头';
      ctx.font = '700 11px "Microsoft YaHei", sans-serif';
      const w = ctx.measureText(t).width + 10;
      roundRect(ctx, headP.p[0] - w / 2, headP.p[1] - 9, w, 18, 9);
      ctx.fillStyle = 'rgba(14,138,109,.92)'; ctx.fill();
      ctx.fillStyle = '#fff'; ctx.fillText(t, headP.p[0], headP.p[1] + 0.5);
    }
    if (scene.sel) {
      const s = sensors.filter(function (x) { return x && x.id === scene.sel; })[0];
      if (s) {
        const deg = (build.pos && typeof build.pos[s.id] === 'number') ? build.pos[s.id] : 0;
        const d = dirOf(deg);
        const anchor = cam.project([d[0] * (scene.bodyR + 0.1), 0.22, d[2] * (scene.bodyR + 0.1)]);
        if (anchor) {
          const t = s.name + ' · ' + facingText(deg);
          ctx.font = '700 11px "Microsoft YaHei", sans-serif';
          const w = ctx.measureText(t).width + 12;
          const px = Math.max(w / 2 + 4, Math.min(W - w / 2 - 4, anchor.p[0]));
          const py = Math.max(12, anchor.p[1] - (W >= 400 ? 52 : 26));
          roundRect(ctx, px - w / 2, py - 10, w, 20, 10);
          ctx.fillStyle = 'rgba(31,42,38,.88)'; ctx.fill();
          ctx.fillStyle = '#ffd8a8'; ctx.fillText(t, px, py + 0.5);
        }
      }
    }
    /* 高度标尺（装配台 / 大画布）：整机有效高 + 10cm 床底 / 12cm 沙发底参考线 */
    if (opts.hEff && W >= 400 && scene.bx) {
      const ax = scene.bx + 0.34, az = scene.bz + 0.22;
      const p0 = cam.project([ax, 0, az]), p1 = cam.project([ax, opts.hEff, az]);
      if (p0 && p1) {
        ctx.save();
        ctx.strokeStyle = '#e8590c'; ctx.lineWidth = 2.6;
        ctx.beginPath(); ctx.moveTo(p0.p[0], p0.p[1]); ctx.lineTo(p1.p[0], p1.p[1]); ctx.stroke();
        ctx.beginPath(); ctx.arc(p0.p[0], p0.p[1], 3, 0, Math.PI * 2); ctx.fillStyle = '#e8590c'; ctx.fill();
        [{ h: 0.10, t: '10cm 床底', dy: 11 }, { h: 0.12, t: '12cm 沙发底', dy: -11 }].forEach(function (m) {
          const a = cam.project([ax, m.h, az]), b2 = cam.project([ax + 0.16, m.h, az + 0.11]);
          if (!a || !b2) return;
          ctx.setLineDash([4, 3]); ctx.lineWidth = 1.1; ctx.strokeStyle = 'rgba(40,60,55,.6)';
          ctx.beginPath(); ctx.moveTo(a.p[0], a.p[1]); ctx.lineTo(b2.p[0], b2.p[1]); ctx.stroke();
          ctx.setLineDash([]);
          ctx.font = '600 10px "Microsoft YaHei", sans-serif'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
          ctx.fillStyle = 'rgba(30,45,40,.85)'; ctx.fillText(m.t, b2.p[0] + 5, b2.p[1] + m.dy);
        });
        const t2 = '整机有效高 ' + (Math.round(opts.hEff * 1000) / 10) + ' cm';
        ctx.font = '700 12px "Microsoft YaHei", sans-serif'; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
        const tw = ctx.measureText(t2).width;
        const tx = Math.max(6, Math.min(W - tw - 10, p0.p[0] - 12)), ty = Math.min(H - 12, p0.p[1] + 22);
        ctx.fillStyle = 'rgba(255,255,255,.86)';
        ctx.fillRect(tx - 5, ty - 9, tw + 10, 18);
        ctx.fillStyle = '#e8590c';
        ctx.fillText(t2, tx, ty);
        ctx.beginPath(); ctx.arc(p1.p[0], p1.p[1], 4, 0, Math.PI * 2); ctx.fillStyle = '#e8590c'; ctx.fill();
        ctx.restore();
      }
    }
    return scene;
  }

  function roundRect(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.lineTo(x + w - r, y); ctx.arcTo(x + w, y, x + w, y + r, r);
    ctx.lineTo(x + w, y + h - r); ctx.arcTo(x + w, y + h, x + w - r, y + h, r);
    ctx.lineTo(x + r, y + h); ctx.arcTo(x, y + h, x, y + h - r, r);
    ctx.lineTo(x, y + r); ctx.arcTo(x, y, x + r, y, r);
    ctx.closePath();
  }

  /* 屏幕坐标 → 地面 (y=0) 世界坐标：用于在 3D 装配台里拖动传感器（近似反投影） */
  function screenToGround(opts, W, H, sx, sy) {
    const cam = makeCam(opts, W, H);
    const r = [-(cam.view([0, 0, 0]) && 0), 0, 0]; // placeholder not used
    // 由投影公式反解： view 坐标 = ((sx - W/2) / s, (H*0.56 - sy) / s, 1)，落在地面 y=0 求 s
    const vx = (sx - W / 2) / cam.focal;
    const vy = (H * cam.cy - sy) / cam.focal;
    // 需要相机基向量：从 makeCam 的相机位置与投影关系重算
    const yaw = opts.yaw == null ? Math.PI - 0.62 : opts.yaw;
    const pitch = opts.pitch == null ? 0.56 : opts.pitch;
    const dist = opts.dist == null ? 2.5 : opts.dist;
    const ty = opts.height == null ? 0.10 : opts.height;
    const camP = [dist * Math.cos(pitch) * Math.sin(yaw), ty + dist * Math.sin(pitch), dist * Math.cos(pitch) * Math.cos(yaw)];
    const f = norm3([-camP[0], ty - camP[1], -camP[2]]);
    const rv = norm3([-f[2], 0, f[0]]);
    const uv = cross(rv, f);
    // 世界点 P(s) = C + s * (vx*rv + vy*uv + f)，令 P.y = 0
    const dy = vx * rv[1] + vy * uv[1] + f[1];
    if (Math.abs(dy) < 1e-6) return null;
    const s = -camP[1] / dy;
    if (s <= 0.2) return null;
    return [camP[0] + s * (vx * rv[0] + vy * uv[0] + f[0]), 0, camP[2] + s * (vx * rv[2] + vy * uv[2] + f[2])];
  }

  const api = { render: render, validFacing: validFacing, halfOf: function (id) { return HALF[id]; }, facingText: facingText, dirOf: dirOf, screenToGround: screenToGround, DIR_SENSORS: DIR_SENSORS, R_BODY: R_BODY };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else global.RLRobot3D = api;
})(typeof window !== 'undefined' ? window : globalThis);