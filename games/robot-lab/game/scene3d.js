/* ============================================================
 * scene3d.js —— 三维空间模拟（Three.js）
 * 把一局试运行的关卡地图 + 机器人配置 + 轨迹（result.trace）
 * 还原成立体的房间：墙体、家具、床底/沙发底净高、门槛、高槛、
 * 地毯/长毛毯、线缆/拖鞋、充电座，并回放机器人清扫过程（灰尘逐格消失、已扫地面高亮）。
 * 对外：window.RLS3 = { open(level, result, build), close(), active() }
 * 依赖：window.RL3DLIB（vendor/rl3d.lib.js，由 tools/build3d 打包 three + GLTFLoader）
 *       window.RL_PROPS（可选，assets-props.js：道具 GLB 清单，由 P4 资产管线生成）
 * ============================================================ */
(function () {
  'use strict';
  var CS = 0.2;
  var DIRT_CH = { '.': 1, 'C': 1, 'c': 1, 'u': 1, 'U': 1, 'L': 1 };
  var DUST_COL = 0xcbb28e, CLEAN_COL = 0xbfe9d8;

  var root = null, renderer = null, scene = null, camera = null, raf = 0;
  var st = null;   // 当前回放状态

  /* ---------- 工具：贪心矩形合并（同类格子 → 大块，减少网格数） ---------- */
  function mergeRects(rows, test) {
    var H = rows.length, W = rows[0].length, vis = new Uint8Array(W * H), out = [];
    for (var y = 0; y < H; y++) {
      for (var x = 0; x < W; x++) {
        if (vis[y * W + x] || !test(rows[y][x])) continue;
        var w = 0;
        while (x + w < W && !vis[y * W + x + w] && test(rows[y][x + w])) w++;
        var h = 1;
        outer: while (y + h < H) {
          for (var k = 0; k < w; k++) {
            if (vis[(y + h) * W + x + k] || !test(rows[y + h][x + k])) break outer;
          }
          h++;
        }
        for (var yy = 0; yy < h; yy++) for (var xx = 0; xx < w; xx++) vis[(y + yy) * W + x + xx] = 1;
        out.push({ x: x, y: y, w: w, h: h });
        x += w - 1;
      }
    }
    return out;
  }

  function rrHash(x, y) { var n = (x * 73856093) ^ (y * 19349663); n = (n ^ (n >> 13)) * 1274126177; return ((n ^ (n >> 16)) >>> 0) / 4294967295; }

  /* ---------- 卧室主题程序化贴图（R8：床底迷城的 3D 回放用拼板木地板 + 条纹壁纸，与 3D 样板间同源） ---------- */
  function rlPlankTexture(THREE) {
    var c = document.createElement('canvas'); c.width = 1024; c.height = 1024;
    var g = c.getContext('2d');
    g.fillStyle = '#ead5b0'; g.fillRect(0, 0, 1024, 1024);
    var rows = 10, rh = 1024 / rows;
    var tones = ['#ecd7b3', '#e7cfa8', '#f0dcba', '#e4cba2', '#ead5b0'];
    for (var i = 0; i < rows; i++) {
      var y = i * rh;
      g.fillStyle = tones[i % tones.length]; g.fillRect(0, y, 1024, rh);
      g.fillStyle = 'rgba(176,140,98,0.45)'; g.fillRect(0, y, 1024, 3);
      var off = (i * 197) % 1024;
      g.fillStyle = 'rgba(176,140,98,0.38)'; g.fillRect(off, y, 3, rh); g.fillRect((off + 512) % 1024, y, 3, rh);
      g.strokeStyle = 'rgba(170,130,85,0.16)'; g.lineWidth = 1;
      for (var k = 0; k < 6; k++) {
        g.beginPath();
        var yy = y + 10 + k * rh / 6.5;
        g.moveTo(0, yy);
        for (var x = 0; x <= 1024; x += 32) g.lineTo(x, yy + Math.sin((x + i * 40) / 70) * 2.2);
        g.stroke();
      }
    }
    var t = new THREE.CanvasTexture(c);
    t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8;
    return t;
  }
  function rlWallpaperTexture(THREE) {
    var c = document.createElement('canvas'); c.width = 512; c.height = 512;
    var g = c.getContext('2d');
    g.fillStyle = '#fbf5e9'; g.fillRect(0, 0, 512, 512);
    g.fillStyle = '#f3ead9';
    for (var x = 0; x < 512; x += 32) g.fillRect(x, 0, 12, 512);
    g.fillStyle = 'rgba(226,211,186,0.45)';
    for (var xx = 0; xx < 512; xx += 32) g.fillRect(xx, 0, 2, 512);
    var t = new THREE.CanvasTexture(c);
    t.colorSpace = THREE.SRGBColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8;
    return t;
  }

  /* ---------- 场景搭建 ---------- */
  function buildWorld(THREE, level, result, build) {
    var rows = level.map, H = rows.length, W = rows[0].length;
    var cx = W * CS / 2, cz = H * CS / 2;
    function X(gx) { return gx * CS - cx; }
    function Z(gy) { return gy * CS - cz; }
    function mat(c, o) { return new THREE.MeshStandardMaterial(Object.assign({ color: c, roughness: 0.86, metalness: 0.02 }, o || {})); }
    function box(x0, y0, w, h, d, yBase, m, opt) {
      var g = new THREE.BoxGeometry(w, h, d);
      var mesh = new THREE.Mesh(g, m);
      mesh.position.set(x0, yBase + h / 2, y0);
      mesh.castShadow = !(opt && opt.noCast); mesh.receiveShadow = true;
      scene.add(mesh);
      return mesh;
    }
    function rectBox(r, h, yBase, color, opt) {
      var mm = (opt && opt.mat && opt.mat.isMaterial) ? opt.mat : mat(color, opt && opt.mat);
      return box(X(r.x + r.w / 2), Z(r.y + r.h / 2), r.w * CS - 0.004, h, r.h * CS - 0.004, yBase, mm, opt);
    }

    var groups = { props: [] };   // 可被 GLB 替换的道具槽位
    var bedroomTheme = level.id === 'bedroom';   // 床底迷城：木地板 + 壁纸墙（R8 卧室主题）

    /* 地面 */
    var floorY = 0;
    var groundMat = mat(0xf3efe4, { roughness: 0.95 });
    if (bedroomTheme) {
      var pt = rlPlankTexture(THREE);
      pt.repeat.set((W * CS + 1.2) / 1.9, (H * CS + 1.2) / 1.9);
      groundMat = new THREE.MeshStandardMaterial({ map: pt, roughness: 0.82 });
    }
    var ground = new THREE.Mesh(new THREE.PlaneGeometry(W * CS + 1.2, H * CS + 1.2), groundMat);
    ground.rotation.x = -Math.PI / 2; ground.position.set(0, floorY, 0); ground.receiveShadow = true; scene.add(ground);
    var skirt = new THREE.Mesh(new THREE.BoxGeometry(W * CS + 0.5, 0.05, H * CS + 0.5), mat(bedroomTheme ? 0xfbf8f2 : 0xd7d2c4));
    skirt.position.set(0, -0.03, 0); skirt.receiveShadow = true; scene.add(skirt);

    /* 墙体（1.5m 剖切墙，便于俯视观察室内）；卧室主题换成条纹壁纸 + 木色盖条 */
    (function () {
      var WH = 1.25;
      var wallMap = null, mCapCol = 0x8fa39b;
      if (bedroomTheme) { wallMap = rlWallpaperTexture(THREE); wallMap.repeat.set(6, 1.25); mCapCol = 0xcfa87f; }
      mergeRects(rows, function (c) { return c === '#'; }).forEach(function (r) {
        var wm = wallMap ? new THREE.MeshStandardMaterial({ map: wallMap, roughness: 0.94 }) : mat(0xdfe6e2, { roughness: 0.92 });
        rectBox(r, WH, 0, bedroomTheme ? 0xfbf5e9 : 0xdfe6e2, { mat: wm });
        rectBox({ x: r.x, y: r.y, w: r.w, h: r.h }, 0.03, WH, mCapCol);
      });
    })();

    /* 普通家具 T */
    mergeRects(rows, function (c) { return c === 'T'; }).forEach(function (r) {
      var area = r.w * r.h;
      var h = area <= 2 ? 0.42 : (area <= 6 ? 0.62 : 0.74);
      var slot = { kind: area <= 2 ? 'chair' : 'table', cells: area, x: X(r.x + r.w / 2), z: Z(r.y + r.h / 2), w: r.w * CS, d: r.h * CS, h: h, tmp: [] };
      var m1 = box(X(r.x + r.w / 2), Z(r.y + r.h / 2), r.w * CS - 0.02, h - 0.04, r.h * CS - 0.02, 0.04, mat(0xb9906c));
      var m2 = box(X(r.x + r.w / 2), Z(r.y + r.h / 2), r.w * CS - 0.006, 0.045, r.h * CS - 0.006, h - 0.045, mat(0xa07654));
      slot.tmp.push(m1, m2);
      // 四角桌腿
      [[r.x + 0.12, r.y + 0.12], [r.x + r.w - 0.12, r.y + 0.12], [r.x + 0.12, r.y + r.h - 0.12], [r.x + r.w - 0.12, r.y + r.h - 0.12]].forEach(function (p) {
        slot.tmp.push(box(X(p[0]), Z(p[1]), 0.05, 0.04, 0.05, 0, mat(0x7a5d45)));
      });
      groups.props.push(slot);
    });

    /* 净高家具：u = 床（净高 12cm）、U = 沙发（净高 10cm） */
    var CLEAR = { u: 0.12, U: 0.10 };
    ['u', 'U'].forEach(function (ch) {
      mergeRects(rows, function (c) { return c === ch; }).forEach(function (r) {
        var clr = CLEAR[ch];
        var isBed = ch === 'u';
        var x0 = X(r.x + r.w / 2), z0 = Z(r.y + r.h / 2), w = r.w * CS, d = r.h * CS;
        var slot = { kind: isBed ? 'bed' : 'sofa', x: x0, z: z0, w: w, d: d, h: isBed ? 0.48 : 0.46, tmp: [], clr: clr };
        // 四角支脚（中间留空 = 机器人可钻入的净高空间）
        var lx = Math.max(0.03, Math.min(0.05, w * 0.12)), lz = Math.max(0.03, Math.min(0.05, d * 0.12));
        [[-1, -1], [1, -1], [-1, 1], [1, 1]].forEach(function (s) {
          slot.tmp.push(box(x0 + s[0] * (w / 2 - lx / 2 - 0.01), z0 + s[1] * (d / 2 - lz / 2 - 0.01), lx, clr, lz, 0, mat(0x6f5a48)));
        });
        // 床垫 / 坐垫
        var topMat = isBed ? mat(0x9db4cf) : mat(0x9fb0c0);
        slot.tmp.push(box(x0, z0, w - 0.02, 0.2, d - 0.02, clr + 0.02, topMat));
        if (isBed) {
          slot.tmp.push(box(x0, z0 - d / 2 + 0.14, Math.min(0.36, w - 0.16), 0.06, 0.16, clr + 0.22, mat(0xf2f4f6)));
        } else {
          // 靠背：沿长边（朝向离墙近的一侧）
          var alongX = w >= d;
          var back = box(x0, z0 - (alongX ? d / 2 - 0.06 : 0), alongX ? w - 0.02 : 0.12, 0.26, alongX ? 0.12 : d - 0.02, clr + 0.2, mat(0x8c9dae));
          slot.tmp.push(back);
        }
        groups.props.push(slot);
      });
    });

    /* 门槛 = (2cm) / 高门槛 ^ (3cm) */
    mergeRects(rows, function (c) { return c === '='; }).forEach(function (r) { rectBox(r, 0.02, 0, 0xe09a3e, { mat: { color: 0xe09a3e, roughness: 0.7 } }); });
    mergeRects(rows, function (c) { return c === '^'; }).forEach(function (r) { rectBox(r, 0.03, 0, 0xc0501f, { mat: { color: 0xc0501f, roughness: 0.7 } }); });
    /* 楼梯口 X（深色洞口 + 斜向扶手条） */
    mergeRects(rows, function (c) { return c === 'X'; }).forEach(function (r) {
      rectBox(r, 0.006, 0, 0x1d2228, { mat: { color: 0x1d2228, roughness: 1 }, noCast: true });
      rectBox({ x: r.x + 0.02, y: r.y + 0.02, w: r.w - 0.04, h: r.h - 0.04 }, 0.012, 0.0, 0x30363f, { mat: { color: 0x30363f, roughness: 1 }, noCast: true });
    });
    /* 地毯 C（1.2cm）/ 长毛地毯 c（3.2cm 蓬松） */
    mergeRects(rows, function (c) { return c === 'C'; }).forEach(function (r) { rectBox(r, 0.012, 0, 0xd8c6a2, { mat: { color: 0xd8c6a2, roughness: 1 }, noCast: true }); });
    mergeRects(rows, function (c) { return c === 'c'; }).forEach(function (r) {
      rectBox(r, 0.032, 0, 0xdca8c8, { mat: { color: 0xdca8c8, roughness: 1 }, noCast: true });
      rectBox(r, 0.01, 0.032, 0xe7bdd6, { mat: { color: 0xe7bdd6, roughness: 1 }, noCast: true });
    });
    /* 线缆 / 拖鞋 L：按格子散落 */
    var cableGeo = new THREE.CylinderGeometry(0.052, 0.052, 0.014, 18);
    var cableMat = mat(0x3f6b5c, { roughness: 0.6 });
    var slipperMat = mat(0x5f8d7a, { roughness: 0.9 });
    var slipperGeo = new THREE.BoxGeometry(0.075, 0.035, 0.135);
    for (var y = 0; y < H; y++) {
      for (var x = 0; x < W; x++) {
        if (rows[y][x] !== 'L') continue;
        var hsh = rrHash(x, y);
        var px = X(x + 0.5), pz = Z(y + 0.5);
        if (hsh < 0.5) {
          var c1 = new THREE.Mesh(cableGeo, cableMat); c1.position.set(px, 0.008, pz); c1.castShadow = true; scene.add(c1);
          var c2 = new THREE.Mesh(cableGeo, cableMat); c2.position.set(px + 0.07, 0.008, pz + 0.03); c2.scale.set(0.8, 1, 0.8); c2.castShadow = true; scene.add(c2);
          var c3 = new THREE.Mesh(cableGeo, cableMat); c3.position.set(px - 0.06, 0.008, pz - 0.04); c3.scale.set(0.7, 1, 0.7); c3.castShadow = true; scene.add(c3);
        } else {
          var s1 = new THREE.Mesh(slipperGeo, slipperMat); s1.position.set(px, 0.018, pz); s1.rotation.y = hsh * 6.28; s1.castShadow = true; scene.add(s1);
        }
      }
    }

    /* 充电座 D */
    var dock = result && result.dock ? result.dock : { x: -cx + CS, y: -cz + CS };
    var dg = new THREE.Group();
    var dPlate = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.02, 0.22), mat(0x39424c)); dPlate.position.y = 0.01; dPlate.receiveShadow = true;
    var dBody = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.16, 0.07), mat(0x2f3740)); dBody.position.set(0, 0.1, -0.08);
    var dLed = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.02, 0.012), new THREE.MeshStandardMaterial({ color: 0x5fe0b0, emissive: 0x2fbf8f, emissiveIntensity: 0.9 }));
    dLed.position.set(0, 0.13, -0.04);
    dPlate.castShadow = dBody.castShadow = true;
    dg.add(dPlate, dBody, dLed);
    dg.position.set(dock.x - cx, 0, dock.y - cz);
    scene.add(dg);

    /* 灰尘（未扫的可清理灰点）与已扫高亮地砖 */
    var dirtCells = [];
    for (y = 0; y < H; y++) for (x = 0; x < W; x++) if (DIRT_CH[rows[y][x]]) dirtCells.push(y * W + x);
    var trace = (result && result.trace) || [];
    var R = Math.max(0.14, ((result && result.cfg && result.cfg.cleanRadius) || 0.55) * 0.94);
    var firstReach = new Map();   // cellIdx → trace idx
    for (var i = 0; i < dirtCells.length; i++) {
      var ci = dirtCells[i], gx = ci % W, gy = (ci / W) | 0;
      var mx = (gx + 0.5) * CS, mz = (gy + 0.5) * CS;
      for (var ti = 0; ti < trace.length; ti++) {
        var dx = trace[ti].x - mx, dz = trace[ti].y - mz;
        if (dx * dx + dz * dz <= R * R) { firstReach.set(ci, ti); break; }
      }
    }
    var dustGeo = new THREE.CylinderGeometry(0.03, 0.034, 0.006, 10);
    var dustMat = new THREE.MeshStandardMaterial({ color: DUST_COL, roughness: 1 });
    var dust = new THREE.InstancedMesh(dustGeo, dustMat, dirtCells.length);
    dust.frustumCulled = false;
    var tiles = [];
    dirtCells.forEach(function (ci) { var v = firstReach.get(ci); if (v != null) tiles.push({ ci: ci, ti: v }); });
    var tileGeo = new THREE.BoxGeometry(CS - 0.004, 0.004, CS - 0.004);
    var tileMat = new THREE.MeshStandardMaterial({ color: CLEAN_COL, roughness: 0.9, transparent: true, opacity: 0.92 });
    var tileMesh = new THREE.InstancedMesh(tileGeo, tileMat, Math.max(1, tiles.length));
    tileMesh.frustumCulled = false; tileMesh.receiveShadow = true;
    var dum = new THREE.Object3D();
    var dustMap = new Map();   // cellIdx → instance idx
    dirtCells.forEach(function (ci, k) {
      var gx = ci % W, gy = (ci / W) | 0;
      dum.position.set(X(gx + 0.5), 0.008, Z(gy + 0.5)); dum.rotation.set(0, rrHash(gx, gy) * 3, 0); dum.scale.set(1, 1, 1); dum.updateMatrix();
      dust.setMatrixAt(k, dum.matrix);
      dustMap.set(ci, k);
    });
    dust.instanceMatrix.needsUpdate = true;
    scene.add(dust);
    var tileMap = new Map();   // cellIdx → tile instance idx
    for (i = 0; i < tileMesh.count; i++) {
      if (i < tiles.length) {
        var tci = tiles[i].ci, tgx = tci % W, tgy = (tci / W) | 0;
        dum.position.set(X(tgx + 0.5), 0.005, Z(tgy + 0.5)); dum.rotation.set(0, 0, 0); dum.scale.set(0, 0, 0); dum.updateMatrix();
        tileMap.set(tci, i);
      } else { dum.position.set(0, -10, 0); dum.scale.set(0, 0, 0); dum.updateMatrix(); }
      tileMesh.setMatrixAt(i, dum.matrix);
    }
    tileMesh.instanceMatrix.needsUpdate = true;
    scene.add(tileMesh);

    /* 按轨迹索引分桶：到达该采样点时哪些格子算“扫到了” */
    var buckets = [];
    tiles.forEach(function (t) {
      var a = buckets[t.ti] || (buckets[t.ti] = []); a.push(t.ci);
    });
    /* 没被任何采样点覆盖的可清理格（主要是脏灰区/进不去的格）不再隐藏 */
    var dustTotal = dustMap.size;

    /* 机器人模型 */
    var robot = makeRobotMesh(THREE, build || {});
    scene.add(robot);

    return { W: W, H: H, cx: cx, cz: cz, robot: robot, trace: trace, buckets: buckets, dust: dust, dustMap: dustMap,
      tileMesh: tileMesh, tileMap: tileMap, dustTotal: dustTotal, tiles: tiles, props: groups.props, dock: dg };
  }

  function makeRobotMesh(THREE, build) {
    var g = new THREE.Group();
    var body = build.body || { shape: 'disc', H: 0.096, tower: true };
    var shape = body.shape || 'disc', BH = body.H || 0.096;
    var sensors = build.sensors || [];
    function has(id) { return sensors.some(function (s) { return s && s.id === id; }); }
    var mWhite = new THREE.MeshStandardMaterial({ color: 0xf5f7f9, roughness: 0.45, metalness: 0.05 });
    var mDark = new THREE.MeshStandardMaterial({ color: 0x2b323a, roughness: 0.7 });
    var mAcc = new THREE.MeshStandardMaterial({ color: 0xe8590c, roughness: 0.6 });
    var mTeal = new THREE.MeshStandardMaterial({ color: 0x63d6b4, roughness: 0.5, emissive: 0x1f7a62, emissiveIntensity: 0.35 });
    var r = 0.175, top = BH;
    var shell;
    if (shape === 'disc' || shape === 'low') {
      r = shape === 'low' ? 0.165 : 0.175;
      shell = new THREE.Mesh(new THREE.CylinderGeometry(r, r + 0.006, BH - 0.022, 40), mWhite);
      shell.position.y = 0.022 + (BH - 0.022) / 2;
      var sk = new THREE.Mesh(new THREE.CylinderGeometry(r + 0.008, r + 0.008, 0.024, 40), mDark); sk.position.y = 0.012;
      g.add(sk);
    } else {
      var bw = 0.34, bd = shape === 'rect' ? 0.30 : 0.34;
      shell = new THREE.Mesh(new THREE.BoxGeometry(bw, BH - 0.022, bd), mWhite);
      shell.position.y = 0.022 + (BH - 0.022) / 2;
      var sk2 = new THREE.Mesh(new THREE.BoxGeometry(bw + 0.016, 0.024, bd + 0.016), mDark); sk2.position.y = 0.012;
      g.add(sk2); r = Math.min(bw, bd) / 2;
    }
    shell.castShadow = true; shell.receiveShadow = true; g.add(shell);
    // 顶盖饰环
    var lid = new THREE.Mesh(new THREE.CylinderGeometry(r * 0.42, r * 0.42, 0.006, 28), new THREE.MeshStandardMaterial({ color: 0xe9eef2, roughness: 0.35 }));
    lid.position.y = BH + 0.003; g.add(lid);
    // 轮子（两侧深色轮）
    [-1, 1].forEach(function (s) {
      var wh = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 0.03, 18), mDark);
      wh.rotation.z = Math.PI / 2; wh.position.set(s * (shape === 'disc' || shape === 'low' ? r - 0.01 : 0.155), 0.032, -0.03);
      g.add(wh);
    });
    // 激光雷达塔
    if (has('sensor-lidar') && body.tower !== false) {
      var tower = new THREE.Mesh(new THREE.CylinderGeometry(0.046, 0.05, 0.036, 24), mDark);
      tower.position.set(0, BH + 0.02, 0.02); tower.castShadow = true; g.add(tower);
      var band = new THREE.Mesh(new THREE.CylinderGeometry(0.047, 0.047, 0.012, 24), mTeal);
      band.position.set(0, BH + 0.028, 0.02); g.add(band);
    }
    // 前向摄像头
    if (has('sensor-camera')) {
      var cam = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.026, 0.03), mDark); cam.position.set(0, BH * 0.62, r - 0.002); g.add(cam);
    }
    // 车头指示（橙色条）
    var nose = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.012, 0.012), mAcc); nose.position.set(0, BH * 0.5, r + 0.006); g.add(nose);
    g.traverse(function (o) { if (o.isMesh) { o.castShadow = true; } });
    return g;
  }

  /* ---------- 可选 GLB 道具（P4 资产管线生成，HTTP 下加载） ---------- */
  function tryLoadProps(THREE, world) {
    if (!window.RL_PROPS || !/^https?:/.test(location.protocol)) return;
    var Loader = window.RL3DLIB.GLTFLoader;
    if (!Loader) return;
    var loader = new Loader();
    var cache = {};
    world.props.forEach(function (slot) {
      // 槽位 → GLB 种类：小块桌子换小茶几、大块桌子换大茶几、靠墙长条台面换三斗矮柜（R8）
      var kind = slot.kind;
      if (kind === 'table') {
        if (slot.cells >= 14 && Math.min(slot.w, slot.d) <= 0.5) kind = 'sideboard';
        else if (slot.cells <= 6) kind = 'table_small';
      }
      var url = window.RL_PROPS[kind];
      if (!url) return;
      function place(gltf) {
        var src = gltf.scene || gltf.scenes[0];
        var obj = src.clone(true);
        var bb = new THREE.Box3().setFromObject(obj);
        var sz = bb.getSize(new THREE.Vector3());
        if (!sz.x || !sz.z) return;
        // 朝向对齐：占位槽位长边沿 X，GLB 长边若沿 Z 则转 90°
        if ((slot.w > slot.d) !== (sz.x > sz.z)) { obj.rotation.y = Math.PI / 2; bb.setFromObject(obj); sz = bb.getSize(new THREE.Vector3()); }
        var s = Math.min(slot.w / sz.x, slot.d / sz.z);
        obj.scale.setScalar(s);
        bb.setFromObject(obj); var c = bb.getCenter(new THREE.Vector3());
        obj.position.set(slot.x - c.x, -bb.min.y, slot.z - c.z);
        obj.traverse(function (o) { if (o.isMesh) { o.castShadow = true; o.receiveShadow = true; } });
        scene.add(obj);
        (slot.tmp || []).forEach(function (m) { scene.remove(m); });
      }
      if (cache[url]) cache[url].then(place).catch(function () {});
      else cache[url] = new Promise(function (res, rej) { loader.load(url, res, undefined, rej); });
      cache[url].then(place).catch(function () {});
    });
  }

  /* ---------- 浮层 DOM ---------- */
  function ensureDom() {
    if (root) return;
    var style = document.createElement('style');
    style.id = 's3d-style';
    style.textContent = [
      '#s3d{position:fixed;inset:0;z-index:90;background:rgba(16,26,24,.55);display:flex;align-items:center;justify-content:center;}',
      '#s3d .s3d-box{width:min(1120px,94vw);height:min(720px,90vh);background:#f6faf7;border-radius:18px;box-shadow:0 24px 70px rgba(0,0,0,.35);display:flex;flex-direction:column;overflow:hidden;}',
      '#s3d .s3d-head{display:flex;align-items:center;gap:12px;padding:12px 18px;border-bottom:1px solid #e2ece7;}',
      '#s3d .s3d-head b{font-size:16px;color:#1f3a33;} #s3d .s3d-head .s3d-sub{font-size:12px;color:#6b7f78;flex:1;}',
      '#s3d .s3d-chip{font-size:12px;background:#e8f4ef;color:#1f6b58;border-radius:99px;padding:3px 10px;font-weight:600;}',
      '#s3d .s3d-chip.bad{background:#fdeceb;color:#b3261e;}',
      '#s3d #s3d-close{border:0;background:#e8590c;color:#fff;font-weight:700;border-radius:10px;padding:7px 16px;cursor:pointer;}',
      '#s3d .s3d-stage{position:relative;flex:1;min-height:0;background:radial-gradient(circle at 50% 35%,#ffffff 0%,#e9f2ee 70%);}',
      '#s3d canvas{display:block;width:100%;height:100%;}',
      '#s3d .s3d-legend{position:absolute;left:12px;top:10px;background:rgba(255,255,255,.86);border-radius:10px;padding:6px 10px;font-size:11px;color:#33473f;display:flex;gap:10px;flex-wrap:wrap;max-width:70%;line-height:1.5;}',
      '#s3d .s3d-legend i{display:inline-block;width:9px;height:9px;border-radius:2px;margin-right:4px;vertical-align:-1px;}',
      '#s3d .s3d-hint{position:absolute;right:12px;top:10px;background:rgba(255,255,255,.82);border-radius:10px;padding:5px 10px;font-size:11px;color:#5a6f67;}',
      '#s3d .s3d-bar{display:flex;align-items:center;gap:10px;padding:10px 16px;border-top:1px solid #e2ece7;background:#fbfdfc;}',
      '#s3d .s3d-bar button{border:1px solid #cfe0d9;background:#fff;border-radius:9px;padding:6px 12px;font-size:13px;cursor:pointer;color:#1f3a33;font-weight:600;}',
      '#s3d .s3d-bar button.on{background:#1f7a62;color:#fff;border-color:#1f7a62;}',
      '#s3d .s3d-bar input[type=range]{flex:1;accent-color:#1f7a62;}',
      '#s3d .s3d-bar select{border:1px solid #cfe0d9;border-radius:8px;padding:5px 6px;font-size:12px;background:#fff;color:#1f3a33;}',
      '#s3d .s3d-clock{font-variant-numeric:tabular-nums;font-size:12px;color:#4d635b;min-width:150px;text-align:right;}'
    ].join('\n');
    document.head.appendChild(style);
    root = document.createElement('div');
    root.id = 's3d';
    root.innerHTML =
      '<div class="s3d-box">' +
        '<div class="s3d-head"><b id="s3d-title">3D 空间回放</b><span class="s3d-sub" id="s3d-sub"></span>' +
          '<span class="s3d-chip" id="s3d-cov"></span><span class="s3d-chip" id="s3d-time"></span><span class="s3d-chip" id="s3d-hit"></span>' +
          '<button id="s3d-close">关闭</button></div>' +
        '<div class="s3d-stage"><canvas id="s3d-canvas"></canvas>' +
          '<div class="s3d-legend"><span><i style="background:#dfe6e2;border:1px solid #9fb3aa"></i>墙</span><span><i style="background:#b9906c"></i>家具</span>' +
          '<span><i style="background:#9db4cf"></i>床(净高12cm)</span><span><i style="background:#9fb0c0"></i>沙发(净高10cm)</span>' +
          '<span><i style="background:#e09a3e"></i>门槛2cm</span><span><i style="background:#c0501f"></i>高槛3cm</span><span><i style="background:#1d2228"></i>楼梯口</span>' +
          '<span><i style="background:#d8c6a2"></i>地毯</span><span><i style="background:#dca8c8"></i>长毛毯</span><span><i style="background:#5f8d7a"></i>线缆/拖鞋</span>' +
          '<span><i style="background:#cbb28e;border-radius:99px"></i>灰尘</span><span><i style="background:#bfe9d8"></i>已清扫</span></div>' +
          '<div class="s3d-hint">拖动旋转 · 滚轮缩放 · 双击复位视角</div>' +
        '</div>' +
        '<div class="s3d-bar">' +
          '<button id="s3d-play" class="on">⏸ 暂停</button>' +
          '<input id="s3d-seek" type="range" min="0" max="1000" value="0" step="1">' +
          '<select id="s3d-speed"><option value="0.5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option><option value="8">8×</option></select>' +
          '<button id="s3d-follow">🎯 跟随</button>' +
          '<button id="s3d-reset">↺ 视角</button>' +
          '<span class="s3d-clock" id="s3d-clock">t = 0s · 已扫 0%</span>' +
        '</div>' +
      '</div>';
    document.body.appendChild(root);
    root.addEventListener('mousedown', function (e) { if (e.target === root) close(); });
    root.querySelector('#s3d-close').addEventListener('click', close);
  }

  /* ---------- 轨道相机 ---------- */
  function orbitCam() {
    var o = st.orbit;
    var cp = Math.cos(o.phi), sp = Math.sin(o.phi);
    camera.position.set(o.tx + o.dist * cp * Math.sin(o.theta), o.dist * sp + 0.25, o.tz + o.dist * cp * Math.cos(o.theta));
    camera.lookAt(o.tx, 0.25, o.tz);
  }

  /* ---------- 打开 / 关闭 ---------- */
  function open(level, result, build) {
    var L = window.RL3DLIB;
    if (!L || !L.THREE || !result) return;
    close();
    ensureDom();
    var THREE = L.THREE;
    root.style.display = 'flex';
    var cv = root.querySelector('#s3d-canvas');
    renderer = new THREE.WebGLRenderer({ canvas: cv, antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    scene = new THREE.Scene();
    camera = new THREE.PerspectiveCamera(42, 16 / 9, 0.05, 80);
    scene.add(new THREE.HemisphereLight(0xffffff, 0xb9c9c1, 1.05));
    var dl = new THREE.DirectionalLight(0xfff2dc, 1.65);
    dl.position.set(4.5, 8, 3.5); dl.castShadow = true;
    dl.shadow.mapSize.set(1024, 1024); dl.shadow.bias = -0.0006;
    var sc = dl.shadow.camera; sc.left = -6; sc.right = 6; sc.top = 6; sc.bottom = -6; sc.near = 0.5; sc.far = 22;
    scene.add(dl);
    var fill = new THREE.DirectionalLight(0xbfd8ff, 0.45); fill.position.set(-5, 4, -4); scene.add(fill);

    var world = buildWorld(THREE, level, result, build);
    tryLoadProps(THREE, world);
    st = { world: world, level: level, result: result, playing: true, speed: 1, idx: 0, idxFloat: 0, follow: false,
      orbit: null, drag: null, t0: 0, lastTs: 0, revealed: 0 };
    var span = Math.max(world.W, world.H) * CS;
    st.orbit = { theta: 0.62, phi: 0.92, dist: span * 1.02, tx: 0, tz: 0 };

    // 标题与数值
    root.querySelector('#s3d-title').textContent = '3D 空间回放 · ' + level.name;
    var sub = '机器人：' + ((build && build.body && build.body.name) || '圆盘标准机') +
      ' · 整机有效高 ' + ((window.RL_DATA && window.RL_DATA.effHeight) ? (Math.round(window.RL_DATA.effHeight(build) * 1000) / 10) : '-') + ' cm' +
      (build && build.wheel ? ' · ' + build.wheel.name : '') + ' · 采样点 ' + world.trace.length + ' 个';
    root.querySelector('#s3d-sub').textContent = sub;
    root.querySelector('#s3d-cov').textContent = '覆盖 ' + result.coverage + '%';
    root.querySelector('#s3d-cov').className = 's3d-chip' + (result.success ? '' : ' bad');
    root.querySelector('#s3d-time').textContent = '用时 ' + result.time + ' s';
    root.querySelector('#s3d-hit').textContent = '碰撞 ' + result.collisions + ' 次';

    // 每个采样点新扫到的格子列表
    var buckets = world.buckets;
    for (var i = 0; i < buckets.length; i++) if (!buckets[i]) buckets[i] = [];

    // 交互
    var seek = root.querySelector('#s3d-seek'), play = root.querySelector('#s3d-play');
    var speedSel = root.querySelector('#s3d-speed'), followBtn = root.querySelector('#s3d-follow');
    st.ui = { seek: seek, play: play, speed: speedSel, follow: followBtn, clock: root.querySelector('#s3d-clock') };
    play.onclick = function () { st.playing = !st.playing; if (st.playing && st.idx >= world.trace.length - 1) { resetReveal(); st.idxFloat = 0; st.idx = 0; } play.textContent = st.playing ? '⏸ 暂停' : '▶ 播放'; play.classList.toggle('on', st.playing); };
    seek.oninput = function () { setIdx(Math.round(seek.value / 1000 * (world.trace.length - 1))); };
    speedSel.onchange = function () { st.speed = parseFloat(speedSel.value) || 1; };
    followBtn.onclick = function () { st.follow = !st.follow; followBtn.classList.toggle('on', st.follow); };
    root.querySelector('#s3d-reset').onclick = function () { st.orbit.theta = 0.62; st.orbit.phi = 0.92; st.orbit.dist = span * 1.02; st.orbit.tx = 0; st.orbit.tz = 0; };
    cv.ondblclick = function () { root.querySelector('#s3d-reset').onclick(); };
    cv.onpointerdown = function (e) { st.drag = { x: e.clientX, y: e.clientY }; cv.setPointerCapture(e.pointerId); };
    cv.onpointermove = function (e) {
      if (!st.drag) return;
      var dx = e.clientX - st.drag.x, dy = e.clientY - st.drag.y;
      st.drag.x = e.clientX; st.drag.y = e.clientY;
      st.orbit.theta -= dx * 0.006; st.orbit.phi = Math.max(0.22, Math.min(1.45, st.orbit.phi + dy * 0.005));
    };
    cv.onpointerup = cv.onpointercancel = function () { st.drag = null; };
    cv.onwheel = function (e) { e.preventDefault(); st.orbit.dist = Math.max(1.2, Math.min(span * 2.6, st.orbit.dist * Math.exp(e.deltaY * 0.0012))); };
    st.onKey = function (e) { if (e.key === 'Escape') close(); };
    window.addEventListener('keydown', st.onKey);
    play.textContent = '⏸ 暂停'; play.classList.add('on');
    followBtn.classList.remove('on'); speedSel.value = '1'; seek.value = 0;

    resize();
    st.lastTs = performance.now();
    raf = requestAnimationFrame(tick);
    if (window.RLS3_ONOPEN) window.RLS3_ONOPEN();
  }

  function resize() {
    if (!renderer || !root) return;
    var stage = root.querySelector('.s3d-stage');
    var w = stage.clientWidth, h = stage.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h; camera.updateProjectionMatrix();
  }

  function resetReveal() {
    var world = st.world, dum = new (window.RL3DLIB.THREE.Object3D)();
    var THREE = window.RL3DLIB.THREE;
    world.tiles.forEach(function (t) {
      var ti = world.tileMap.get(t.ci);
      if (ti == null) return;
      var gx = t.ci % world.W, gy = (t.ci / world.W) | 0;
      dum.position.set(gx * CS - world.cx + CS / 2, 0.005, gy * CS - world.cz + CS / 2);
      dum.rotation.set(0, 0, 0); dum.scale.set(0, 0, 0); dum.updateMatrix();
      world.tileMesh.setMatrixAt(ti, dum.matrix);
    });
    // 恢复所有灰尘
    var dm = world.dustMap;
    dm.forEach(function (k, ci) {
      var gx = ci % world.W, gy = (ci / world.W) | 0;
      dum.position.set(gx * CS - world.cx + CS / 2, 0.008, gy * CS - world.cz + CS / 2);
      dum.rotation.set(0, rrHash(gx, gy) * 3, 0); dum.scale.set(1, 1, 1); dum.updateMatrix();
      world.dust.setMatrixAt(k, dum.matrix);
    });
    world.dust.instanceMatrix.needsUpdate = true;
    world.tileMesh.instanceMatrix.needsUpdate = true;
    st.revealed = 0; st.idx = 0; st.idxFloat = 0; st.revealCount = 0;
  }

  /* 把 0..idx 的推进结果应用到灰尘 / 高亮 */
  function advanceReveal(idx, backwards) {
    var world = st.world, THREE = window.RL3DLIB.THREE;
    var dum = new THREE.Object3D();
    if (backwards) { resetReveal(); backwards = false; }
    for (var i = st.revealed; i <= idx && i < world.buckets.length; i++) {
      var list = world.buckets[i];
      for (var j = 0; j < list.length; j++) {
        var ci = list[j], gx = ci % world.W, gy = (ci / world.W) | 0;
        var k = world.dustMap.get(ci);
        if (k != null) {
          dum.position.set(0, -10, 0); dum.rotation.set(0, 0, 0); dum.scale.set(0, 0, 0); dum.updateMatrix();
          world.dust.setMatrixAt(k, dum.matrix);
        }
        var ti = world.tileMap.get(ci);
        if (ti != null) {
          dum.position.set(gx * CS - world.cx + CS / 2, 0.005, gy * CS - world.cz + CS / 2);
          dum.rotation.set(0, 0, 0); dum.scale.set(1, 1, 1); dum.updateMatrix();
          world.tileMesh.setMatrixAt(ti, dum.matrix);
          st.revealCount = (st.revealCount || 0) + 1;
        }
      }
    }
    if (idx >= st.revealed) {
      world.dust.instanceMatrix.needsUpdate = true; world.tileMesh.instanceMatrix.needsUpdate = true;
      st.revealed = idx + 1;
    }
  }

  function setIdx(idx) {
    var world = st.world, n = world.trace.length;
    idx = Math.max(0, Math.min(n - 1, idx));
    if (idx < st.idx) resetReveal();
    st.idxFloat = idx;
    advanceReveal(idx);
    st.idx = idx;
  }

  function tick(ts) {
    if (!st || !renderer) return;
    raf = requestAnimationFrame(tick);
    var dt = Math.min(0.05, (ts - st.lastTs) / 1000 || 0.016);
    st.lastTs = ts;
    var world = st.world, trace = world.trace, n = trace.length;
    if (st.playing && n > 1) {
      var dur = Math.min(40, Math.max(6, result_dur(st.result, n)));   // 整段回放秒数
      var perSec = (n - 1) / dur * st.speed;
      st.idxFloat = Math.min(n - 1, st.idxFloat + dt * perSec);
      setIdx(Math.floor(st.idxFloat));
    }
    // 机器人位姿
    if (n > 1) {
      var i0 = Math.min(n - 2, Math.floor(st.idxFloat)), f = Math.max(0, Math.min(1, st.idxFloat - i0));
      var p0 = trace[i0], p1 = trace[i0 + 1];
      var wx = (p0.x + (p1.x - p0.x) * f) - world.cx, wz = (p0.y + (p1.y - p0.y) * f) - world.cz;
      var dx = p1.x - p0.x, dz = p1.y - p0.y;
      if (dx * dx + dz * dz > 1e-8) st.heading = Math.atan2(dx, dz);
      world.robot.position.set(wx, 0, wz);
      if (st.heading != null) world.robot.rotation.y = st.heading;
    } else if (n === 1) {
      world.robot.position.set(trace[0].x - world.cx, 0, trace[0].y - world.cz);
    }
    if (st.follow && n > 1) {
      st.orbit.tx += (world.robot.position.x - st.orbit.tx) * Math.min(1, dt * 4);
      st.orbit.tz += (world.robot.position.z - st.orbit.tz) * Math.min(1, dt * 4);
    }
    orbitCam();
    // 进度条与时钟
    if (st.ui) {
      var p = n > 1 ? st.idxFloat / (n - 1) : 0;
      if (document.activeElement !== st.ui.seek) st.ui.seek.value = Math.round(p * 1000);
      var tNow = n > 1 ? trace[st.idx].t : 0;
      var tileTotal = Math.max(1, world.tiles.length);
      var rc = Math.min(tileTotal, st.revealCount || 0);
      st.ui.clock.textContent = 't = ' + Math.round(tNow) + ' s · 已扫 ' + rc + '/' + world.dustTotal + ' 格（' + Math.round(rc / Math.max(1, world.dustTotal) * 100) + '%）';
    }
    renderer.render(scene, camera);
  }
  function result_dur(r, n) { return 18; }

  function close() {
    window.removeEventListener('keydown', st && st.onKey);
    if (raf) cancelAnimationFrame(raf);
    raf = 0; st = null;
    if (renderer) { try { renderer.dispose(); } catch (e) {} renderer = null; }
    scene = null; camera = null;
    if (root) root.style.display = 'none';
  }

  window.RLS3 = { open: open, close: close, active: function () { return !!st; } };
  window.addEventListener('resize', function () { if (st) resize(); });
})();