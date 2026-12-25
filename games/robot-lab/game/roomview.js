/* ============================================================
 * roomview.js —— 游戏内「3D 卧室样板间」浮层（R8）
 * 把 room_scene 的 20 件卧室 GLB（Gemini 成品场景 → 拆件 → Blender 逐件建模 → 摆回原样）
 * 装进游戏：程序化房间壳（壁纸/木地板/踢脚线/低前墙/门槛/插座）+ 21 处摆放 + 暖光台灯/落地灯，
 * 可用鼠标拖动环绕、滚轮缩放、双击复位，支持自动环绕。
 * 对外：window.RLRoom = { open(), close(), active() }
 * 依赖：window.RL3DLIB（three r188 + GLTFLoader）、window.RL_ROOM20（assets-props.js 里的清单与摆放表）
 * ============================================================ */
(function () {
  'use strict';
  var root = null, renderer = null, scene = null, camera = null, raf = 0;
  var st = null;
  var D2R = Math.PI / 180;

  /* ---------- 程序化贴图（与 room_scene 同源，保证样板间与重建对比图一致） ---------- */
  function plankTexture(THREE) {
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
      g.fillStyle = 'rgba(176,140,98,0.38)';
      g.fillRect(off, y, 3, rh);
      g.fillRect((off + 512) % 1024, y, 3, rh);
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
  function wallpaperTexture(THREE) {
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

  /* 原图色板校正（与 room_scene.js 的 TINT 表一致） */
  var TINT = {
    fabric_blue: '#aec0d4', cushion: '#b9cadb', fabric_light: '#c5d4e4', sheet: '#f2f5f8',
    oak: '#b98d66', oak_light: '#cfa87f', oak_dark: '#a07854', oak_deep: '#85623f',
    rug: '#d5dfe9', rug_dots: '#c1cfdc', door_mat: '#bdcad9', door_mat_in: '#b1c0d0',
    curtain: '#b3c6da', curtain_tie: '#96abbf', leaf: '#57916f', leaf_light: '#79a983'
  };

  /* ---------- 浮层 DOM ---------- */
  function ensureDom() {
    if (root) return;
    var style = document.createElement('style');
    style.id = 'rlr-style';
    style.textContent = [
      '#rlr{position:fixed;inset:0;z-index:92;background:rgba(16,26,24,.55);display:flex;align-items:center;justify-content:center;}',
      '#rlr .rlr-box{width:min(1180px,95vw);height:min(740px,92vh);background:#fff;border-radius:18px;box-shadow:0 24px 70px rgba(0,0,0,.35);display:flex;flex-direction:column;overflow:hidden;}',
      '#rlr .rlr-head{display:flex;align-items:center;gap:12px;padding:12px 18px;border-bottom:1px solid #e2ece7;background:#f6faf7;}',
      '#rlr .rlr-head b{font-size:16px;color:#1f3a33;white-space:nowrap;} #rlr .rlr-head .rlr-sub{font-size:12px;color:#6b7f78;flex:1;min-width:0;overflow:hidden;text-overflow:ellipsis;white-space:nowrap;}',
      '#rlr .rlr-chip{font-size:12px;background:#e8f4ef;color:#1f6b58;border-radius:99px;padding:3px 10px;font-weight:600;white-space:nowrap;}',
      '#rlr .rlr-chip.warn{background:#fdeceb;color:#b3261e;}',
      '#rlr #rlr-close{border:0;background:#e8590c;color:#fff;font-weight:700;border-radius:10px;padding:7px 16px;cursor:pointer;}',
      '#rlr .rlr-stage{position:relative;flex:1;min-height:0;background:#ffffff;}',
      '#rlr canvas{display:block;width:100%;height:100%;cursor:grab;} #rlr canvas:active{cursor:grabbing;}',
      '#rlr .rlr-legend{position:absolute;left:12px;top:10px;background:rgba(255,255,255,.88);border:1px solid #e3ece8;border-radius:10px;padding:6px 10px;font-size:11px;color:#33473f;display:flex;gap:10px;flex-wrap:wrap;max-width:74%;line-height:1.6;}',
      '#rlr .rlr-legend i{display:inline-block;width:9px;height:9px;border-radius:2px;margin-right:4px;vertical-align:-1px;}',
      '#rlr .rlr-hint{position:absolute;right:12px;top:10px;background:rgba(255,255,255,.86);border:1px solid #e3ece8;border-radius:10px;padding:5px 10px;font-size:11px;color:#5a6f67;}',
      '#rlr .rlr-load{position:absolute;left:50%;top:46%;transform:translate(-50%,-50%);background:rgba(255,255,255,.94);border:1px solid #dbe8e2;border-radius:12px;padding:10px 18px;font-size:13px;color:#1f3a33;font-weight:600;box-shadow:0 8px 24px rgba(31,58,51,.12);}',
      '#rlr .rlr-bar{display:flex;align-items:center;gap:10px;padding:10px 16px;border-top:1px solid #e2ece7;background:#fbfdfc;}',
      '#rlr .rlr-bar button{border:1px solid #cfe0d9;background:#fff;border-radius:9px;padding:6px 12px;font-size:13px;cursor:pointer;color:#1f3a33;font-weight:600;}',
      '#rlr .rlr-bar button.on{background:#1f7a62;color:#fff;border-color:#1f7a62;}',
      '#rlr .rlr-note{flex:1;font-size:12px;color:#5a6f67;text-align:right;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}'
    ].join('\n');
    document.head.appendChild(style);
    root = document.createElement('div');
    root.id = 'rlr';
    root.hidden = true;
    root.innerHTML =
      '<div class="rlr-box">' +
        '<div class="rlr-head"><b>🏠 3D 卧室样板间</b>' +
          '<span class="rlr-sub">Gemini 成品场景 → 拆件 20 项 → Blender 逐件建模 GLB → 摆回原样（壁纸 / 木地板 / 门槛 / 暖光台灯）</span>' +
          '<span class="rlr-chip" id="rlr-loaded">载入 0/20</span><span class="rlr-chip" id="rlr-pos">摆放 —</span>' +
          '<button id="rlr-close">关闭</button></div>' +
        '<div class="rlr-stage"><canvas id="rlr-canvas"></canvas>' +
          '<div class="rlr-legend"><span><i style="background:#f3ead9;border:1px solid #d9cbb2"></i>条纹壁纸墙</span><span><i style="background:#ead5b0"></i>拼板木地板</span>' +
          '<span><i style="background:#f7efe0;border:1px solid #d9cbb2"></i>低前墙/踢脚线</span><span><i style="background:#bdcad9"></i>门外脚垫</span>' +
          '<span><i style="background:#aec0d4"></i>布艺床品/沙发</span><span><i style="background:#cfa87f"></i>橡木家具</span><span><i style="background:#57916f"></i>绿植/线缆拖鞋</span></div>' +
          '<div class="rlr-hint">拖动旋转 · 滚轮缩放 · 双击复位</div>' +
          '<div class="rlr-load" id="rlr-load">正在载入 20 件 GLB 道具…</div>' +
        '</div>' +
        '<div class="rlr-bar">' +
          '<button id="rlr-orbit" class="on">🔄 自动环绕</button>' +
          '<button id="rlr-reset">↺ 视角复位</button>' +
          '<span class="rlr-note" id="rlr-note">20 件 GLB · 21 处摆放（椅子 ×2）· 台灯/落地灯暖光 · 门垫在门槛外侧</span>' +
        '</div>' +
      '</div>';
    document.body.appendChild(root);
    root.addEventListener('mousedown', function (e) { if (e.target === root) close(); });
    root.querySelector('#rlr-close').addEventListener('click', close);
  }

  /* ---------- 搭场景 ---------- */
  function buildScene(THREE, cfg) {
    var W = cfg.room.W, D = cfg.room.D, WH = cfg.room.WH, T = 0.1;
    var DOOR_X0 = 0.30, DOOR_X1 = 1.22, OUT_DOOR_X1 = 3.45;
    var g = new THREE.Group();
    scene.add(g);

    // 木地板 + 白色垫片
    var floorTex = plankTexture(THREE); floorTex.repeat.set((W + 0.4) / 1.9, (D + 0.35) / 1.9);
    var floor = new THREE.Mesh(new THREE.BoxGeometry(W + 0.4, 0.06, D + 0.38), new THREE.MeshStandardMaterial({ map: floorTex, roughness: 0.78 }));
    floor.position.set(W / 2 + 0.05, -0.03, D / 2 + 0.06); floor.receiveShadow = true; g.add(floor);
    var under = new THREE.Mesh(new THREE.BoxGeometry(W + 0.44, 0.02, D + 0.42), new THREE.MeshStandardMaterial({ color: 0xfbf8f2, roughness: 1 }));
    under.position.set(W / 2 + 0.05, -0.07, D / 2 + 0.06); g.add(under);

    // 壁纸墙（左后 x=0、右后 z=0）
    var wallTex = wallpaperTexture(THREE);
    function wallMat(len, height) {
      var m = new THREE.MeshStandardMaterial({ map: wallTex.clone(), roughness: 0.96 });
      m.map.needsUpdate = true; m.map.wrapS = m.map.wrapT = THREE.RepeatWrapping;
      m.map.repeat.set(len / 0.44, height / 0.44); m.map.colorSpace = THREE.SRGBColorSpace;
      return m;
    }
    var wallSide = new THREE.MeshStandardMaterial({ color: 0xf3ead9, roughness: 0.95 });
    var wallL = new THREE.Mesh(new THREE.BoxGeometry(T, WH, D), [wallMat(D, WH), wallSide, wallSide, wallSide, wallSide, wallSide]);
    wallL.position.set(-T / 2, WH / 2, D / 2); wallL.receiveShadow = true; wallL.castShadow = true; g.add(wallL);
    var wallR = new THREE.Mesh(new THREE.BoxGeometry(W, WH, T), [wallSide, wallSide, wallSide, wallSide, wallMat(W, WH), wallSide]);
    wallR.position.set(W / 2, WH / 2, -T / 2); wallR.receiveShadow = true; wallR.castShadow = true; g.add(wallR);
    var capMat = new THREE.MeshStandardMaterial({ color: 0xd9b98a, roughness: 0.8 });
    var capL = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.035, D + 0.13), capMat); capL.position.set(-0.02, WH + 0.0175, D / 2 - 0.02); g.add(capL);
    var capR = new THREE.Mesh(new THREE.BoxGeometry(W + 0.13, 0.035, 0.13), capMat); capR.position.set(W / 2 - 0.02, WH + 0.0175, -0.02); g.add(capR);

    // 踢脚线 + 低前墙 + 门槛 + 门外脚垫
    var skirtMat = new THREE.MeshStandardMaterial({ color: 0xfbfaf6, roughness: 0.85 });
    var skL = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.075, D), skirtMat); skL.position.set(0.011, 0.0375, D / 2); g.add(skL);
    var skR = new THREE.Mesh(new THREE.BoxGeometry(W - 0.02, 0.075, 0.022), skirtMat); skR.position.set(W / 2 + 0.01, 0.0375, 0.011); g.add(skR);
    var lowMat = new THREE.MeshStandardMaterial({ color: 0xf7efe0, roughness: 0.95 });
    var lowTop = new THREE.MeshStandardMaterial({ color: 0xe6d6b8, roughness: 0.9 });
    var LOWH = 0.17;
    function lowWall(sx, sy, sz, x, y, z) {
      var m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), lowMat);
      m.position.set(x, y, z); m.castShadow = true; m.receiveShadow = true; g.add(m);
      var cap = new THREE.Mesh(new THREE.BoxGeometry(sx + 0.02, 0.022, sz + 0.02), lowTop);
      cap.position.set(x, sy + 0.011, z); g.add(cap);
    }
    lowWall(W - DOOR_X1, LOWH, T, (W + DOOR_X1) / 2, LOWH / 2, D + T / 2);
    lowWall(T, LOWH, D + T, W + T / 2, LOWH / 2, D / 2 + T / 4);
    lowWall(T, LOWH, D - OUT_DOOR_X1, -T / 2, LOWH / 2, (D + OUT_DOOR_X1) / 2);
    var thr = new THREE.Mesh(new THREE.BoxGeometry(DOOR_X1 - DOOR_X0, 0.062, 0.16), new THREE.MeshStandardMaterial({ color: 0xe3c89c, roughness: 0.75 }));
    thr.position.set((DOOR_X0 + DOOR_X1) / 2, 0.031, D + 0.03); thr.castShadow = true; thr.receiveShadow = true; g.add(thr);

    // 墙面插座（充电座上方）
    var outlet = new THREE.Mesh(new THREE.BoxGeometry(0.014, 0.10, 0.075), new THREE.MeshStandardMaterial({ color: 0xfbfaf5, roughness: 0.7 }));
    outlet.position.set(0.007, 0.72, 1.80); g.add(outlet);
    var socketMat = new THREE.MeshStandardMaterial({ color: 0xb9c0c8, roughness: 0.6 });
    var socket1 = new THREE.Mesh(new THREE.BoxGeometry(0.004, 0.032, 0.03), socketMat); socket1.position.set(0.016, 0.735, 1.80); g.add(socket1);
    var socket2 = socket1.clone(); socket2.position.y = 0.70; g.add(socket2);

    // 灯光（与 room_scene 同款：室内前上方主光 + 均衡环境光 + 两处暖光点光）
    scene.add(new THREE.HemisphereLight(0xffffff, 0xf3ebde, 0.78));
    scene.add(new THREE.AmbientLight(0xfffaf2, 0.68));
    var sun = new THREE.DirectionalLight(0xfff6ea, 0.95);
    sun.position.set(7.5, 7.5, 8.5); sun.target.position.set(W / 2 - 0.3, 0.2, D / 2 - 0.1);
    sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.camera.near = 0.5; sun.shadow.camera.far = 22;
    sun.shadow.camera.left = -5.5; sun.shadow.camera.right = 5.5; sun.shadow.camera.top = 5.5; sun.shadow.camera.bottom = -5.5;
    sun.shadow.bias = -0.0006; sun.shadow.normalBias = 0.02;
    scene.add(sun); scene.add(sun.target);
    var fill = new THREE.DirectionalLight(0xdfeaff, 0.22); fill.position.set(-3.5, 5.0, 1.5); fill.target.position.set(W / 2 - 0.3, 0.4, D / 2 - 0.1);
    scene.add(fill); scene.add(fill.target);
    var lampTable = new THREE.PointLight(0xffdcae, 0.42, 2.2, 2); lampTable.position.set(0.52, 0.92, 3.58); scene.add(lampTable);
    var lampFloor = new THREE.PointLight(0xffdcae, 0.55, 2.6, 2); lampFloor.position.set(0.52, 1.45, 0.55); scene.add(lampFloor);
    return g;
  }

  /* ---------- 相机 ---------- */
  function camReset() {
    if (!st) return;
    st.orbit.theta = 45 * D2R; st.orbit.phi = 29 * D2R; st.orbit.dist = 9.8;
  }
  function applyCam() {
    var o = st.orbit, cfg = window.RL_ROOM20.room;
    var tx = cfg.W / 2, ty = 0.72, tz = cfg.D / 2;
    var cp = Math.cos(o.phi), sp = Math.sin(o.phi);
    camera.position.set(tx + o.dist * cp * Math.sin(o.theta), ty + o.dist * sp, tz + o.dist * cp * Math.cos(o.theta));
    camera.lookAt(tx, ty, tz);
  }

  function resize() {
    if (!renderer || !root) return;
    var stage = root.querySelector('.rlr-stage');
    var w = stage.clientWidth, h = stage.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    camera.aspect = w / h; camera.updateProjectionMatrix();
  }

  /* ---------- 打开 / 关闭 ---------- */
  function open() {
    var L = window.RL3DLIB, cfg = window.RL_ROOM20;
    if (!L || !L.THREE || !cfg) { alert('3D 样板间依赖的 roomview.js / assets-props.js 未加载'); return; }
    close();
    ensureDom();
    var THREE = L.THREE;
    root.hidden = false;
    renderer = new THREE.WebGLRenderer({ canvas: root.querySelector('#rlr-canvas'), antialias: true, preserveDrawingBuffer: true });
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1));
    renderer.shadowMap.enabled = true; renderer.shadowMap.type = THREE.PCFShadowMap;
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.NoToneMapping;
    renderer.setClearColor(0xffffff, 1);
    scene = new THREE.Scene(); scene.background = new THREE.Color(0xffffff);
    camera = new THREE.PerspectiveCamera(33, 16 / 9, 0.1, 80);
    st = { playing: true, orbit: { theta: 45 * D2R, phi: 29 * D2R, dist: 9.8 }, drag: null, tPrev: 0, lastAuto: 0, loaded: {}, missing: {}, placements: 0 };
    buildScene(THREE, cfg);
    camReset();
    resize();

    var cv = root.querySelector('#rlr-canvas');
    var loadEl = root.querySelector('#rlr-load'), loadedEl = root.querySelector('#rlr-loaded'), posEl = root.querySelector('#rlr-pos');
    var orbitBtn = root.querySelector('#rlr-orbit');
    orbitBtn.classList.add('on');
    orbitBtn.onclick = function () { st.playing = !st.playing; orbitBtn.classList.toggle('on', st.playing); };

    // 交互：拖动旋转 / 滚轮缩放 / 双击复位
    cv.onpointerdown = function (e) { st.drag = { x: e.clientX, y: e.clientY }; cv.setPointerCapture(e.pointerId); };
    cv.onpointermove = function (e) {
      if (!st.drag) return;
      var dx = e.clientX - st.drag.x, dy = e.clientY - st.drag.y;
      st.drag.x = e.clientX; st.drag.y = e.clientY;
      st.orbit.theta -= dx * 0.006;
      st.orbit.phi = Math.max(0.10, Math.min(1.35, st.orbit.phi + dy * 0.004));
    };
    cv.onpointerup = cv.onpointercancel = function () { st.drag = null; };
    cv.onwheel = function (e) { e.preventDefault(); st.orbit.dist = Math.max(4.5, Math.min(20, st.orbit.dist * Math.exp(e.deltaY * 0.0011))); };
    cv.ondblclick = function () { camReset(); };
    root.querySelector('#rlr-reset').onclick = function () { camReset(); };
    st.onKey = function (e) { if (e.key === 'Escape') close(); };
    window.addEventListener('keydown', st.onKey);

    // 20 件 GLB 载入
    var http = /^https?:/.test(location.protocol);
    var Loader = L.GLTFLoader;
    if (!http || !Loader) {
      loadEl.textContent = 'GLB 需要 HTTP 预览（node harness/cli/ga.mjs serve games/robot-lab）；当前仅显示房间壳';
      loadedEl.textContent = '需 HTTP 预览'; loadedEl.classList.add('warn');
      window.__RLROOM_INFO__ = { loaded: [], missing: cfg.files.slice(), placements: 0, http: false };
    } else {
      var loader = new Loader();
      var made = 0, done = 0;
      var uniq = {};
      cfg.placements.forEach(function (p) {
        loader.load(cfg.dir + p[0] + '.glb', function (gltf) {
          var src = gltf.scene || gltf.scenes[0];
          var obj = src.clone(true);
          obj.traverse(function (o) {
            if (!o.isMesh) return;
            o.castShadow = true; o.receiveShadow = true;
            if (o.material) {
              o.material.side = THREE.FrontSide;
              if (TINT[o.material.name]) o.material.color.set(TINT[o.material.name]);
            }
          });
          obj.position.set(p[1], p[2], p[3]);
          obj.rotation.y = p[4] * D2R;
          scene.add(obj);
          st.loaded[p[0]] = 1; uniq[p[0]] = 1; made++;
          done++;
          loadEl.textContent = '正在载入 GLB 道具… ' + done + '/' + cfg.placements.length;
          posEl.textContent = '摆放 ' + made + ' 处';
          if (done === cfg.placements.length) finish();
        }, undefined, function () {
          st.missing[p[0]] = 1; done++;
          if (done === cfg.placements.length) finish();
        });
      });
      function finish() {
        var keys = Object.keys(uniq), miss = Object.keys(st.missing);
        loadedEl.textContent = '已载入 ' + keys.length + '/20 件';
        if (miss.length) loadedEl.classList.add('warn');
        posEl.textContent = '摆放 ' + made + ' 处';
        if (!miss.length) loadEl.style.display = 'none';
        else loadEl.textContent = '有 ' + miss.length + ' 件 GLB 未载入：' + miss.join('、');
        window.__RLROOM_INFO__ = { loaded: keys.sort(), missing: miss, placements: made, http: true };
        window.__RLROOM_READY__ = true;
      }
    }
    st.tPrev = performance.now();
    raf = requestAnimationFrame(tick);
  }

  function tick(ts) {
    if (!st || !renderer) return;
    raf = requestAnimationFrame(tick);
    var dt = Math.min(0.05, (ts - st.tPrev) / 1000 || 0.016);
    st.tPrev = ts;
    if (st.playing && !st.drag) st.orbit.theta += dt * 0.12;
    applyCam();
    renderer.render(scene, camera);
  }

  function close() {
    if (!st && !root) return;
    window.removeEventListener('keydown', st && st.onKey);
    if (raf) cancelAnimationFrame(raf);
    raf = 0; st = null;
    if (renderer) { try { renderer.dispose(); } catch (e) {} renderer = null; }
    scene = null; camera = null;
    if (root) root.hidden = true;
  }

  window.RLRoom = { open: open, close: close, active: function () { return !!st; } };
  window.addEventListener('resize', function () { if (st) resize(); });
})();