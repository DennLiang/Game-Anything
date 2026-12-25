/* 扫地机器人工程师 v2 —— 界面逻辑：树状算法选择 / 3D 装配台 / 分区演示 / 发展史 / 试运行回放 / 诊断 */
(function () {
  'use strict';
  var D = window.RL_DATA, S = window.RLSim, R3 = window.RLRobot3D;
  var SEED = 1;
  var CORE = ['wheel', 'board', 'battery', 'cleaner'];
  var SW_KEYS = ['nav', 'cover', 'navi', 'avoid', 'dock'];
  var SCREENS = ['opening', 'hardware', 'software', 'sim', 'result'];
  var CORE_LABEL = { wheel: '驱动轮组', board: '主控板', battery: '电池', cleaner: '清洁模块' };
  var ZONE_NAME = { bcd: 'BCD 牛耕式分解', morph: '形态学连通域', water: '分水岭（距离变换）' };
  var ZONE_PALETTE = ['#7fc8e8', '#ffd166', '#a8dba8', '#f4a6c0', '#c3b1e1', '#ffb703', '#90dbf4', '#98e2c6', '#ffadad', '#bde0fe', '#d0f4de', '#fde2a6', '#c7ceea', '#ffc8dd', '#9bf6ff', '#fdffb6'];
  var DIR_LABELS = ['正前', '右前', '正右', '右后', '正后', '左后', '正左', '左前'];
  var CAM0 = { yaw: Math.PI - 0.62, pitch: 0.60, dist: 2.5, height: 0.10 };
  var MINI_CAM = { yaw: Math.PI - 0.62, pitch: 0.62, dist: 2.5, zoom: 1.5, height: 0.06, cy: 0.54 };

  var state = {
    levelIdx: 0,
    build: null,
    sw: null,
    open: null,
    openCat: {},
    result: null,
    screen: 'opening',
    lastSensor: null
  };
  var bay = { yaw: CAM0.yaw, pitch: CAM0.pitch, dist: CAM0.dist, selected: null, drag: null, wasDrag: false };
  var zd = { levelIdx: 0, method: 'bcd', u: 0, playing: false, speed: 1, raf: 0, last: 0, P: null, cacheKey: '', lastPhase: '', lastProg: -1 };
  var anim = null;

  function freshBuild() { return { body: D.CATALOG.body.items[0], wheel: null, board: null, battery: null, cleaner: null, sensors: [], pos: {}, layers: {} }; }
  function freshSw() { return { nav: null, cover: null, navi: null, avoid: null, dock: null }; }
  state.build = freshBuild();
  state.sw = freshSw();

  function $(s, r) { return (r || document).querySelector(s); }
  function $$(s, r) { return Array.prototype.slice.call((r || document).querySelectorAll(s)); }
  function level() { return D.LEVELS[state.levelIdx]; }
  function byId(list, id) { for (var i = 0; i < list.length; i++) if (list[i].id === id) return list[i]; return null; }
  function hasSensor(id) { return state.build.sensors.some(function (s) { return s && s.id === id; }); }
  function posOf(id) { return (state.build.pos && typeof state.build.pos[id] === 'number') ? state.build.pos[id] : 0; }
  function clamp(v, a, b) { return Math.max(a, Math.min(b, v)); }
  function esc(s) { return String(s == null ? '' : s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;'); }

  function show(name) {
    state.screen = name;
    SCREENS.forEach(function (n) { $('#screen-' + n).hidden = (n !== name); });
  }

  /* ===================== 顶栏 & 开场 ===================== */
  function buildLevelPickers() {
    $$('.js-lv-pick').forEach(function (sel) {
      sel.innerHTML = D.LEVELS.map(function (lv, i) { return '<option value="' + i + '">' + esc(lv.name) + '</option>'; }).join('');
      sel.addEventListener('change', function () { setLevel(Number(sel.value)); });
    });
    var zsel = $('#zd-level');
    zsel.innerHTML = D.LEVELS.map(function (lv, i) { return '<option value="' + i + '">' + esc(lv.name) + '</option>'; }).join('');
    zsel.addEventListener('change', function () { zd.levelIdx = Number(zsel.value); zd.u = 0; zdPrep(); zdDraw(); zdStart(); });
  }

  function refreshTopbars() {
    var lv = level();
    $$('.js-lv-tag').forEach(function (n) { n.textContent = lv.tag; });
    $$('.js-goal').forEach(function (n) { n.textContent = Math.round(lv.goal * 100) + '%'; });
    $$('.js-budget').forEach(function (n) { n.textContent = '¥' + lv.budget; });
    $$('.js-time').forEach(function (n) { n.textContent = lv.minutes + ' 分钟'; });
    $$('.js-lv-pick').forEach(function (n) { n.value = String(state.levelIdx); });
    $$('#hero-levels .lvcard').forEach(function (c, i) { c.classList.toggle('on', i === state.levelIdx); });
  }

  function buildOpening() {
    var box = $('#hero-levels');
    var nums = ['①', '②', '③', '④', '⑤', '⑥', '⑦', '⑧', '⑨', '⑩', '⑪', '⑫'];
    D.LEVELS.forEach(function (lv, i) {
      var b = document.createElement('button');
      b.className = 'lvcard';
      b.id = 'lvcard-' + lv.id;
      b.innerHTML = '<div class="lvc-top"><span class="lvc-tag">' + (nums[i] || (i + 1)) + ' ' + esc(lv.tag) + '</span><span class="lvc-meta">≥' + Math.round(lv.goal * 100) + '% · ¥' + lv.budget + ' · ' + lv.minutes + ' 分钟</span></div>' +
        '<div class="lvc-name">' + esc(lv.name) + '</div>' +
        '<div class="lvc-feat">' + esc((lv.features || []).join(' · ')) + '</div>';
      b.addEventListener('click', function () {
        state.levelIdx = i;
        refreshTopbars();
        renderHardware();
        show('hardware');
      });
      box.appendChild(b);
    });
  }

  /* ===================== 第一步：硬件装配 ===================== */
  function buildShelf() {
    var shelf = $('#shelf');
    shelf.innerHTML = '';
    ['body', 'wheel', 'board', 'battery', 'cleaner', 'sensor'].forEach(function (cat) {
      var c = D.CATALOG[cat];
      var sec = document.createElement('section');
      sec.className = 'cat cat-' + cat;
      var head = document.createElement('div');
      head.className = 'cat-head';
      head.innerHTML = '<h3>' + c.title + '</h3><span class="cat-hint">' + c.hint + '</span>';
      sec.appendChild(head);
      var cards = document.createElement('div');
      cards.className = 'cards';
      c.items.forEach(function (it) {
        var b = document.createElement('button');
        b.className = 'card';
        b.id = 'card-' + it.id;
        b.dataset.cat = cat;
        b.dataset.id = it.id;
        b.title = it.desc;
        b.innerHTML = '<div class="c-top"><span class="c-name">' + it.name + '</span><span class="c-price">¥' + it.price + '</span></div>' +
          '<div class="c-spec">' + it.spec + '</div><div class="c-desc">' + it.desc + '</div><span class="c-check">✓</span>';
        b.addEventListener('click', function () { pickHardware(cat, it); });
        cards.appendChild(b);
      });
      sec.appendChild(cards);
      shelf.appendChild(sec);
    });
  }

  function pickHardware(cat, it) {
    if (cat === 'sensor') {
      var i = state.build.sensors.indexOf(it);
      if (i >= 0) {
        state.build.sensors.splice(i, 1);
        delete state.build.pos[it.id];
        if (state.lastSensor === it.id) state.lastSensor = null;
        if (bay.selected === it.id) bay.selected = null;
      } else {
        state.build.sensors.push(it);
        if (!(it.id in state.build.pos)) state.build.pos[it.id] = 0;
        state.lastSensor = it.id;
      }
    } else {
      state.build[cat] = it;
      if (cat === 'body') sanitizeLayers();
    }
    sanitizeSw();
    renderHardware();
  }

  /* 换机身 / 卸传感器后：装不上的传感器（低矮机没有塔位 → 激光雷达）自动卸掉；不合法的安装层清掉 */
  function sanitizeLayers() {
    var b = state.build;
    if (!b.layers) b.layers = {};
    for (var i = b.sensors.length - 1; i >= 0; i--) {
      var s = b.sensors[i];
      if (!D.sensorMountable(b, s.id)) {
        b.sensors.splice(i, 1);
        delete b.pos[s.id];
        delete b.layers[s.id];
        if (state.lastSensor === s.id) state.lastSensor = null;
        if (bay && bay.selected === s.id) bay.selected = null;
        continue;
      }
      if (b.layers[s.id] && s.layers && s.layers.indexOf(b.layers[s.id]) < 0) delete b.layers[s.id];
    }
  }

  function coreMissing() {
    return CORE.filter(function (k) { return !state.build[k]; });
  }

  /* 传感器当前朝向是否“朝前有效”（与 sim.buildConfig 同一套规则） */
  function facingOk(id) { return R3.validFacing(id, posOf(id)); }

  function layerBadge(s) {
    if (!s.layers || !s.layers.length) return '';
    var cur = D.layerOf(state.build, s.id);
    var info = D.LAYER_INFO[cur];
    if (!info) return '';
    if (s.layers.length < 2) return ' <span class="lyrfix">' + info.name + '</span>';
    return ' <button class="lyrbtn" data-sensor="' + s.id + '" title="点击切换安装层（高度）">' + info.name + ' ⇄</button>';
  }
  function cycleLayer(id) {
    var s = D.sensorById(id);
    if (!s || !s.layers || s.layers.length < 2) return;
    var cur = D.layerOf(state.build, id);
    var idx = s.layers.indexOf(cur);
    state.build.layers[id] = s.layers[(idx + 1) % s.layers.length];
    renderHardware();
    if (!$('#bay').hidden) renderBay();
  }

  function renderHardware() {
    var b = state.build, lv = level();
    $$('#shelf .card').forEach(function (c) {
      var on;
      if (c.dataset.cat === 'sensor') on = hasSensor(c.dataset.id);
      else on = !!(b[c.dataset.cat] && b[c.dataset.cat].id === c.dataset.id);
      c.classList.toggle('sel', on);
    });
    CORE.forEach(function (k) {
      var v = $('#picked-' + k), it = b[k];
      v.textContent = it ? ('已装上：' + it.name) : '未选择';
      v.classList.toggle('empty', !it);
    });
    var pv = $('#picked-body');
    if (pv) { pv.textContent = b.body ? ('已装上：' + b.body.name) : '未选择'; pv.classList.toggle('empty', !b.body); }
    var sbox = $('#hw-sensors');
    if (b.sensors.length === 0) {
      sbox.innerHTML = '<span class="pempty">还没装传感器（可多选）</span>';
    } else {
      sbox.innerHTML = b.sensors.map(function (s) {
        var bad = R3.DIR_SENSORS.indexOf(s.id) >= 0 && !facingOk(s.id);
        return '<span class="pchip' + (bad ? ' warnbit' : '') + '">已装上：' + s.name + layerBadge(s) + (bad ? '（朝' + R3.facingText(posOf(s.id)) + '）' : '') + '</span>';
      }).join('');
      $$('.lyrbtn', sbox).forEach(function (btn) {
        btn.addEventListener('click', function (e) { e.stopPropagation(); cycleLayer(btn.dataset.sensor); });
      });
    }
    var hEff = D.effHeight(b);
    var hEl = $('#hw-height');
    if (hEl) {
      hEl.textContent = (Math.round(hEff * 1000) / 10) + ' cm';
      hEl.classList.toggle('over', hEff + 0.01 > 0.12);
    }
    var cost = D.totalCost(b), power = D.totalPower(b), run = D.runtimeMin(b);
    $('#hw-cost').textContent = '¥' + cost + ' / ¥' + lv.budget;
    var bar = $('#hw-cost-bar');
    bar.style.width = Math.min(100, cost / lv.budget * 100) + '%';
    bar.classList.toggle('over', cost > lv.budget);
    $('#hw-power').textContent = power.toFixed(1) + ' W';
    $('#hw-runtime').textContent = run ? (run + ' 分钟') : '—';
    var tip = '总功率 = 轮组 + 主控板 + 清洁模块 + 传感器；续航 = 电池容量 ÷ 总功率。';
    if (run) {
      tip = '满电大约能跑 ' + run + ' 分钟，本关限时 ' + lv.timeLimit + ' 秒（' + lv.minutes + ' 分钟）：' +
        (run * 60 >= lv.timeLimit ? '续航够用。' : '续航偏紧，注意省电或换大电池。');
    }
    $('#hw-tip').textContent = tip;

    var warn = $('#hw-warn');
    var missing = coreMissing();
    if (missing.length) {
      warn.hidden = false;
      warn.textContent = '还差：' + missing.map(function (k) { return CORE_LABEL[k]; }).join('、') + '。四个核心件选好就能下一步。';
    } else if (cost > lv.budget) {
      warn.hidden = false;
      warn.textContent = '超出预算 ¥' + (cost - lv.budget) + '：去掉一些传感器或换更便宜的模块。';
    } else {
      warn.hidden = true;
    }
    $('#to-software').disabled = missing.length > 0 || cost > lv.budget;

    /* 3D 预览 */
    var dirCount = b.sensors.filter(function (s) { return R3.DIR_SENSORS.indexOf(s.id) >= 0; }).length;
    $('#hw3d-note').textContent = dirCount ? (dirCount + ' 个传感器可调朝向') : '装了传感器后可调位置';
    drawMini3d();
  }

  function drawMini3d() {
    var cv = $('#hw3d');
    if (!cv) return;
    var ctx = cv.getContext('2d');
    var o = Object.assign({}, MINI_CAM, { build: state.build, selected: R3.DIR_SENSORS.indexOf(state.lastSensor) >= 0 ? state.lastSensor : null });
    R3.render(ctx, cv.width, cv.height, o);
  }

  /* ===================== 第二步：软件算法（树状图） ===================== */
  function sanitizeSw() {
    var sw = state.sw;
    for (var pass = 0; pass < 3; pass++) {
      var changed = false;
      SW_KEYS.forEach(function (k) {
        if (sw[k] && !D.optionAvailable(sw[k].node, state.build, sw)) { sw[k] = null; changed = true; }
      });
      if (!changed) break;
    }
  }

  function buildSoftware() {
    var wrap = $('#sw-list');
    wrap.innerHTML = '';
    D.LAYERS.forEach(function (layer) {
      var k = layer.key;
      var sec = document.createElement('section');
      sec.className = 'layer layer-' + k;
      sec.id = 'layer-' + k;
      sec.innerHTML =
        '<div class="l-head">' +
          '<div class="l-titlebox"><span class="l-title">' + layer.title + '</span><span class="l-hint">' + layer.hint + '</span></div>' +
          '<span class="l-picked empty" id="picked-' + k + '">未选择</span>' +
          '<button class="l-toggle" id="toggle-' + k + '">选择 ▾</button>' +
        '</div>' +
        '<div class="tree" id="tree-' + k + '" hidden>' +
          '<div class="trow"><span class="tlabel">① 类别</span><div class="tchips" id="cats-' + k + '"></div></div>' +
          '<div class="trow" id="row-nodes-' + k + '" hidden><span class="tlabel">② 算法</span><div class="tchips" id="nodes-' + k + '"></div></div>' +
          '<div class="trow" id="row-mods-' + k + '" hidden><span class="tlabel">③ 改进</span><div class="mods" id="mods-' + k + '"></div></div>' +
        '</div>';
      wrap.appendChild(sec);
      $('#toggle-' + k).addEventListener('click', function () { toggleLayer(k); });
    });
  }

  function toggleLayer(k) {
    if (state.open === k) state.open = null;
    else {
      state.open = k;
      if (!state.openCat[k]) {
        if (state.sw[k] && state.sw[k].cat) state.openCat[k] = state.sw[k].cat;
        else state.openCat[k] = D.TREE[k].cats[0].id;
      }
    }
    renderSoftware();
  }

  function pickCat(k, catId) {
    state.openCat[k] = catId;
    renderSoftware();
  }

  function pickNode(k, node) {
    if (!D.optionAvailable(node, state.build, state.sw)) return;
    var cur = state.sw[k];
    var keep = (cur && cur.id === node.id) ? cur.mods.slice() : [];
    keep = keep.filter(function (mid) { return (node.mods || []).some(function (m) { return m.id === mid; }); });
    state.sw[k] = D.makeSel(k, node.id, keep);
    sanitizeSw();
    renderSoftware();
  }

  function toggleMod(k, modId) {
    var sel = state.sw[k];
    if (!sel || !sel.node) return;
    var mods = sel.mods.slice();
    var i = mods.indexOf(modId);
    if (i >= 0) mods.splice(i, 1); else mods.push(modId);
    state.sw[k] = D.makeSel(k, sel.node.id, mods);
    sanitizeSw();
    renderSoftware();
  }

  function selText(sel) {
    if (!sel) return '未选择';
    var s = sel.name;
    if (sel.mods && sel.mods.length) {
      var names = sel.mods.map(function (mid) {
        var m = (sel.node.mods || []).filter(function (x) { return x.id === mid; })[0];
        return m ? m.name.replace(/（.*?）/g, '') : mid;
      });
      s += '（' + names.join(' + ') + '）';
    }
    return s;
  }

  function renderSoftware() {
    var sw = state.sw, b = state.build;
    D.LAYERS.forEach(function (layer) {
      var k = layer.key;
      var open = state.open === k;
      var sec = $('#layer-' + k);
      sec.classList.toggle('open', open);
      var tg = $('#toggle-' + k);
      tg.textContent = open ? '收起 ▴' : '选择 ▾';
      tg.setAttribute('aria-expanded', open ? 'true' : 'false');
      $('#tree-' + k).hidden = !open;

      var pk = $('#picked-' + k), sel = sw[k];
      pk.textContent = sel ? ('已选定：' + selText(sel)) : '未选择';
      pk.classList.toggle('empty', !sel);
      pk.title = sel ? selText(sel) : '';
      var rp = $('#rail-picked-' + k);
      if (rp) {
        rp.textContent = sel ? selText(sel) : '未选择';
        rp.classList.toggle('empty', !sel);
      }

      if (!open) return;
      var cats = D.TREE[k].cats;
      var catId = state.openCat[k];
      if (!catId || !D.catById(k, catId)) { catId = cats[0].id; state.openCat[k] = catId; }
      /* ① 类别 */
      var catsBox = $('#cats-' + k);
      catsBox.innerHTML = cats.map(function (c) {
        return '<button class="catcard' + (c.id === catId ? ' on' : '') + '" id="cat-' + c.id + '">' +
          '<span class="cc-top"><span class="cc-name">' + esc(c.name) + '</span><span class="cc-n">' + c.nodes.length + ' 个</span></span>' +
          '<span class="cc-desc">' + esc(c.desc || '') + '</span></button>';
      }).join('');
      cats.forEach(function (c) {
        $('#cat-' + c.id).addEventListener('click', function () { pickCat(k, c.id); });
      });
      /* ② 算法 */
      var cat = D.catById(k, catId);
      $('#row-nodes-' + k).hidden = false;
      var nodesBox = $('#nodes-' + k);
      nodesBox.innerHTML = '';
      cat.nodes.forEach(function (n) {
        var ok = D.optionAvailable(n, b, sw);
        var on = !!(sel && sel.id === n.id);
        var btn = document.createElement('button');
        btn.className = 'tnode' + (ok ? '' : ' locked') + (on ? ' sel' : '');
        btn.id = 'opt-' + n.id;
        btn.disabled = !ok;
        btn.title = n.desc || '';
        btn.innerHTML = '<span class="tn-name">' + esc(n.name) + '</span>' +
          (n.sub ? '<span class="tn-sub">' + esc(n.sub) + '</span>' : '') +
          '<span class="tn-desc">' + esc(n.desc || '') + '</span>' +
          (ok ? '' : '<span class="tn-req">需要：' + esc(D.reqText(n) || '（不满足条件）') + '</span>');
        btn.addEventListener('click', function () { pickNode(k, n); });
        nodesBox.appendChild(btn);
      });
      /* ③ 改进项 */
      var modsRow = $('#row-mods-' + k);
      var modsBox = $('#mods-' + k);
      if (!sel) {
        modsRow.hidden = true;
        modsBox.innerHTML = '';
      } else {
        modsRow.hidden = false;
        var node = sel.node || D.nodeById(k, sel.id);
        var meta = node.meta || {};
        var html = '';
        var bits = [];
        if (meta.year) bits.push('<b>' + meta.year + ' 年</b>');
        if (meta.paper) bits.push('<span class="paper">' + esc(meta.paper) + '</span>');
        if (meta.repo) bits.push('<span class="repo">GitHub: ' + esc(meta.repo) + '</span>');
        if (meta.note) bits.push('<span class="paper">' + esc(meta.note) + '</span>');
        if (bits.length) html += '<div class="mods-meta">' + bits.join(' · ') + '</div>';
        html += '<div class="modrow">';
        (node.mods || []).forEach(function (m) {
          var on = sel.mods.indexOf(m.id) >= 0;
          html += '<button class="modchip' + (on ? ' on' : '') + '" id="mod-' + k + '-' + m.id + '" title="' + esc(m.desc || '') + '">' +
            '<span class="mc-name">' + esc(m.name) + '</span><span class="mc-desc">' + esc(m.desc || '') + '</span></button>';
        });
        html += '</div>';
        var tools = [];
        if (node.fx && node.fx.zoneMethod) tools.push('<button id="open-zonedemo" class="btn mini accent">🧩 看这种分区怎么分出来的（三方法动画）</button>');
        if (k === 'nav') tools.push('<button class="btn mini accent" id="open-slamdemo">' + (node.fx && node.fx.slam ? '🎬 看这种 SLAM 怎么跑（动画讲解）' : '🎬 看这种定位怎么漂（动画讲解）') + '</button>');
        if (k === 'nav' && node.fx && node.fx.slam) tools.push('<button class="btn mini" id="open-hist-nav">📜 这类 SLAM 的发展史</button>');
        if (k === 'navi') tools.push('<button class="btn mini" id="open-hist-navi">📜 路径规划发展史</button>');
        if (tools.length) html += '<div class="mods-tools">' + tools.join('') + '</div>';
        modsBox.innerHTML = html;
        (node.mods || []).forEach(function (m) {
          $('#mod-' + k + '-' + m.id).addEventListener('click', function () { toggleMod(k, m.id); });
        });
        var zdBtn = $('#open-zonedemo');
        if (zdBtn) zdBtn.addEventListener('click', function () { openZoneDemo(state.levelIdx, (node.fx && node.fx.zoneMethod) || 'bcd'); });
        var sdBtn = $('#open-slamdemo');
        if (sdBtn) sdBtn.addEventListener('click', function () { openSlamDemo(node.id); });
        var hn = $('#open-hist-nav'); if (hn) hn.addEventListener('click', openHistory);
        var hp = $('#open-hist-navi'); if (hp) hp.addEventListener('click', openHistory);
      }
    });

    $('#sw-hw-mini').innerHTML = '已装硬件：' + (b.body ? b.body.name + ' · ' : '') + b.wheel.name + ' · ' + b.board.name + ' · ' + b.battery.name + ' · ' +
      b.cleaner.name + ' · 传感器 ' + b.sensors.length + ' 个（整机有效高 ' + (Math.round(D.effHeight(b) * 1000) / 10) + ' cm） · 花费 ¥' + D.totalCost(b) + ' / ¥' + level().budget;
    var missing = SW_KEYS.filter(function (k) { return !sw[k]; });
    var warn = $('#sw-warn');
    if (missing.length) {
      warn.hidden = false;
      warn.textContent = '还有 ' + missing.length + ' 层没选：' + missing.map(function (k) {
        return D.LAYERS.filter(function (l) { return l.key === k; })[0].title;
      }).join('、') + '。';
    } else {
      warn.hidden = true;
    }
    $('#run-sim').disabled = missing.length > 0 || D.totalCost(b) > level().budget;
  }

  /* ===================== 浮层：3D 装配台 ===================== */
  function bayOpts() { return { yaw: bay.yaw, pitch: bay.pitch, dist: bay.dist, height: CAM0.height, hEff: D.effHeight(state.build) }; }

  function openBay() {
    var dirs = state.build.sensors.filter(function (s) { return R3.DIR_SENSORS.indexOf(s.id) >= 0; });
    if (!bay.selected || !dirs.some(function (s) { return s.id === bay.selected; })) {
      bay.selected = dirs.length ? dirs[0].id : null;
    }
    $('#bay').hidden = false;
    renderBay();
  }

  function closeBay() {
    $('#bay').hidden = true;
    bay.drag = null;
    renderHardware();
  }

  function renderBay() {
    var cv = $('#bay-canvas');
    var ctx = cv.getContext('2d');
    var o = Object.assign({}, bayOpts(), { build: state.build, selected: bay.selected });
    R3.render(ctx, cv.width, cv.height, o);

    /* 左侧：可调朝向的传感器列表 */
    var dirs = state.build.sensors.filter(function (s) { return R3.DIR_SENSORS.indexOf(s.id) >= 0; });
    var list = $('#bay-list');
    if (!dirs.length) {
      list.innerHTML = '<div class="bay-tip">还没装可调朝向的传感器。回货架装上：碰撞开关 / 红外避障 / 悬崖传感器 / ToF 测距 / 摄像头，再来调安装位置。</div>';
    } else {
      list.innerHTML = dirs.map(function (s) {
        var deg = posOf(s.id), ok = R3.validFacing(s.id, deg);
        return '<button class="bayitem' + (bay.selected === s.id ? ' on' : '') + '" id="bayitem-' + s.id + '">' +
          '<span class="bi-name">' + esc(s.name) + '</span>' +
          '<span class="bi-lbl ' + (ok ? 'ok' : 'bad') + '">' + R3.facingText(deg) + (ok ? ' · 朝前有效' : ' · 失效') + '</span></button>';
      }).join('');
      dirs.forEach(function (s) {
        $('#bayitem-' + s.id).addEventListener('click', function () {
          bay.selected = s.id; state.lastSensor = s.id; renderBay();
        });
      });
    }

    /* 安装角度按钮 */
    var dirsBox = $('#bay-dirs');
    var sel = bay.selected ? D.sensorById(bay.selected) : null;
    var curDeg = sel ? ((Math.round(posOf(sel.id) / 45) * 45) % 360 + 360) % 360 : -1;
    dirsBox.innerHTML = [0, 45, 90, 135, 180, 225, 270, 315].map(function (deg, i) {
      return '<button class="baydir' + (deg === curDeg ? ' on' : '') + '" data-deg="' + deg + '"' + (sel ? '' : ' disabled') + '>' +
        '<b>' + DIR_LABELS[i] + '</b>' + deg + '°</button>';
    }).join('');
    $$('.baydir', dirsBox).forEach(function (btn) {
      btn.addEventListener('click', function () {
        if (!bay.selected) return;
        state.build.pos[bay.selected] = Number(btn.dataset.deg);
        state.lastSensor = bay.selected;
        renderBay();
      });
    });
    $('#bay-info-name').textContent = sel ? ('当前：' + sel.name) : '';

    /* 安装层（高度）按钮：决定传感器顶部离地多高，进而决定整机有效高度 hEff */
    var layBox = $('#bay-layers');
    var curLayer = sel ? D.layerOf(state.build, sel.id) : null;
    var allowed = (sel && sel.layers && sel.layers.length) ? sel.layers : [];
    if (layBox) {
      layBox.innerHTML = (!sel) ? '<span class="tiny">先在左边选一个传感器</span>' :
        (!allowed.length ? '<span class="tiny">' + esc(sel.name) + ' 是固定贴装件，没有安装层可选</span>' :
          ['low', 'mid', 'high', 'tower'].map(function (l) {
            var ok = allowed.indexOf(l) >= 0;
            var parts = D.LAYER_INFO[l].name.split(' ');
            return '<button class="baydir' + (curLayer === l ? ' on' : '') + '" data-layer="' + l + '"' + (ok ? '' : ' disabled') + '>' +
              '<b>' + parts[0] + '</b>' + parts.slice(1).join(' ') + '</button>';
          }).join(''));
      $$('.baydir', layBox).forEach(function (btn) {
        btn.addEventListener('click', function () {
          if (!sel) return;
          state.build.layers[sel.id] = btn.dataset.layer;
          renderBay();
        });
      });
    }
    if ($('#bay-layer-name')) $('#bay-layer-name').textContent = sel ? ('整机有效高 ' + (Math.round(D.effHeight(state.build) * 1000) / 10) + ' cm') : '';

    /* 说明卡片 */
    var info = $('#bay-info');
    if (!sel) {
      info.innerHTML = '<div class="bi-dim">装上有朝向的传感器后，可以在这里拖动它绕机身转（每次吸附 45°），并实时看到它的视场扇形和是否朝前有效。</div>';
    } else {
      var half = R3.halfOf(sel.id);
      var deg = posOf(sel.id), ok = R3.validFacing(sel.id, deg);
      var html = '<div class="bi-title">' + esc(sel.name) + ' · ' + esc(sel.spec) + '</div>';
      html += '<div>' + esc(sel.desc) + '</div>';
      if (ok) html += '<div class="bi-ok">✓ 朝前有效：安装角 ' + R3.facingText(deg) + '，在 ±' + half + '° 范围内。</div>';
      else html += '<div class="bi-bad">✗ 失效：安装角 ' + R3.facingText(deg) + '，超出 ±' + half + '° 有效范围。</div>';
      if (sel.layers && sel.layers.length > 1) {
        var li = D.LAYER_INFO[D.layerOf(state.build, sel.id)];
        html += '<div class="bi-dim">安装层：<b>' + li.name + '</b> → 传感器顶部离地 ' + Math.round((li.h + 0.02) * 100) + ' cm。装得越高越看得远（ToF/摄像头要求 L2/L3），但整机有效高度也会跟着变高。</div>';
      }
      var hNow = D.effHeight(state.build);
      html += '<div class="bi-dim">整机有效高度 <b>' + (Math.round(hNow * 1000) / 10) + ' cm</b>（机身与最高传感器取大者）：' +
        (D.fitsUnder(state.build, 'u') ? '✓ 钻得进 12cm 沙发底' : '✗ 钻不进 12cm 沙发底') + ' · ' +
        (D.fitsUnder(state.build, 'U') ? '✓ 钻得进 10cm 床底' : '✗ 钻不进 10cm 床底') + '</div>';
      if (sel.id === 'sensor-cliff') {
        html += '<div class="bi-dim">悬崖传感器没朝前 → 看不到楼梯口，机器人会开过去跌落（有楼梯的关卡必用）。</div>';
      } else if (sel.id === 'sensor-bump') {
        html += '<div class="bi-dim">碰撞开关退化链：没朝前会先退到别的朝前传感器，都没有就变成「盲走」。</div>';
      } else {
        html += '<div class="bi-dim">避障退化链：选定方案失效时 → 退到朝前的碰撞开关（会撞、略慢）→ 再没有就盲走（更慢、碰撞更多）。</div>';
      }
      info.innerHTML = html;
    }

    /* 固定部件 */
    var fixed = [];
    state.build.sensors.forEach(function (s) {
      if (R3.DIR_SENSORS.indexOf(s.id) >= 0) return;
      var li = (s.layers && s.layers.length) ? D.LAYER_INFO[D.layerOf(state.build, s.id)] : null;
      fixed.push('<span class="pchip">' + esc(s.name) + ' · ' + (li ? li.name : '朝向固定') + '</span>');
    });
    $('#bay-fixed').innerHTML = fixed.length ? fixed.join('') : '<span class="pempty">没有装固定朝向的传感器</span>';
  }

  /* 画布指针交互：拖传感器（吸附 45°）或拖空白旋转相机 */
  function bindBay() {
    var cv = $('#bay-canvas');
    function pt(e) {
      var r = cv.getBoundingClientRect();
      return { x: (e.clientX - r.left) * cv.width / r.width, y: (e.clientY - r.top) * cv.height / r.height };
    }
    function project(o, p) {
      var yaw = o.yaw, pitch = o.pitch, dist = o.dist, ty = o.height;
      var cam = [dist * Math.cos(pitch) * Math.sin(yaw), ty + dist * Math.sin(pitch), dist * Math.cos(pitch) * Math.cos(yaw)];
      var f = [-cam[0], ty - cam[1], -cam[2]];
      var fl = Math.hypot(f[0], f[1], f[2]); f = f.map(function (v) { return v / fl; });
      var r = [-f[2], 0, f[0]]; var rl = Math.hypot(r[0], r[2]) || 1; r = [r[0] / rl, 0, r[2] / rl];
      var u = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]];
      var v = [p[0] - cam[0], p[1] - cam[1], p[2] - cam[2]];
      var vx = v[0] * r[0] + v[1] * r[1] + v[2] * r[2], vy = v[0] * u[0] + v[1] * u[1] + v[2] * u[2], vz = v[0] * f[0] + v[1] * f[1] + v[2] * f[2];
      var focal = Math.min(cv.width * 0.9, cv.height * 1.42);
      return [cv.width / 2 + vx * focal / vz, cv.height * (o.cy == null ? 0.52 : o.cy) - vy * focal / vz];
    }
    cv.addEventListener('pointerdown', function (e) {
      var p = pt(e), o = bayOpts();
      var best = null, bestD = 34;
      state.build.sensors.forEach(function (s) {
        if (R3.DIR_SENSORS.indexOf(s.id) < 0) return;
        var d = R3.dirOf(posOf(s.id));
        var q = project(o, [d[0] * (R3.R_BODY + 0.02), 0.07, d[2] * (R3.R_BODY + 0.02)]);
        var dd = Math.hypot(q[0] - p.x, q[1] - p.y);
        if (dd < bestD) { bestD = dd; best = s.id; }
      });
      bay.wasDrag = false;
      if (best) {
        bay.selected = best; state.lastSensor = best;
        bay.drag = { mode: 'sensor', id: best };
        cv.classList.add('dragging');
        renderBay();
      } else {
        bay.drag = { mode: 'orbit', x: e.clientX, y: e.clientY };
        cv.classList.add('dragging');
      }
      try { cv.setPointerCapture(e.pointerId); } catch (err) { /* ignore */ }
    });
    cv.addEventListener('pointermove', function (e) {
      if (!bay.drag) return;
      bay.wasDrag = true;
      if (bay.drag.mode === 'sensor') {
        var p = pt(e), o = bayOpts();
        var g = R3.screenToGround(o, cv.width, cv.height, p.x, p.y);
        if (g && (Math.hypot(g[0], g[2]) > 0.05)) {
          var deg = Math.atan2(g[0], -g[2]) * 180 / Math.PI;
          var snapped = ((Math.round(deg / 45) * 45) % 360 + 360) % 360;
          if (state.build.pos[bay.drag.id] !== snapped) {
            state.build.pos[bay.drag.id] = snapped;
            state.lastSensor = bay.drag.id;
            renderBay();
          }
        }
      } else {
        var dx = e.clientX - bay.drag.x, dy = e.clientY - bay.drag.y;
        bay.drag.x = e.clientX; bay.drag.y = e.clientY;
        bay.yaw -= dx * 0.008;
        bay.pitch = clamp(bay.pitch + dy * 0.005, 0.16, 1.25);
        renderBay();
      }
    });
    function up(e) {
      if (!bay.drag) return;
      bay.drag = null;
      cv.classList.remove('dragging');
      renderBay();
    }
    cv.addEventListener('pointerup', up);
    cv.addEventListener('pointercancel', up);
    cv.addEventListener('wheel', function (e) {
      e.preventDefault();
      bay.dist = clamp(bay.dist + e.deltaY * 0.002, 2.3, 6.4);
      renderBay();
    }, { passive: false });
  }

  /* ===================== 浮层：分区演示 ===================== */
  var ZD_STEPS = {
    bcd: [
      ['① 竖线扫描', '一条竖线（slice）从左往右扫过可扫区域，每一列得到 1～n 段连续的地板区间。'],
      ['② 事件切分', '区间「新出现 in / 一分为二 middle / 二合为一 merge / 消失 out」时开一个新细胞；只是上下平移就沿用旧细胞。'],
      ['③ 细胞 = 简单区域', '每个细胞都是上下左右连通的单连通区域，机器人在里面走弓字（牛耕式）就能不重不漏地扫完。'],
      ['④ 工程收尾', '把面积 < 1㎡ 的碎细胞按「共享边界最长」并入邻区，避免为了一个墙角单独跑一趟。']
    ],
    morph: [
      ['① 障碍膨胀', '把墙 / 家具 / 门槛 / 楼梯口向外膨胀 1 格：离障碍只有 1 格的地板被“吃掉”（黄色）。'],
      ['② 连通域标号', '剩下的核心地板做 4 连通域标号：连通的一大片 = 一个房间。2 格宽的窄门会被膨胀封住，两侧自然分成两个区。'],
      ['③ 就近归还', '被吃掉的地板用 BFS 归还给最近的核心连通域，分区边界重新贴回墙边。'],
      ['④ 工程收尾', '同样把 < 1㎡ 碎块并入邻区。优点是简单快；缺点是窄门 / 细长走廊容易被切碎或切丢。']
    ],
    water: [
      ['① 距离变换', '从所有障碍出发做 BFS，得到每个地板格到最近障碍的距离 dist——相当于房间里的“海拔”。'],
      ['② 山顶放种子', '取 dist 的局部极大值当种子，并用抑制半径 R = max(3, round(maxD×0.6)) 去掉太近的种子（同一间房只留一个）。'],
      ['③ 按水位淹没', '从高到低（dist 大 → 小）像涨水一样向外扩张，两片水相遇的地方就是分水岭 = 分区边界。'],
      ['④ 工程收尾', '兜底填充 + < 1㎡ 碎块并入邻区。分区形状最贴合房间，但抑制半径 R 需要按户型调。']
    ]
  };

  function zoneHex(label, alpha) {
    var p = ZONE_PALETTE[(label - 1) % ZONE_PALETTE.length];
    var r = parseInt(p.slice(1, 3), 16), g = parseInt(p.slice(3, 5), 16), b = parseInt(p.slice(5, 7), 16);
    return 'rgba(' + r + ',' + g + ',' + b + ',' + alpha + ')';
  }

  function zdGeom(lv) {
    var H = lv.map.length, W = lv.map[0].length;
    var cw = 330, ch = 230, pad = 7;
    var cell = Math.floor(Math.min((cw - pad * 2) / W, (ch - pad * 2) / H));
    return { cell: cell, ox: Math.floor((cw - W * cell) / 2), oy: Math.floor((ch - H * cell) / 2), cw: cw, ch: ch };
  }

  /* 地图字符 → 底色（zd 分区演示用扁平配色） */
  function mapCellColor(ch) {
    switch (ch) {
      case '#': return '#2c3440';
      case 'T': return '#8a6a4f';
      case 'C': return '#c9b48c';
      case 'c': return '#d9a7c7';
      case '=': return '#e09a3e';
      case '^': return '#c0501f';
      case 'X': return '#a93226';
      case 'u': return '#a8c4d9';
      case 'U': return '#7f9fbf';
      case 'L': return '#5f8d7a';
      default: return '#f4faf6';
    }
  }

  function zdDrawMapBase(ctx, lv, g, opt) {
    var W = lv.map[0].length, H = lv.map.length, cell = g.cell;
    ctx.fillStyle = '#dfe9e4';
    ctx.fillRect(0, 0, g.cw, g.ch);
    for (var y = 0; y < H; y++) {
      for (var x = 0; x < W; x++) {
        var ch = lv.map[y][x], px = g.ox + x * cell, py = g.oy + y * cell;
        ctx.fillStyle = mapCellColor(ch);
        ctx.fillRect(px, py, cell, cell);
      }
    }
  }

/* ---- 分区演示：三方法时间轴动画 ---- */
  var ZD_ANIM = {
    bcd: [
      { k: 'prep', a: 0, b: 0.12, step: 0, cap: '输入：原始地图（深=墙 · 棕=家具 · 橙=2cm门槛 · 深橙=3cm高槛 · 红=楼梯 · 米=地毯 · 粉=长毛毯 · 蓝=床底 · 绿=线缆）' },
      { k: 'sweep', a: 0.12, b: 0.80, step: 1, cap: '竖线从左往右扫：只是上下平移 → 沿用旧细胞；新出现「新」/ 一分为二「分」/ 二合为一「合」→ 开新细胞' },
      { k: 'raw', a: 0.80, b: 0.88, step: 2, cap: '扫完：原始细胞都是上下左右连通的单连通区域（彩色 = 合并碎块前）' },
      { k: 'final', a: 0.88, b: 1, step: 3, cap: '工程收尾：< 1㎡ 的碎细胞按最长共享边界并入邻区 → 最终分区' }
    ],
    morph: [
      { k: 'prep', a: 0, b: 0.10, step: 0, cap: '输入：原始地图' },
      { k: 'dilate', a: 0.10, b: 0.30, step: 0, cap: '① 障碍膨胀 1 格：贴着墙 / 家具的地板被“吃掉”（黄色）' },
      { k: 'flood', a: 0.30, b: 0.52, step: 1, cap: '② 剩下的核心地板做 4 连通域标号：连通的一大片 = 一个房间' },
      { k: 'return', a: 0.52, b: 0.76, step: 2, cap: '③ 被吃掉的地板按 BFS 就近归还给最近的核心连通域，边界重新贴回墙边' },
      { k: 'final', a: 0.76, b: 1, step: 3, cap: '④ 碎块并入邻区 → 最终分区' }
    ],
    water: [
      { k: 'prep', a: 0, b: 0.10, step: 0, cap: '输入：原始地图' },
      { k: 'alt', a: 0.10, b: 0.32, step: 0, cap: '① 距离变换：每个地板格到最近障碍的距离 = 海拔（越亮越高）' },
      { k: 'seeds', a: 0.32, b: 0.44, step: 1, cap: '② 山顶放种子：距离场局部极大值 + 抑制半径 R，避免一间房切太碎' },
      { k: 'flood', a: 0.44, b: 0.80, step: 2, cap: '③ 水位从高到低淹没：两片水相遇的地方就是分水岭（深线 = 分区边界）' },
      { k: 'final', a: 0.80, b: 1, step: 3, cap: '④ 碎块并入邻区 → 最终分区' }
    ]
  };
  var ZD_DUR = { bcd: 9.5, morph: 10.5, water: 11.5 };   // 1× 速度下一轮的时长（秒）

  function zdSmooth(t) { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); }

  function zdInfo(P, u) {
    var list = ZD_ANIM[P.m];
    for (var i = 0; i < list.length; i++) {
      if (u <= list[i].b + 1e-9) {
        return { idx: i, k: list[i].k, t: clamp((u - list[i].a) / (list[i].b - list[i].a), 0, 1), step: list[i].step, cap: list[i].cap };
      }
    }
    var L = list[list.length - 1];
    return { idx: list.length - 1, k: L.k, t: 1, step: L.step, cap: L.cap };
  }

  function zdHeat(t) {
    var rr = Math.round(213 + (255 - 213) * t), gg = Math.round(230 + (183 - 230) * t), bb = Math.round(226 + (3 - 226) * t);
    return 'rgb(' + rr + ',' + gg + ',' + bb + ')';
  }

  /* 预处理：每个方法要用的动画用数据（BCD 逐列事件 / 形态学波次 / 分水岭种子与海拔） */
  function zdBuild() {
    var lv = D.LEVELS[zd.levelIdx], m = zd.method;
    var g = zdGeom(lv), W = lv.map[0].length, H = lv.map.length, N = W * H;
    var gr = S.partitionZones(lv.map, { canClimb: true, cliffWorks: true }, m);
    var P = { lv: lv, m: m, g: g, W: W, H: H, gr: gr, raw: gr.debug.rawLabels || new Int32Array(N), fin: gr.labels, wall: new Uint8Array(N) };
    var x, y, i, ch, k4, nx, ny, ni;
    for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
      ch = lv.map[y][x];
      P.wall[y * W + x] = (ch === '#' || ch === 'T' || ch === '=' || ch === 'X') ? 1 : 0;
    }
    if (m === 'bcd') {
      P.cols = [];
      for (x = 0; x < W; x++) {
        var cur = []; y = 0;
        while (y < H) {
          if (P.raw[y * W + x]) {
            var y0 = y, lab = P.raw[y * W + x];
            while (y < H && P.raw[y * W + x] === lab) y++;
            cur.push({ y0: y0, y1: y - 1, label: lab, evt: 'new' });
          } else y++;
        }
        if (x > 0) {
          var prev = P.cols[x - 1];
          for (var r = 0; r < cur.length; r++) {
            (function (run) {
              var ov = prev.filter(function (p) { return !(p.y1 < run.y0 || p.y0 > run.y1); });
              var has = prev.some(function (p) { return p.label === run.label; });
              if (has) run.evt = 'cont';
              else if (ov.length >= 2) run.evt = 'merge';
              else if (ov.length === 1 && cur.some(function (q) { return q !== run && q.label === ov[0].label; })) run.evt = 'split';
              else run.evt = 'new';
            })(cur[r]);
          }
        }
        P.cols.push(cur);
      }
    } else if (m === 'morph') {
      var dg = gr.debug.grid || new Uint8Array(N);
      P.dg = dg;
      P.eatWave = new Float32Array(N);
      P.keptRank = new Float32Array(N);
      P.retRank = new Float32Array(N);
      for (y = 0; y < H; y++) for (x = 0; x < W; x++) P.eatWave[y * W + x] = (x / W) * 0.62 + (y / H) * 0.38;
      /* 核心地板：每个连通域内做 BFS，得到“泛洪波次” */
      var seen = new Uint8Array(N), wk = [], maxd = 1;
      for (i = 0; i < N; i++) {
        if (dg[i] !== 2 || seen[i]) continue;
        var lab2 = P.raw[i], q = [i], dq = [0]; seen[i] = 1; var qi = 0;
        while (qi < q.length) {
          var c = q[qi], cd = dq[qi]; qi++;
          P.keptRank[c] = cd; wk.push(c);
          if (cd > maxd) maxd = cd;
          var cx = c % W, cy = (c - cx) / W;
          for (k4 = 0; k4 < 4; k4++) {
            nx = cx + (k4 === 0 ? 1 : k4 === 1 ? -1 : 0); ny = cy + (k4 === 2 ? 1 : k4 === 3 ? -1 : 0);
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
            ni = ny * W + nx;
            if (dg[ni] === 2 && !seen[ni] && P.raw[ni] === lab2) { seen[ni] = 1; q.push(ni); dq.push(cd + 1); }
          }
        }
      }
      for (i = 0; i < wk.length; i++) P.keptRank[wk[i]] = P.keptRank[wk[i]] / maxd;
      /* 被吃掉的地板：从核心地板出发的多源 BFS，得到“归还波次” */
      var seenE = new Uint8Array(N), q2 = [], d2 = [], maxr = 1, qi2 = 0;
      for (i = 0; i < N; i++) if (dg[i] === 2) { q2.push(i); d2.push(0); seenE[i] = 1; }
      while (qi2 < q2.length) {
        var c2 = q2[qi2], cd2 = d2[qi2]; qi2++;
        if (dg[c2] === 1) { P.retRank[c2] = cd2; if (cd2 > maxr) maxr = cd2; }
        var cx2 = c2 % W, cy2 = (c2 - cx2) / W;
        for (k4 = 0; k4 < 4; k4++) {
          nx = cx2 + (k4 === 0 ? 1 : k4 === 1 ? -1 : 0); ny = cy2 + (k4 === 2 ? 1 : k4 === 3 ? -1 : 0);
          if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
          ni = ny * W + nx;
          if (dg[ni] === 1 && !seenE[ni]) { seenE[ni] = 1; q2.push(ni); d2.push(cd2 + 1); }
        }
      }
      for (i = 0; i < N; i++) if (dg[i] === 1) P.retRank[i] = P.retRank[i] / maxr;
    } else {
      P.dist = gr.debug.dist; P.maxD = gr.debug.maxD || 1;
      P.seeds = gr.debug.seeds || []; P.seedR = gr.debug.seedR || 0;
    }
    return P;
  }

  function zdDrawC0(P) {
    var ctx = $('#zd-c0').getContext('2d');
    zdDrawMapBase(ctx, P.lv, P.g);
    $('#zd-cap0').textContent = '① 输入：原始地图（深=墙 · 棕=家具 · 橙=2cm门槛 · 深橙=3cm高槛 · 红=楼梯 · 米=地毯 · 粉=长毛毯 · 蓝=床底 · 绿=线缆）';
  }

  /* 中间过程（图 1）：按进度 u 画 */
  function zdDrawC1(P, u) {
    var ctx = $('#zd-c1').getContext('2d'), g = P.g, W = P.W, H = P.H, cell = g.cell, m = P.m;
    var ph = zdInfo(P, u);
    var x, y, i, px, py, lab;
    ctx.fillStyle = '#dfe9e4'; ctx.fillRect(0, 0, g.cw, g.ch);
    if (m === 'bcd') {
      var p = ph.k === 'sweep' ? ph.t : (ph.k === 'prep' ? 0 : 1);
      var xf = p * W, xi = Math.floor(xf);
      for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        i = y * W + x; px = g.ox + x * cell; py = g.oy + y * cell;
        if (P.wall[i]) { ctx.fillStyle = '#2c3440'; ctx.fillRect(px, py, cell, cell); continue; }
        lab = P.raw[i];
        if (x < xi || (x === xi && p >= 1)) ctx.fillStyle = lab ? zoneHex(lab, 0.92) : '#f4faf6';
        else if (x === xi) ctx.fillStyle = lab ? zoneHex(lab, 0.98) : '#f4faf6';
        else ctx.fillStyle = '#eef7f1';
        ctx.fillRect(px, py, cell, cell);
        if (x === xi && p < 1) { ctx.fillStyle = 'rgba(255,255,255,.36)'; ctx.fillRect(px, py, cell, cell); }
      }
      if (p < 1) {
        var lx = g.ox + xf * cell;
        ctx.fillStyle = 'rgba(14,138,109,.85)';
        ctx.fillRect(Math.round(lx) - 1, g.oy - 1, 2, H * cell + 2);
        if (P.cols[xi] && p > 0) {
          ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
          P.cols[xi].forEach(function (r) {
            if (r.evt === 'cont') return;
            var cy = g.oy + ((r.y0 + r.y1 + 1) / 2) * cell;
            var bx = Math.min(lx + 8, g.cw - 9);
            var col = r.evt === 'merge' ? '#c2410c' : (r.evt === 'split' ? '#7048e8' : '#0b6b56');
            ctx.beginPath(); ctx.arc(bx, cy, 5.6, 0, Math.PI * 2);
            ctx.fillStyle = '#fff'; ctx.fill(); ctx.strokeStyle = col; ctx.lineWidth = 1.5; ctx.stroke();
            ctx.fillStyle = col; ctx.font = '700 9px "Microsoft YaHei", sans-serif';
            ctx.fillText(r.evt === 'merge' ? '合' : (r.evt === 'split' ? '分' : '新'), bx, cy + 0.5);
          });
          ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
        }
      }
    } else if (m === 'morph') {
      var dg = P.dg;
      var tDil = ph.k === 'prep' ? 0 : (ph.k === 'dilate' ? ph.t : 1);
      var tFlood = ph.k === 'flood' ? ph.t : (ph.k === 'return' || ph.k === 'final' ? 1 : 0);
      var tRet = ph.k === 'return' ? ph.t : (ph.k === 'final' ? 1 : 0);
      for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        i = y * W + x; px = g.ox + x * cell; py = g.oy + y * cell;
        var v = dg[i];
        if (v === 0) { ctx.fillStyle = '#2c3440'; ctx.fillRect(px, py, cell, cell); continue; }
        if (v === 1) {
          if (tRet > 0 && P.retRank[i] <= tRet) ctx.fillStyle = zoneHex(P.raw[i] || 1, 0.92);
          else if (tDil > 0 && P.eatWave[i] <= tDil) ctx.fillStyle = '#f6c453';
          else ctx.fillStyle = '#f4faf6';
        } else {
          if (tFlood > 0 && P.keptRank[i] <= tFlood) ctx.fillStyle = zoneHex(P.raw[i] || 1, 0.92);
          else ctx.fillStyle = '#c3e8d8';
        }
        ctx.fillRect(px, py, cell, cell);
      }
    } else {
      var dist = P.dist, maxD = P.maxD, seeds = P.seeds;
      var tAlt = ph.k === 'prep' ? 0 : (ph.k === 'alt' ? ph.t : 1);
      var tSeed = ph.k === 'seeds' ? ph.t : (ph.k === 'flood' || ph.k === 'final' ? 1 : 0);
      var tFlood = ph.k === 'flood' ? ph.t : (ph.k === 'final' ? 1 : 0);
      var L = maxD * (1 - tFlood);   // 水位：dist >= L 的格子已被淹
      for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        i = y * W + x; px = g.ox + x * cell; py = g.oy + y * cell;
        if (P.wall[i]) { ctx.fillStyle = '#2c3440'; ctx.fillRect(px, py, cell, cell); continue; }
        var d = Math.max(0, dist[i]), t = d / maxD;
        if (tFlood > 0 && d >= L) {
          ctx.fillStyle = zoneHex(P.raw[i] || 1, 0.92);
          ctx.fillRect(px, py, cell, cell);
          if (d < L + 1.3) { ctx.fillStyle = 'rgba(255,255,255,.42)'; ctx.fillRect(px, py, cell, cell); }
        } else if (tAlt > 0 && t <= tAlt) {
          ctx.fillStyle = zdHeat(t);
          ctx.fillRect(px, py, cell, cell);
        } else {
          ctx.fillStyle = '#f4faf6'; ctx.fillRect(px, py, cell, cell);
        }
      }
      if (tFlood > 0) {
        /* 分水岭边界：两侧都已被淹且标签不同 */
        ctx.fillStyle = 'rgba(31,42,38,.55)';
        for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
          i = y * W + x;
          if (P.wall[i] || Math.max(0, dist[i]) < L) continue;
          var l1 = P.raw[i];
          if (!l1) continue;
          px = g.ox + x * cell; py = g.oy + y * cell;
          if (x + 1 < W && !P.wall[i + 1] && P.raw[i + 1] && P.raw[i + 1] !== l1 && Math.max(0, dist[i + 1]) >= L) ctx.fillRect(px + cell - 1, py, 2, cell);
          if (y + 1 < H && !P.wall[i + W] && P.raw[i + W] && P.raw[i + W] !== l1 && Math.max(0, dist[i + W]) >= L) ctx.fillRect(px, py + cell - 1, cell, 2);
        }
      }
      if (tSeed > 0 && seeds.length) {
        /* 种子：山顶逐个弹出 */
        ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
        seeds.forEach(function (sd, si) {
          var pop = clamp(tSeed * seeds.length * 1.6 - si, 0, 1);
          if (pop <= 0) return;
          var sx = g.ox + (sd.x + 0.5) * cell, sy = g.oy + (sd.y + 0.5) * cell;
          var rr = Math.max(4.2, cell * 0.52) * (0.6 + 0.4 * pop);
          ctx.beginPath(); ctx.arc(sx, sy, rr, 0, Math.PI * 2);
          ctx.fillStyle = 'rgba(255,255,255,.95)'; ctx.fill();
          ctx.strokeStyle = '#d6336c'; ctx.lineWidth = 1.8; ctx.stroke();
          ctx.beginPath(); ctx.arc(sx, sy, rr + 2.5 + 2 * Math.sin(pop * Math.PI), 0, Math.PI * 2);
          ctx.strokeStyle = 'rgba(214,51,108,.45)'; ctx.lineWidth = 1; ctx.stroke();
          ctx.fillStyle = '#b0255a'; ctx.font = '700 ' + Math.max(8, Math.round(rr * 1.05)) + 'px "Microsoft YaHei", sans-serif';
          ctx.fillText(String(si + 1), sx, sy + 0.5);
        });
        ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
      }
    }
  }

  /* 最终分区（图 2）：alpha 淡入 */
  function zdDrawC2(P, alpha) {
    var ctx = $('#zd-c2').getContext('2d'), g = P.g, W = P.W, H = P.H, cell = g.cell;
    var x, y, i, px, py, ch, lab;
    ctx.fillStyle = '#dfe9e4'; ctx.fillRect(0, 0, g.cw, g.ch);
    for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
      i = y * W + x; ch = P.lv.map[y][x]; px = g.ox + x * cell; py = g.oy + y * cell;
      ctx.fillStyle = mapCellColor(ch);
      ctx.fillRect(px, py, cell, cell);
    }
    if (alpha <= 0) return;
    ctx.globalAlpha = alpha;
    for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
      i = y * W + x;
      if (P.wall[i]) continue;
      lab = P.fin[i]; px = g.ox + x * cell; py = g.oy + y * cell;
      ctx.fillStyle = lab ? zoneHex(lab, 0.95) : '#f4faf6';
      ctx.fillRect(px, py, cell, cell);
      if (lab && x + 1 < W && P.fin[i + 1] && P.fin[i + 1] !== lab) {
        ctx.fillStyle = 'rgba(31,42,38,.55)';
        ctx.fillRect(px + cell - 1, py, 2, cell);
      }
    }
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.font = '700 ' + Math.max(9, Math.round(cell * 0.95)) + 'px "Microsoft YaHei", sans-serif';
    P.gr.zones.forEach(function (z) {
      if (z.cells < 6) return;
      var zx = g.ox + (z.cx / S.CS) * cell, zy = g.oy + (z.cy / S.CS) * cell;
      var rr = Math.max(9, cell * 0.62);
      ctx.beginPath(); ctx.arc(zx, zy, rr, 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(255,255,255,.9)'; ctx.fill();
      ctx.fillStyle = '#1f2a26';
      ctx.fillText(String(z.id), zx, zy + 0.5);
    });
    ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
    ctx.globalAlpha = 1;
  }

  function zdFinalAlpha(P, u) {
    var list = ZD_ANIM[P.m], last = list[list.length - 1];
    if (u <= last.a) return 0;
    return zdSmooth(clamp((u - last.a) / ((1 - last.a) * 0.6), 0, 1));
  }

  function zdPrep() {
    var key = zd.levelIdx + '|' + zd.method;
    if (zd.cacheKey !== key || !zd.P) {
      zd.P = zdBuild(); zd.cacheKey = key;
      var P = zd.P, m = P.m;
      $$('#zd-tabs .zdt').forEach(function (b) { b.classList.toggle('on', b.dataset.m === m); });
      zdDrawC0(P);
      if (m === 'bcd') $('#zd-cap1').textContent = '② 竖线从左往右扫：连通性一变就切新细胞（彩色 = 合并碎块前的原始细胞，共 ' + (P.gr.debug.rawMax || 0) + ' 个）';
      else if (m === 'morph') $('#zd-cap1').textContent = '② 障碍膨胀 1 格：绿色 = 剩下的核心地板，黄色 = 被膨胀吃掉的地板（之后就近归还）';
      else $('#zd-cap1').textContent = '② 距离变换：越亮 = 离障碍越远（最大 ' + P.maxD + ' 格）；在山顶放种子（抑制半径 R = ' + Math.max(3, Math.round(P.maxD * 0.6)) + ' 格）';
      $('#zd-cap2').textContent = '③ 最终分区（< 1㎡ 的碎块并入邻区）+ 编号与面积';
      var steps = ZD_STEPS[m];
      $('#zd-steps').innerHTML = steps.map(function (st, si) {
        return '<div class="zd-step" data-i="' + si + '"><b>' + st[0] + '</b>' + st[1] + '</div>';
      }).join('');
      var totalArea = P.gr.zones.reduce(function (a, z) { return a + z.area; }, 0);
      var areas = P.gr.zones.map(function (z) { return z.id + '·' + z.area.toFixed(1) + '㎡'; }).join('  ');
      $('#zd-note').textContent = '本关（' + P.lv.name + '）+ ' + ZONE_NAME[m] + ' → 共 ' + P.gr.zones.length + ' 个分区，总面积 ' + totalArea.toFixed(1) + ' ㎡：' + areas + '。机器人会一个区一个区地走弓字，区与区之间用路径规划（A*）走过去。';
      zd.lastPhase = '';
    }
    return zd.P;
  }

  function zdDraw() {
    var P = zdPrep(), u = zd.u;
    var ph = zdInfo(P, u);
    zdDrawC1(P, u);
    zdDrawC2(P, zdFinalAlpha(P, u));
    var tag = ph.k + '|' + ph.idx;
    if (zd.lastPhase !== tag) {
      zd.lastPhase = tag;
      $('#zd-phase').textContent = ph.cap;
      $$('#zd-steps .zd-step').forEach(function (el, si) {
        el.classList.toggle('on', si === ph.step);
        el.classList.toggle('dim', si !== ph.step);
      });
    }
    var prog = Math.round(u * 1000);
    if (zd.lastProg !== prog) { zd.lastProg = prog; $('#zd-prog').value = String(prog); }
    $('#zd-play').textContent = zd.playing ? '⏸ 暂停' : (u >= 1 ? '▶ 重播' : '▶ 播放');
  }

  function zdStop() { if (zd.raf) cancelAnimationFrame(zd.raf); zd.raf = 0; }
  function zdTick(ts) {
    if (!zd.playing) return;
    if (!zd.last) zd.last = ts;
    var dt = Math.min(0.05, (ts - zd.last) / 1000);
    zd.last = ts;
    zd.u += dt / (ZD_DUR[zd.method] || 10) * zd.speed;
    if (zd.u >= 1) { zd.u = 1; zd.playing = false; }
    zdDraw();
    if (zd.playing) zd.raf = requestAnimationFrame(zdTick); else zd.raf = 0;
  }
  function zdStart() { zdStop(); zd.playing = true; zd.last = 0; zdDraw(); zd.raf = requestAnimationFrame(zdTick); }
  function zdReplay() { zd.u = 0; zdStart(); }
  function zdToggle() {
    if (zd.playing) { zd.playing = false; zdStop(); zdDraw(); }
    else { if (zd.u >= 1) zd.u = 0; zdStart(); }
  }
  function zdNextStep() {
    var P = zdPrep(); zd.playing = false; zdStop();
    var list = ZD_ANIM[P.m], next = 1, i;
    for (i = 0; i < list.length; i++) { if (list[i].a > zd.u + 0.002) { next = list[i].a; break; } }
    if (next < 1) next = Math.min(1, next + 0.004);
    zd.u = next; zdDraw();
  }

  function openZoneDemo(levelIdx, method) {
    zd.levelIdx = (levelIdx == null) ? state.levelIdx : levelIdx;
    zd.method = method || 'bcd';
    $('#zd-level').value = String(zd.levelIdx);
    $('#zonedemo').hidden = false;
    zd.u = 0; zdPrep(); zdDraw(); zdStart();
  }
  function closeZoneDemo() { zdStop(); zd.playing = false; $('#zonedemo').hidden = true; }

  /* ===================== 浮层：发展史 ===================== */
  function hsTagClass(tag) {
    if (/论文/.test(tag)) return 't-paper';
    if (/开源/.test(tag)) return 't-oss';
    if (/产品/.test(tag)) return 't-prod';
    return 't-alg';
  }
  function buildHistory() {
    var box = $('#hs-body');
    box.innerHTML = D.HISTORY.map(function (h) {
      var links = [];
      if (h.repo) links.push('<a class="hs-repo" href="https://github.com/' + esc(h.repo) + '" target="_blank" rel="noopener">GitHub · ' + esc(h.repo) + '</a>');
      if (h.url) links.push('<a class="hs-ext" href="' + esc(h.url) + '" target="_blank" rel="noopener">论文 / 页面 ↗</a>');
      if (h.link) links.push('<button class="hs-try" data-opt="' + esc(h.link) + '">在游戏里试试 →</button>');
      return '<div class="hs-item">' +
        '<div class="hs-top"><span class="hs-year">' + h.year + '</span><span class="hs-tag ' + hsTagClass(h.tag) + '">' + esc(h.tag) + '</span></div>' +
        '<div class="hs-title">' + esc(h.title) + '</div>' +
        (h.cite ? '<div class="hs-cite">' + esc(h.cite) + '</div>' : '') +
        '<div class="hs-text">' + esc(h.text) + '</div>' +
        (links.length ? '<div class="hs-links">' + links.join('') + '</div>' : '') +
        '</div>';
    }).join('');
    $$('.hs-try', box).forEach(function (b) {
      b.addEventListener('click', function () { jumpToOption(b.dataset.opt); });
    });
  }
  function openHistory() { $('#history').hidden = false; }
  function closeHistory() { $('#history').hidden = true; }

  /* ===================== 浮层：SLAM 动画讲解 ===================== */
  function openSlamDemo(id, mods) {
    if (!window.RLSlamDemo) return;
    closeHistory(); closeZoneDemo(); $('#bay').hidden = true;
    var cur = state.sw.nav;
    var picked = id || (cur ? cur.id : null) || 'nav-carto';
    var fromPanel = !!(cur && cur.id === picked);
    window.RLSlamDemo.open({
      id: picked,
      mods: mods || (fromPanel ? cur.mods : []),
      getNav: function () { return state.sw.nav; },
      onMods: function (m2, sid) {
        if (state.sw.nav && state.sw.nav.id === sid) {
          state.sw.nav = D.makeSel('nav', sid, m2);
          sanitizeSw();
          if (state.screen === 'software') renderSoftware();
        }
      }
    });
  }

  function findOption(optId) {
    for (var i = 0; i < D.LAYERS.length; i++) {
      var k = D.LAYERS[i].key, cats = D.TREE[k].cats;
      for (var c = 0; c < cats.length; c++) {
        for (var n = 0; n < cats[c].nodes.length; n++) {
          if (cats[c].nodes[n].id === optId) return { layer: k, cat: cats[c], node: cats[c].nodes[n] };
        }
      }
    }
    return null;
  }

  function jumpToOption(optId) {
    var f = findOption(optId);
    if (!f) return;
    closeHistory(); closeZoneDemo(); if (window.RLSlamDemo) window.RLSlamDemo.close(); $('#bay').hidden = true;
    if (state.screen !== 'software') { renderSoftware(); show('software'); }
    state.open = f.layer;
    state.openCat[f.layer] = f.cat.id;
    if (D.optionAvailable(f.node, state.build, state.sw)) {
      state.sw[f.layer] = D.makeSel(f.layer, f.node.id, []);
      sanitizeSw();
    }
    renderSoftware();
    var el = document.getElementById('opt-' + optId);
    if (el) {
      try { el.scrollIntoView({ block: 'nearest' }); } catch (e) { /* ignore */ }
      el.classList.add('flash');
      setTimeout(function () { el.classList.remove('flash'); }, 2000);
    }
  }

  /* ===================== 画图工具：地图 / 灰尘 / 机器人 ===================== */
  function geomFor(res, maxW, maxH, pad) {
    pad = pad == null ? 12 : pad;
    var cell = Math.floor(Math.min((maxW - pad * 2) / res.W, (maxH - pad * 2) / res.H));
    if (cell < 4) cell = 4;
    return { cell: cell, pad: pad, cw: res.W * cell + pad * 2, ch: res.H * cell + pad * 2 };
  }

  function makeBase(res, g) {
    var cv = document.createElement('canvas');
    cv.width = g.cw; cv.height = g.ch;
    var c = cv.getContext('2d'), cell = g.cell, pad = g.pad;
    c.fillStyle = '#d8ceb8';
    c.fillRect(0, 0, g.cw, g.ch);
    var zl = (res.zones && res.zones.labels) ? res.zones.labels : null;
    for (var y = 0; y < res.H; y++) {
      for (var x = 0; x < res.W; x++) {
        var ch = res.map[y][x];
        var px = pad + x * cell, py = pad + y * cell;
        if (ch === '#') {
          c.fillStyle = '#2c3440';
          c.fillRect(px, py, cell, cell);
        } else if (ch === 'T') {
          c.fillStyle = '#8a6a4f';
          c.fillRect(px, py, cell, cell);
          c.fillStyle = '#74573f';
          c.fillRect(px + cell * 0.14, py + cell * 0.14, cell * 0.72, cell * 0.72);
        } else if (ch === 'C') {
          c.fillStyle = '#c9b48c';
          c.fillRect(px, py, cell, cell);
          c.strokeStyle = '#b8a077';
          c.lineWidth = Math.max(1, cell * 0.08);
          c.beginPath();
          c.moveTo(px, py + cell * 0.5); c.lineTo(px + cell, py + cell * 0.5);
          c.stroke();
        } else if (ch === '=') {
          c.fillStyle = '#e09a3e';
          c.fillRect(px, py, cell, cell);
          c.fillStyle = '#b8721a';
          for (var k = 0; k < 3; k++) c.fillRect(px + cell * (0.12 + k * 0.3), py, cell * 0.12, cell);
        } else if (ch === 'X') {
          c.fillStyle = '#a93226';
          c.fillRect(px, py, cell, cell);
          c.strokeStyle = '#7e241b';
          c.lineWidth = Math.max(1, cell * 0.1);
          c.beginPath();
          c.moveTo(px + cell * 0.2, py + cell * 0.2); c.lineTo(px + cell * 0.8, py + cell * 0.8);
          c.moveTo(px + cell * 0.8, py + cell * 0.2); c.lineTo(px + cell * 0.2, py + cell * 0.8);
          c.stroke();
        } else if (ch === 'u' || ch === 'U') {
          // 净高家具：u 沙发底 12cm / U 床底 10cm（带横条纹）
          c.fillStyle = ch === 'u' ? '#a8c4d9' : '#7f9fbf';
          c.fillRect(px, py, cell, cell);
          c.strokeStyle = ch === 'u' ? '#7fa3bf' : '#5d80a3';
          c.lineWidth = Math.max(1, cell * 0.07);
          c.beginPath();
          if (ch === 'u') { c.moveTo(px + cell * 0.15, py + cell * 0.3); c.lineTo(px + cell * 0.85, py + cell * 0.3); c.moveTo(px + cell * 0.15, py + cell * 0.7); c.lineTo(px + cell * 0.85, py + cell * 0.7); }
          else { for (var ku = 0; ku < 3; ku++) { c.moveTo(px + cell * 0.1, py + cell * (0.25 + ku * 0.25)); c.lineTo(px + cell * 0.9, py + cell * (0.25 + ku * 0.25)); } }
          c.stroke();
        } else if (ch === 'c') {
          // 长毛地毯：粉色波浪
          c.fillStyle = '#d9a7c7';
          c.fillRect(px, py, cell, cell);
          c.strokeStyle = '#bf86aa';
          c.lineWidth = Math.max(1, cell * 0.08);
          c.beginPath();
          c.moveTo(px, py + cell * 0.5); c.lineTo(px + cell * 0.35, py + cell * 0.35); c.lineTo(px + cell * 0.7, py + cell * 0.65); c.lineTo(px + cell, py + cell * 0.5);
          c.stroke();
        } else if (ch === '^') {
          // 3cm 高门槛：深橙双线
          c.fillStyle = '#c0501f';
          c.fillRect(px, py, cell, cell);
          c.fillStyle = '#8f3712';
          for (var kh = 0; kh < 2; kh++) c.fillRect(px + cell * (0.18 + kh * 0.4), py, cell * 0.14, cell);
        } else if (ch === 'L') {
          // 线缆 / 拖鞋：绿灰底 + 弯线
          c.fillStyle = '#5f8d7a';
          c.fillRect(px, py, cell, cell);
          c.strokeStyle = '#3f6557';
          c.lineWidth = Math.max(1, cell * 0.1);
          c.beginPath();
          c.moveTo(px + cell * 0.15, py + cell * 0.75); c.quadraticCurveTo(px + cell * 0.5, py + cell * 0.1, px + cell * 0.85, py + cell * 0.6);
          c.stroke();
        } else {
          c.fillStyle = '#e9f4ee';
          c.fillRect(px, py, cell, cell);
          if (zl) {
            var lab = zl[y * res.W + x];
            if (lab) { c.fillStyle = zoneHex(lab, 0.5); c.fillRect(px, py, cell, cell); }
          }
        }
      }
    }
    // 分区编号 + 面积
    if (res.zones && res.zones.list) {
      c.textAlign = 'center'; c.textBaseline = 'middle';
      c.font = '700 ' + Math.max(9, Math.round(cell * 1.05)) + 'px "Microsoft YaHei", sans-serif';
      res.zones.list.forEach(function (z) {
        if (z.cells < 10) return;
        var zx = pad + z.cx / res.CS * cell, zy = pad + z.cy / res.CS * cell;
        var rr = Math.max(9, cell * 0.66);
        c.beginPath(); c.arc(zx, zy, rr, 0, Math.PI * 2);
        c.fillStyle = 'rgba(255,255,255,.88)'; c.fill();
        c.fillStyle = '#1f2a26';
        c.fillText(String(z.id), zx, zy + 0.5);
      });
      c.textAlign = 'left'; c.textBaseline = 'alphabetic';
    }
    // 充电座
    var dx = pad + res.dock.x / res.CS * cell, dy = pad + res.dock.y / res.CS * cell;
    c.fillStyle = '#1f8a70';
    c.beginPath(); c.arc(dx, dy, cell * 0.46, 0, Math.PI * 2); c.fill();
    c.fillStyle = '#fff';
    c.beginPath(); c.arc(dx, dy, cell * 0.2, 0, Math.PI * 2); c.fill();
    return cv;
  }

  /* 把“还没扫的灰尘”画上去（simT 时刻尚未清洁的格子） */
  function drawDirt(ctx, res, g, simT) {
    var cell = g.cell, pad = g.pad, W = res.W, H = res.H;
    for (var y = 0; y < H; y++) {
      var row = res.map[y];
      for (var x = 0; x < W; x++) {
        var ch = row[x];
        if (ch !== '.' && ch !== 'C') continue;
        var i = y * W + x;
        var ct = res.cleanT[i];
        if (ct >= 0 && ct <= simT) continue; // 已扫干净
        var px = pad + x * cell, py = pad + y * cell;
        if (ch === '.') {
          ctx.fillStyle = '#d9c4a0';
          ctx.fillRect(px, py, cell, cell);
          ctx.fillStyle = '#c9b088';
          ctx.fillRect(px + cell * 0.2, py + cell * 0.2, cell * 0.28, cell * 0.28);
        } else {
          ctx.fillStyle = '#b99f76';
          ctx.fillRect(px, py, cell, cell);
        }
      }
    }
  }

  function drawRobot(ctx, g, res, p, th) {
    var px = g.pad + p.x / res.CS * g.cell, py = g.pad + p.y / res.CS * g.cell;
    var r = g.cell * 0.6;
    ctx.save();
    ctx.translate(px, py);
    ctx.fillStyle = 'rgba(0,0,0,.2)';
    ctx.beginPath(); ctx.arc(1, 1.6, r, 0, Math.PI * 2); ctx.fill();
    ctx.rotate(th);
    ctx.fillStyle = '#ff6b1a';
    ctx.beginPath(); ctx.arc(0, 0, r, 0, Math.PI * 2); ctx.fill();
    ctx.lineWidth = 1.6; ctx.strokeStyle = '#fff'; ctx.stroke();
    ctx.fillStyle = '#fff';
    ctx.beginPath();
    ctx.moveTo(r * 0.92, 0); ctx.lineTo(r * 0.22, -r * 0.42); ctx.lineTo(r * 0.22, r * 0.42);
    ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  function posAt(res, t) {
    var tr = res.trace;
    if (!tr.length) return { x: res.dock.x, y: res.dock.y, cleaned: 0, battery: 100, collisions: 0 };
    if (t <= tr[0].t) return tr[0];
    var last = tr[tr.length - 1];
    if (t >= last.t) return last;
    var lo = 0, hi = tr.length - 1;
    while (hi - lo > 1) {
      var mid = (lo + hi) >> 1;
      if (tr[mid].t <= t) lo = mid; else hi = mid;
    }
    var a = tr[lo], b = tr[hi];
    var f = (t - a.t) / Math.max(1e-6, b.t - a.t);
    return {
      x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f,
      cleaned: Math.round(a.cleaned + (b.cleaned - a.cleaned) * f),
      battery: a.battery + (b.battery - a.battery) * f,
      collisions: a.collisions
    };
  }

  /* ===================== 第三步：试运行回放 ===================== */
  function planText() {
    return SW_KEYS.map(function (k) { return selText(state.sw[k]); }).join(' · ');
  }

  function startSim() {
    var lv = level();
    var res = S.runSimulation(lv, state.build, state.sw, SEED);
    state.result = res;
    show('sim');

    var ptxt = planText();
    $('#sim-plan').textContent = ptxt;
    $('#sim-plan').title = ptxt;
    $('#sim-state').textContent = '试运行中…';
    var logBox = $('#sim-log');
    logBox.innerHTML = '';
    $('#live-time').textContent = '0s';
    $('#live-cov').textContent = '0%';
    $('#live-batt').textContent = '100%';
    $('#live-col').textContent = '0 次';
    $('#live-zone').textContent = res.zones ? (res.zones.list.length + ' 个') : '—';

    var cv = $('#sim-canvas');
    var g = geomFor(res, 860, 500, 12);
    cv.width = g.cw; cv.height = g.ch;
    var ctx = cv.getContext('2d');
    var base = makeBase(res, g);
    var total = 0;
    for (var yy = 0; yy < res.H; yy++) for (var xx = 0; xx < res.W; xx++) {
      var ch = res.map[yy][xx];
      if (ch === '.' || ch === 'C' || ch === 'c' || ch === 'u' || ch === 'U' || ch === 'L') total++;
    }

    var duration = Math.max(0.1, res.time);
    var span = Math.min(24, Math.max(10, duration * 0.06));
    var rate = duration / span;

    var narr = [{ t: 0, text: '出发：按「' + state.sw.cover.name + '」开始清扫' }];
    if (res.zones) narr.push({ t: 0.2, text: '分区法 ' + ZONE_NAME[res.zones.method] + '：把家切成 ' + res.zones.list.length + ' 个区' });
    var goalPct = Math.round(lv.goal * 100);
    var marks = [25, 50, 75, goalPct].filter(function (m, i, a) { return m < goalPct || m === goalPct; })
      .filter(function (m, i, a) { return a.indexOf(m) === i; }).sort(function (a, b) { return a - b; });
    var ci = 0, bi = 0, lastCol = 0;
    var battMarks = [50, 20];
    for (var ti = 0; ti < res.trace.length; ti++) {
      var ts = res.trace[ti];
      var pct = ts.cleaned / Math.max(1, total) * 100;
      while (ci < marks.length && pct >= marks[ci]) {
        narr.push({ t: ts.t, text: '覆盖率达到 ' + marks[ci] + '% 了' });
        ci++;
      }
      while (bi < battMarks.length && ts.battery <= battMarks[bi]) {
        narr.push({ t: ts.t, text: '电量降到 ' + Math.round(ts.battery) + '%' });
        bi++;
      }
      if (ts.collisions > lastCol) {
        lastCol = ts.collisions;
        if (lastCol <= 3 || lastCol % 10 === 0) narr.push({ t: ts.t, text: '撞上障碍（第 ' + lastCol + ' 次碰撞）' });
      }
    }
    var events = (res.events || []).concat(narr).sort(function (a, b) { return a.t - b.t; });
    var evIdx = 0;
    var lastTh = -Math.PI / 2;

    function headingAt(t) {
      var p1 = posAt(res, Math.max(0, t - 0.35)), p2 = posAt(res, t);
      var dx = p2.x - p1.x, dy = p2.y - p1.y;
      if (dx * dx + dy * dy > 0.0004) lastTh = Math.atan2(dy, dx);
      return lastTh;
    }

    function draw(simT) {
      ctx.drawImage(base, 0, 0);
      drawDirt(ctx, res, g, simT);
      var p = posAt(res, simT);
      drawRobot(ctx, g, res, p, headingAt(simT));
      $('#live-time').textContent = Math.round(simT) + 's';
      $('#live-cov').textContent = Math.round(Math.min(1, p.cleaned / Math.max(1, total)) * 100) + '%';
      $('#live-batt').textContent = Math.max(0, Math.round(p.battery)) + '%';
      $('#live-col').textContent = p.collisions + ' 次';
    }

    var t0 = null;
    function tick(now) {
      if (state.screen !== 'sim' || state.result !== res) { anim = null; return; }
      if (t0 == null) t0 = now;
      var simT = Math.min(duration, (now - t0) / 1000 * rate);
      draw(simT);
      while (evIdx < events.length && events[evIdx].t <= simT) {
        var e = events[evIdx++];
        var line = document.createElement('div');
        line.className = 'log-line';
        line.innerHTML = '<span class="lt">' + Math.round(e.t) + 's</span><span>' + esc(e.text) + '</span>';
        logBox.appendChild(line);
        while (logBox.children.length > 12) logBox.removeChild(logBox.firstChild);
      }
      if (simT >= duration) { anim = null; showResult(); return; }
      anim = requestAnimationFrame(tick);
    }
    if (anim) cancelAnimationFrame(anim);
    draw(0);
    anim = requestAnimationFrame(tick);
  }

  function skipSim() {
    if (state.screen !== 'sim') return;
    if (anim) cancelAnimationFrame(anim);
    anim = null;
    showResult();
  }

  /* ===================== 结果 & 诊断 ===================== */
  function reasonText(r, lv) {
    var goal = Math.round(lv.goal * 100);
    if (r.success) return '覆盖率 ' + r.coverage + '%，并且自己回到了充电座（限时 ' + lv.minutes + ' 分钟）。';
    if (r.reason === 'fall') return '机器人从楼梯口摔了下去——它看不见“脚下有落差”。';
    if (r.reason === 'noDock') return '地面扫到覆盖率 ' + r.coverage + '%，但回充这一步没完成：它没法自己回到充电座。';
    if (r.reason === 'battery') return '电量耗尽，清扫中断（覆盖率 ' + r.coverage + '%）。';
    if (r.reason === 'stuck') return '机器人找不到回充电座的路，被困住了（覆盖率 ' + r.coverage + '%）。';
    if (r.reason === 'timeout') return '限时 ' + lv.minutes + ' 分钟到了，还没扫完并回到充电座（覆盖率 ' + r.coverage + '%）。';
    if (r.reason === 'docked') return '回到了充电座，但覆盖率 ' + r.coverage + '% 没达到 ' + goal + '% 的目标。';
    return '试运行结束：覆盖率 ' + r.coverage + '%。';
  }

  function diagnose(r, lv) {
    var out = [];
    var b = state.build, sw = state.sw, cfg = r.cfg || {};
    var cov = r.coverage, goal = Math.round(lv.goal * 100);
    var hasEqu = lv.map.some(function (row) { return row.indexOf('=') >= 0; });
    var hasCarpet = lv.map.some(function (row) { return row.indexOf('C') >= 0; });
    var hasStair = lv.map.some(function (row) { return row.indexOf('X') >= 0; });
    var hasHighStep = lv.map.some(function (row) { return row.indexOf('^') >= 0; });
    var hasLongCarpet = lv.map.some(function (row) { return row.indexOf('c') >= 0; });
    var hasCable = lv.map.some(function (row) { return row.indexOf('L') >= 0; });
    var hasLowFurn = lv.map.some(function (row) { return row.indexOf('u') >= 0 || row.indexOf('U') >= 0; });

    /* —— 跌落 / 悬崖传感器 —— */
    if (r.reason === 'fall') {
      if (!hasSensor('sensor-cliff')) {
        out.push('楼梯口下面是空的：没有「悬崖传感器」就探测不到落差。回硬件页装上「悬崖传感器」，机器人走到台阶边才会当成禁区绕开。');
      } else if (!cfg.cliffWorks) {
        out.push('悬崖传感器装了但没朝前（当前 ' + R3.facingText(posOf('sensor-cliff')) + '，有效范围 ±45°）：进「3D 装配台」把它转回车头前方，否则它会开过去跌落。');
      } else {
        out.push('悬崖传感器被门槛 / 地毯挡住失效了：检查关卡里是不是同时有楼梯和地毯。');
      }
    }
    if (r.reason === 'noDock') {
      if (sw.dock && sw.dock.id === 'dock-manual') {
        out.push('「人工抱回」不算自动回充：扫完还得人来抱。换成「红外导引回充」（需要回充红外接收 + 红外避障/ToF/雷达），或者「沿墙搜索回充」。');
      } else {
        out.push('回充路线没走通：检查回充模块需要的传感器是否都装了。');
      }
    }
    if (r.reason === 'battery') {
      out.push('电量不够：总功率 ' + D.totalPower(b).toFixed(1) + 'W，电池 ' + b.battery.wh + 'Wh，续航约 ' + D.runtimeMin(b) + ' 分钟，撑不到扫完并回充。换容量更大的电池，或换省电的组合（例如滚刷换回普通吸口）。');
    }
    /* —— 避障退化 —— */
    if (cfg.avoidEff && sw.avoid && cfg.avoidEff !== sw.avoid.id && r.reason !== 'fall') {
      var av = sw.avoid;
      var badS = [];
      (av.node && av.node.req ? [] : []);
      ['sensor-ir', 'sensor-tof', 'sensor-camera', 'sensor-bump', 'sensor-cliff'].forEach(function (id) {
        if (hasSensor(id) && R3.DIR_SENSORS.indexOf(id) >= 0 && !facingOk(id)) badS.push(D.sensorById(id).name + ' ' + R3.facingText(posOf(id)));
      });
      if (cfg.avoidEff === 'blind') {
        out.push('「' + av.name + '」没有生效' + (badS.length ? '（' + badS.join('、') + ' 没朝前）' : '') + '：避障退化成了「盲走」，速度只有正常的 1/1.32、还会一路撞墙 → 进「3D 装配台」把避障传感器转回车头前方。');
      } else if (cfg.avoidEff === 'avoid-bump') {
        out.push('「' + av.name + '」失效' + (badS.length ? '（' + badS.join('、') + ' 超出有效角度）' : '') + '：退化成了碰壁转向（会撞、略慢，本次碰撞 ' + r.collisions + ' 次）。进「3D 装配台」把传感器转回车头前方。');
      }
    }
    if (r.reason === 'timeout') {
      if (cfg.timeMul > 1.05) {
        out.push('时间不够：路径规划器「' + sw.navi.name + '」会绕路（耗时 ×' + cfg.timeMul + '），' + lv.minutes + ' 分钟内没扫完回到家。换成「A* 启发式搜索」或「JPS 跳点搜索」试试。');
      } else if (cfg.avoidEff === 'blind') {
        out.push('时间不够：避障退化成盲走，速度掉到 1/1.32。先把避障传感器转回车头前方。');
      } else if (r.collisions > 6) {
        out.push('时间不够：撞一次墙就要停顿再掉头（本局碰撞 ' + r.collisions + ' 次），再加绕路，' + lv.minutes + ' 分钟内没扫完回到家。');
      } else {
        out.push('时间不够：限时 ' + lv.timeLimit + ' 秒（' + lv.minutes + ' 分钟）内没扫完并回到充电座。可以试试「形态学连通域」这类分区少的方法，或者换更快的轮组 / 加密扫距关掉。');
      }
    }
    /* —— 覆盖率不足 —— */
    if (cov < goal && r.reason !== 'fall' && r.reason !== 'noDock' && r.reason !== 'battery') {
      var cid = sw.cover.id;
      if (cid === 'cover-random') {
        out.push('「随机弹跳」没有位置记忆，只能靠运气乱走，漏扫很多。先装「光电编码器」，把定位换成「编码器里程计」，清扫路线换成「弓字形清扫」。');
      } else if (cid === 'cover-spiral') {
        out.push('「螺旋清扫」从起点向外绕，碰到墙或家具就重新起螺旋，带家具的房间里会漏掉不少地方（本次 ' + cov + '%）。换成「弓字形清扫」试试。');
      } else if (cid === 'cover-boustro') {
        out.push('「弓字形清扫」只会一条条走直线：被墙隔开的房间进不去，只能原地来回（本次 ' + cov + '%）。多房间要用「激光/视觉 SLAM 建图」+「分区全局规划」。');
      } else if (cid.indexOf('zones') === 0) {
        out.push('「分区规划」还有 ' + (100 - cov).toFixed(1) + '% 没扫到：检查是不是有清不掉的地毯（要带滚刷的吸口）、长毛地毯（要强力滚刷）、线缆拖鞋（要防缠绕滚刷），或者过不去的门槛 / 钻不进去的床底沙发底。');
        if (cfg.drift > 0.15) {
          out.push('SLAM「' + sw.nav.name + '」漂移偏大（±' + cfg.drift.toFixed(2) + ' 米），分区边缘的扫距会歪掉、漏几条：换成「Cartographer」（加勾「回环检测」）或「Karto + SPA」，或者在分区上勾「加密扫距（重叠 1 行）」。');
        }
        if (cfg.zoneMethod === 'morph') {
          out.push('「形态学连通域」会把 2 格宽的窄门当成障碍封住，窄门两侧的分区可能被切开或漏扫：换「BCD 牛耕式分解」或「分水岭」试试，点「看这种分区怎么分出来的」能看对照。');
        }
      }
    }
    if (hasEqu && cov < goal && r.reason !== 'fall' && b.wheel.climb < 2) {
      out.push('这一关有 2cm 高的门槛：' + b.wheel.name + ' 只能过 ' + b.wheel.climb + 'cm，过不去另一间房。换「四轮驱动轮组」（2.5cm）或「履带底盘」（3.5cm）。');
    }
    if (hasCarpet && cov < goal && !b.cleaner.carpet && r.reason !== 'fall') {
      out.push('地毯用「' + b.cleaner.name + '」清不干净：换成带滚刷的「滚刷吸口」或「强力滚刷+边刷」。');
    }
    if (hasHighStep && cov < goal && r.reason !== 'fall' && !cfg.canHighClimb) {
      out.push('这一关有 3cm 高的门槛（^）：' + b.wheel.name + (b.body && b.body.climbMod ? '（加上机身修正后）' : '') + ' 最多只能过 ' + cfg.climbCm + 'cm，爬不过去另一间房。换「履带底盘」（越障 3.5cm）。');
    }
    if (hasLongCarpet && cov < goal && r.reason !== 'fall' && !cfg.canLongCarpet) {
      out.push('长毛地毯（粉色 c）用「' + b.cleaner.name + '」刷不干净：只有「强力滚刷+边刷」（¥140）能清长毛地毯。');
    }
    if (hasCable && cov < goal && r.reason !== 'fall' && !cfg.antiTangle) {
      out.push('地上的线缆 / 拖鞋（L）把机器人挡住了：只有带滚刷的清洁模块（滚刷 ¥80 / 强力滚刷 ¥140）才「防缠绕」，能把线缆当普通地面扫过去，否则那些灰永远扫不到。');
    }
    if (hasLowFurn && cov < goal && r.reason !== 'fall') {
      var blockedF = [];
      if (lv.map.some(function (row) { return row.indexOf('U') >= 0; }) && !D.fitsUnder(b, 'U')) blockedF.push('10cm 床底（U）');
      if (lv.map.some(function (row) { return row.indexOf('u') >= 0; }) && !D.fitsUnder(b, 'u')) blockedF.push('12cm 沙发底（u）');
      if (blockedF.length) {
        out.push('钻不进 ' + blockedF.join('、') + '：整机有效高度 ' + (Math.round(D.effHeight(b) * 1000) / 10) + ' cm（机身 ' + (Math.round((b.body ? b.body.H : 0.096) * 1000) / 10) + ' cm，与最高传感器取大者），要求「有效高 + 1cm 余量 ≤ 净高」。换「超薄低矮机」（7.5cm），并把摄像头 / ToF 留在 L2 低位（整机保持 7.5cm）；低矮机没有塔位、装不了激光雷达，SLAM 改走视觉路线（RTAB-Map 等）。');
      }
    }
    if (hasStair && !hasSensor('sensor-cliff') && r.reason !== 'fall') {
      out.push('这一关有楼梯口但没装悬崖传感器——只是这次没开到那里。装上「悬崖传感器」并保持朝前。');
    }
    if (r.collisions > 15 && sw.avoid.id === 'avoid-bump' && r.reason !== 'fall') {
      out.push('碰撞 ' + r.collisions + ' 次：碰撞开关要撞上才知道。加装「红外避障传感器」（或 ToF / 摄像头），把避障换成能提前发现的方案。');
    }
    if (r.success) {
      out.push('方案成立：覆盖率 ' + r.coverage + '% ≥ ' + goal + '%，用时 ' + r.time + ' 秒（限时 ' + lv.timeLimit + ' 秒），花费 ¥' + D.totalCost(b) + '（预算 ¥' + lv.budget + '）。');
      var chain = '这个组合的来历：' + selText(sw.nav) + ' 提供了定位/地图，' + selText(sw.cover) +
        (r.zones ? ' 把地图切成 ' + r.zones.list.length + ' 个分区（' + ZONE_NAME[r.zones.method] + '）' : '') +
        '，' + selText(sw.navi) + ' 负责在分区/路点之间找路，' + selText(sw.avoid) + ' 负责绕开障碍，' + selText(sw.dock) + ' 负责收尾回家。';
      out.push(chain);
      if (r.dirtyLeft.length > 0) {
        var cleanTip = (b.cleaner && b.cleaner.id === 'clean-power')
          ? '已经用上最强清洁模块：可以给分区勾「加密扫距（重叠 1 行）」、换更高覆盖率的算法，或检查机身是否够矮 / 越障够不够。'
          : '可以试试换吸幅更大的清洁模块，或在分区上勾「加密扫距（重叠 1 行）」。';
        out.push('还有 ' + r.dirtyLeft.length + ' 格没扫到（地图上红色高亮处），多是家具背后、墙边或进不去的角落：' + cleanTip);
      }
      if (r.zones && cfg.drift > 0.1) {
        var navMods = (state.sw.nav && state.sw.nav.mods) || [];
        var hasOpt = navMods.indexOf('spa') >= 0 || navMods.indexOf('loop') >= 0;
        out.push('当前 SLAM 漂移 ±' + cfg.drift.toFixed(2) + ' 米' + (hasOpt ? '（已含回环/图优化改进）' : '（还没加回环或位姿图优化）') +
          '：' + (hasOpt ? '想再压漂移可换 Cartographer + 回环 + SPA 或跑激光 SLAM（Karto + SPA、GMapping++）。'
            : '换成带回环检测 / 位姿图优化的组合（Cartographer + 回环 + SPA、Karto + SPA、RTAB-Map 回环）还能再少漏几格。'));
      }
    }
    if (out.length === 0) out.push('试运行结束，没有额外问题。');
    return out;
  }

  function showResult() {
    var r = state.result, lv = level(), b = state.build;
    if (!r) return;
    show('result');
    $('#sim-state').textContent = r.success ? '清扫成功！' : '试运行结束';

    var title = $('#res-title');
    title.textContent = r.success ? '清扫成功！' : '清扫失败';
    title.className = 'res-title ' + (r.success ? 'ok' : 'bad');
    $('#res-sub').textContent = reasonText(r, lv);

    var cv = $('#res-map');
    var g = geomFor(r, 760, 400, 12);
    cv.width = g.cw; cv.height = g.ch;
    var ctx = cv.getContext('2d');
    ctx.drawImage(makeBase(r, g), 0, 0);
    drawDirt(ctx, r, g, Infinity);
    for (var i = 0; i < r.dirtyLeft.length; i++) {
      var idx = r.dirtyLeft[i], x = idx % r.W, y = (idx / r.W) | 0;
      ctx.fillStyle = 'rgba(217, 72, 15, 0.55)';
      ctx.fillRect(g.pad + x * g.cell + 1, g.pad + y * g.cell + 1, g.cell - 2, g.cell - 2);
    }
    if (r.reason === 'fall' && r.trace.length) {
      var lastP = r.trace[r.trace.length - 1];
      drawRobot(ctx, g, r, lastP, 0);
    } else if (r.trace.length) {
      drawRobot(ctx, g, r, r.trace[r.trace.length - 1], -Math.PI / 2);
    }

    var goal = lv.goal * 100;
    var cost = D.totalCost(b);
    var stats = [
      { k: '覆盖率', v: r.coverage.toFixed(1) + '%', cls: r.coverage >= goal - 1e-9 ? 'good' : 'bad', g: '目标 ≥ ' + Math.round(goal) + '%' },
      { k: '用时', v: r.time + 's', cls: r.time <= lv.timeLimit ? 'good' : 'bad', g: '限时 ' + lv.timeLimit + 's' },
      { k: '碰撞', v: r.collisions + ' 次', cls: r.collisions > 20 ? 'bad' : (r.collisions <= 5 ? 'good' : ''), g: '越少越省时间' },
      { k: '剩余电量', v: r.batteryPct + '%', cls: r.batteryPct <= 0 ? 'bad' : '', g: '停止时电量' },
      { k: '花费', v: '¥' + cost, cls: cost <= lv.budget ? 'good' : 'bad', g: '预算 ¥' + lv.budget },
      { k: '分区数', v: r.zones ? (r.zones.list.length + ' 个') : '—', cls: r.zones ? 'good' : '', g: r.zones ? ZONE_NAME[r.zones.method] : '未用分区规划' }
    ];
    $('#res-stats').innerHTML = stats.map(function (s) {
      return '<div class="stat"><span class="stat-k">' + s.k + '</span><span class="stat-v ' + s.cls + '">' + s.v + '</span><span class="stat-goal">' + s.g + '</span></div>';
    }).join('');

    $('#res-diag').innerHTML = diagnose(r, lv).map(function (t) {
      return '<div class="diag-item">' + esc(t) + '</div>';
    }).join('');

    var next = $('#next-level');
    if (r.success && state.levelIdx < D.LEVELS.length - 1) {
      next.hidden = false;
      next.textContent = '下一关：' + D.LEVELS[state.levelIdx + 1].name + ' →';
    } else {
      next.hidden = true;
    }
  }

  /* ===================== 流程控制 ===================== */
  function setLevel(i) {
    state.levelIdx = clamp(i, 0, D.LEVELS.length - 1);
    state.result = null;
    sanitizeSw();
    refreshTopbars();
    if (state.screen === 'hardware') renderHardware();
    else if (state.screen === 'software') renderSoftware();
  }

  function resetAll() {
    state.levelIdx = 0;
    state.build = freshBuild();
    state.sw = freshSw();
    state.open = null;
    state.openCat = {};
    state.result = null;
    state.lastSensor = null;
    bay.selected = null;
    refreshTopbars();
  }

  function bind() {
    $('#start').addEventListener('click', function () {
      refreshTopbars();
      renderHardware();
      show('hardware');
    });
    $('#to-software').addEventListener('click', function () {
      sanitizeSw();
      renderSoftware();
      show('software');
    });
    $('#back-hardware').addEventListener('click', function () {
      renderHardware();
      show('hardware');
    });
    $('#run-sim').addEventListener('click', startSim);
    $('#skip-sim').addEventListener('click', skipSim);
    $('#retry').addEventListener('click', function () {
      sanitizeSw();
      renderHardware();
      show('hardware');
    });
    $('#next-level').addEventListener('click', function () {
      if (state.levelIdx < D.LEVELS.length - 1) {
        state.levelIdx++;
        state.build = freshBuild();
        state.sw = freshSw();
        state.open = null;
        state.openCat = {};
        state.result = null;
        state.lastSensor = null;
        bay.selected = null;
        refreshTopbars();
        renderHardware();
        show('hardware');
      }
    });
    $('#open-3d').addEventListener('click', function () {
      if (window.RLS3 && state.result) window.RLS3.open(level(), state.result, state.build);
    });
    var roomBtn = $('#room-btn');
    if (roomBtn) roomBtn.addEventListener('click', function () {
      if (window.RLRoom) window.RLRoom.open();
    });
    $('#home-btn').addEventListener('click', function () {
      resetAll();
      show('opening');
    });
    /* 浮层 */
    $('#open-bay').addEventListener('click', openBay);
    $('#bay-close').addEventListener('click', closeBay);
    $('#open-zonedemo2').addEventListener('click', function () { openZoneDemo(state.levelIdx, 'bcd'); });
    $('#zd-close').addEventListener('click', closeZoneDemo);
    $$('#zd-tabs .zdt').forEach(function (b) {
      b.addEventListener('click', function () { zd.method = b.dataset.m; zd.u = 0; zdPrep(); zdDraw(); zdStart(); });
    });
    $('#zd-play').addEventListener('click', zdToggle);
    $('#zd-replay').addEventListener('click', zdReplay);
    $('#zd-step').addEventListener('click', zdNextStep);
    $('#zd-speed').addEventListener('change', function () { zd.speed = Number(this.value) || 1; });
    $('#zd-prog').addEventListener('input', function () {
      zd.playing = false; zdStop();
      zd.u = clamp(Number(this.value) / 1000, 0, 1);
      zdDraw();
    });
    $('#slam-btn').addEventListener('click', function () { openSlamDemo(null); });
    $('#open-slam2').addEventListener('click', function () { openSlamDemo(null); });
    $('#slam-close').addEventListener('click', function () { window.RLSlamDemo.close(); });
    $('#history-btn').addEventListener('click', openHistory);
    $('#open-history2').addEventListener('click', openHistory);
    $('#hs-close').addEventListener('click', closeHistory);
    ['#bay', '#zonedemo', '#history', '#slamdemo'].forEach(function (sel) {
      $(sel).addEventListener('click', function (e) {
        if (e.target === $(sel)) {
          if (sel === '#bay') closeBay();
          else if (sel === '#zonedemo') closeZoneDemo();
          else if (sel === '#slamdemo') window.RLSlamDemo.close();
          else closeHistory();
        }
      });
    });
    document.addEventListener('keydown', function (e) {
      if (e.key !== 'Escape') return;
      if (!$('#bay').hidden) closeBay();
      else if (!$('#zonedemo').hidden) closeZoneDemo();
      else if (!$('#slamdemo').hidden) window.RLSlamDemo.close();
      else if (!$('#history').hidden) closeHistory();
    });
    bindBay();
  }

  buildLevelPickers();
  buildOpening();
  buildShelf();
  buildSoftware();
  buildHistory();
  bind();
  refreshTopbars();
  renderHardware();
  show('opening');
})();