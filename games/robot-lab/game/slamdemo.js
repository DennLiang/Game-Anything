/* SLAM 动画讲解 —— 12 种定位/建图算法的可播放演示浮层
   用法：window.RLSlamDemo.open({ id: 'nav-carto', mods: ['loop'], onMods: function (mods) {} }) / close() / isOpen()
   动画内容：灰虚线 = 真实房间与真实轨迹；橙色 = 算法估计的轨迹与“贴出来的地图墙”；激光扇 / 相机视锥 = 当前观测；
             紫色 = 粒子（GMapping）或路标点（视觉）；粉线 = 回环约束；回环后做位姿图优化 → 整条轨迹与地图被拉回。 */
(function () {
  'use strict';
  var D = window.RL_DATA;
  function $(s) { return document.querySelector(s); }
  function $$(s) { return Array.prototype.slice.call(document.querySelectorAll(s)); }
  var TAU = Math.PI * 2;
  var PX2CM = 1.25;   // 1 像素 ≈ 1.25cm（房间 480px ≈ 6m）
  var ORANGE = '#e8590c', PURPLE = '#5f3dc4', PINK = '#d6336c', WALL_TRUE = '#8d9993';

  var st = { id: 'nav-carto', mods: [], u: 0, playing: false, speed: 1, raf: 0, last: 0, P: null, onMods: null, getNav: null, lastCap: '', lastProg: -1 };

  function clamp(v, a, b) { return Math.max(a, Math.min(b, v)); }
  function lerp(a, b, t) { return a + (b - a) * t; }
  function smooth(t) { t = clamp(t, 0, 1); return t * t * (3 - 2 * t); }
  function wrap(a) { while (a > Math.PI) a -= TAU; while (a < -Math.PI) a += TAU; return a; }
  function esc(s) { return String(s == null ? '' : s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;'); }
  function frac(i) { var x = Math.sin(i * 127.1 + 311.7) * 43758.5453; return x - Math.floor(x); }

  /* ===================== 几何：房间墙线、闭环路线、漂移模拟 ===================== */
  var ROOM = { x0: 70, y0: 58, x1: 550, y1: 322 };
  var PILLARS = [[262, 150, 298, 186], [396, 178, 424, 206]];
  var STUB = [70, 186, 100, 186];
  var LANDMARKS = [[70, 58], [310, 58], [550, 58], [550, 190], [550, 322], [310, 322], [70, 322], [250, 322], [280, 168], [410, 192]];

  var GEO = null;
  function geo() {
    if (GEO) return GEO;
    var lines = [];
    lines.push([[ROOM.x0, ROOM.y0], [ROOM.x1, ROOM.y0], [ROOM.x1, ROOM.y1], [ROOM.x0, ROOM.y1], [ROOM.x0, ROOM.y0]]);
    PILLARS.forEach(function (p) { lines.push([[p[0], p[1]], [p[2], p[1]], [p[2], p[3]], [p[0], p[3]], [p[0], p[1]]]); });
    lines.push([[STUB[0], STUB[1]], [STUB[2], STUB[3]]]);

    /* 闭环路线：圆角矩形（顺时针：下边 → 右边 → 上边 → 左边） */
    var cx = 310, cy = 190, hw = 190, hh = 95, r = 30;
    var raw = [];
    function arc(ax, ay, a0, a1) {
      for (var i = 1; i <= 8; i++) { var a = a0 + (a1 - a0) * i / 8; raw.push([ax + Math.cos(a) * r, ay + Math.sin(a) * r]); }
    }
    raw.push([cx - hw + r, cy + hh]);
    raw.push([cx + hw - r, cy + hh]);
    arc(cx + hw - r, cy + hh - r, Math.PI / 2, 0);
    raw.push([cx + hw, cy - hh + r]);
    arc(cx + hw - r, cy - hh + r, 0, -Math.PI / 2);
    raw.push([cx - hw + r, cy - hh]);
    arc(cx - hw + r, cy - hh + r, -Math.PI / 2, -Math.PI);
    raw.push([cx - hw, cy + hh - r]);
    arc(cx - hw + r, cy + hh - r, Math.PI, Math.PI / 2);

    var N = 200, seg = [], total = 0, i;
    for (i = 1; i < raw.length; i++) { var d = Math.hypot(raw[i][0] - raw[i - 1][0], raw[i][1] - raw[i - 1][1]); seg.push(d); total += d; }
    var pts = [], k = 0, acc = 0;
    for (var j = 0; j < N; j++) {
      var target = total * j / N;
      while (k < seg.length - 1 && acc + seg[k] < target) { acc += seg[k]; k++; }
      var t = seg[k] ? (target - acc) / seg[k] : 0;
      pts.push({ x: lerp(raw[k][0], raw[k + 1][0], t), y: lerp(raw[k][1], raw[k + 1][1], t) });
    }
    var th = [];
    for (i = 0; i < N; i++) {
      var a = pts[(i - 1 + N) % N], b = pts[(i + 1) % N];
      th.push(Math.atan2(b.y - a.y, b.x - a.x));
    }

    /* 墙线采样：每个采样点记住「在真实路线的哪一段被看到」+ 局部坐标（用于把地图贴到估计位姿上） */
    var wpts = [];
    lines.forEach(function (ln, li) {
      for (var s = 1; s < ln.length; s++) {
        var ax = ln[s - 1][0], ay = ln[s - 1][1], bx = ln[s][0], by = ln[s][1];
        var len = Math.hypot(bx - ax, by - ay), steps = Math.max(1, Math.round(len / 11));
        for (var q = 0; q <= steps; q++) {
          var wx = lerp(ax, bx, q / steps), wy = lerp(ay, by, q / steps);
          var best = 0, bd = 1e9;
          for (var p = 0; p < N; p++) {
            var dd = (pts[p].x - wx) * (pts[p].x - wx) + (pts[p].y - wy) * (pts[p].y - wy);
            if (dd < bd) { bd = dd; best = p; }
          }
          var dx = wx - pts[best].x, dy = wy - pts[best].y, c = Math.cos(th[best]), sn = Math.sin(th[best]);
          wpts.push({ li: li, seg: s, q: q, steps: steps, x: wx, y: wy, idx: best, s: best / N,
            lx: dx * c + dy * sn, ly: -dx * sn + dy * c });
        }
      }
    });
    var segs = [];
    lines.forEach(function (ln) { for (var s = 1; s < ln.length; s++) segs.push([ln[s - 1][0], ln[s - 1][1], ln[s][0], ln[s][1]]); });
    GEO = { lines: lines, segs: segs, pts: pts, th: th, N: N, total: total, wpts: wpts };
    return GEO;
  }

  function buildEstimate(G, drift) {
    var N = G.N, step = G.total / N, bias = drift * 1.15, squee = drift * 0.05;
    var est = new Array(N + 1), corr = new Array(N + 1);
    est[0] = { x: G.pts[0].x, y: G.pts[0].y, th: G.th[0] };
    var cum = 0;
    for (var i = 1; i <= N; i++) {
      cum += wrap(G.th[i % N] - G.th[(i - 1) % N]);
      var te = G.th[0] + cum + bias * i / N;
      est[i] = { x: est[i - 1].x + Math.cos(te) * step * (1 + squee), y: est[i - 1].y + Math.sin(te) * step * (1 + squee), th: te };
    }
    var dpx = est[N].x - G.pts[0].x, dpy = est[N].y - G.pts[0].y, dth = wrap(est[N].th - G.th[0]);
    var maxEst = 0, maxCorr = 0;
    for (i = 0; i <= N; i++) {
      var tt = i / N;
      corr[i] = { x: est[i].x - dpx * tt, y: est[i].y - dpy * tt, th: est[i].th - dth * tt };
      if (i < N) {
        maxEst = Math.max(maxEst, Math.hypot(est[i].x - G.pts[i].x, est[i].y - G.pts[i].y));
        maxCorr = Math.max(maxCorr, Math.hypot(corr[i].x - G.pts[i].x, corr[i].y - G.pts[i].y));
      }
    }
    return { est: est, corr: corr, endErr: Math.hypot(dpx, dpy), maxEst: maxEst, maxCorr: maxCorr };
  }

  function poseOf(P, s, lam) {
    var G = P.G, f = clamp(s, 0, 1) * G.N, i = Math.min(G.N - 1, Math.floor(f)), t = f - i;
    var a = P.est[i], b = P.est[i + 1], c = P.corr[i], d = P.corr[i + 1];
    if (lam <= 0) return { x: lerp(a.x, b.x, t), y: lerp(a.y, b.y, t), th: lerp(a.th, b.th, t) };
    if (lam >= 1) return { x: lerp(c.x, d.x, t), y: lerp(c.y, d.y, t), th: lerp(c.th, d.th, t) };
    return {
      x: lerp(lerp(a.x, c.x, lam), lerp(b.x, d.x, lam), t),
      y: lerp(lerp(a.y, c.y, lam), lerp(b.y, d.y, lam), t),
      th: lerp(lerp(a.th, c.th, lam), lerp(b.th, d.th, lam), t)
    };
  }
  function truePose(P, s) {
    var G = P.G, f = clamp(s, 0, 1) * G.N, i = Math.min(G.N - 1, Math.floor(f)), t = f - i;
    var a = G.pts[i], b = G.pts[(i + 1) % G.N];
    return { x: lerp(a.x, b.x, t), y: lerp(a.y, b.y, t), th: G.th[i] };
  }

  function segRay(ox, oy, dx, dy, s) {
    var ex = s[2] - s[0], ey = s[3] - s[1];
    var den = dx * ey - dy * ex;
    if (Math.abs(den) < 1e-9) return -1;
    var t = ((s[0] - ox) * ey - (s[1] - oy) * ex) / den;
    var u = ((s[0] - ox) * dy - (s[1] - oy) * dx) / den;
    if (t > 0.5 && u >= 0 && u <= 1) return t;
    return -1;
  }

  /* ===================== 每个算法一份演示参数 ===================== */
  function buildP(id, mods) {
    var G = geo();
    var doc = D.SLAM_DOC[id], node = D.nodeById('nav', id);
    var sel = D.makeSel('nav', id, mods || []);
    var loopOn = false, optOn = false;
    (mods || []).forEach(function (mid) {
      if ((doc.loopMods || []).indexOf(mid) >= 0) loopOn = true;
      if ((doc.optMods || []).indexOf(mid) >= 0) optOn = true;
    });
    if (loopOn) optOn = true;
    var style = doc.style;
    var base = style === 'drift' ? doc.demoDrift : (style === 'none' ? 0 : node.fx.drift);
    var eff = style === 'drift' ? doc.demoDrift : (style === 'none' ? 0 : (sel.fx.drift != null ? sel.fx.drift : base));
    var P = { id: id, doc: doc, node: node, mods: (mods || []).slice(), loopOn: loopOn, optOn: optOn, style: style,
      G: G, hasMap: style === 'lidar' || style === 'vision', driftBase: base, driftEff: eff };
    if (style !== 'none') {
      var E = buildEstimate(G, eff);
      P.est = E.est; P.corr = E.corr; P.endErr = E.endErr; P.maxEst = E.maxEst; P.maxCorr = E.maxCorr;
    }
    P.sched = makeSched(P);
    return P;
  }

  /* 时间轴：秒 → 归一化 u；帧阶段 k = intro / run / loop / opt / finish / hold */
  function makeSched(P) {
    var seq = [{ k: 'intro', d: 0.7 }];
    if (P.style === 'none') seq.push({ k: 'run', d: 4.4 });
    else if (P.style === 'drift') seq.push({ k: 'run', d: 5.2 });
    else {
      seq.push({ k: 'run', d: 5.2 });
      if (P.loopOn) seq.push({ k: 'loop', d: 1.3 });
      if (P.optOn) seq.push({ k: 'opt', d: 1.9 });
      seq.push({ k: 'finish', d: 1.3 });
    }
    seq.push({ k: 'hold', d: 0.9 });
    var total = 0;
    seq.forEach(function (p) { total += p.d; });
    var acc = 0;
    seq.forEach(function (p) { p.a = acc / total; acc += p.d; p.b = acc / total; p.dur = total; });
    return { seq: seq, total: total };
  }

  function phaseAt(P, u) {
    var sq = P.sched.seq;
    for (var i = 0; i < sq.length; i++) {
      if (u <= sq[i].b + 1e-9) return { k: sq[i].k, t: clamp((u - sq[i].a) / (sq[i].b - sq[i].a), 0, 1), idx: i };
    }
    var last = sq[sq.length - 1];
    return { k: last.k, t: 1, idx: sq.length - 1 };
  }
  function sAt(P, ph) {
    if (ph.k === 'intro') return 0;
    if (P.style === 'none') return ph.t;
    if (P.style === 'drift') return ph.k === 'run' ? ph.t : 1;
    if (ph.k === 'run') return ph.t * 0.86;
    if (ph.k === 'finish') return 0.86 + 0.14 * ph.t;
    if (ph.k === 'hold') return 1;
    return 0.86;
  }
  function lamAt(P, ph) {
    if (!P.optOn) return 0;
    if (ph.k === 'opt') return smooth(ph.t);
    if (ph.k === 'finish' || ph.k === 'hold') return 1;
    return 0;
  }

  /* ===================== 画布绘制 ===================== */
  function pill(ctx, x, y, txt, bg, fg) {
    ctx.font = '700 11px "Microsoft YaHei", sans-serif';
    var w = ctx.measureText(txt).width + 14;
    ctx.fillStyle = bg;
    roundRect(ctx, x, y, w, 20, 9); ctx.fill();
    ctx.fillStyle = fg; ctx.textAlign = 'left'; ctx.textBaseline = 'middle';
    ctx.fillText(txt, x + 7, y + 10.5);
    return w;
  }
  function roundRect(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y); ctx.lineTo(x + w - r, y); ctx.quadraticCurveTo(x + w, y, x + w, y + r);
    ctx.lineTo(x + w, y + h - r); ctx.quadraticCurveTo(x + w, y + h, x + w - r, y + h);
    ctx.lineTo(x + r, y + h); ctx.quadraticCurveTo(x, y + h, x, y + h - r);
    ctx.lineTo(x, y + r); ctx.quadraticCurveTo(x, y, x + r, y); ctx.closePath();
  }

  function drawMapFrame(ctx, P, sVis, lam) {
    var G = P.G;
    /* 估计地图：把“墙”按观测时的估计位姿贴出来（只在已探索的部分出现） */
    ctx.lineWidth = 2.2; ctx.strokeStyle = 'rgba(232,89,12,.88)'; ctx.lineJoin = 'round';
    var prev = null, prevKey = '';
    for (var i = 0; i < G.wpts.length; i++) {
      var w = G.wpts[i];
      var vis = w.s <= sVis + 0.004;
      var key = w.li + ':' + w.seg;
      if (!vis) { prev = null; continue; }
      var pose = poseOf(P, w.s, lam);
      var c = Math.cos(pose.th), sn = Math.sin(pose.th);
      var mx = pose.x + w.lx * c - w.ly * sn, my = pose.y + w.lx * sn + w.ly * c;
      if (prev && prevKey === key) {
        ctx.beginPath(); ctx.moveTo(prev.x, prev.y); ctx.lineTo(mx, my); ctx.stroke();
      }
      prev = { x: mx, y: my }; prevKey = key;
    }
  }

  function drawTrueFrame(ctx, P) {
    var G = P.G;
    /* 真实墙（灰虚线） */
    ctx.save();
    ctx.setLineDash([5, 4]); ctx.lineWidth = 1.6; ctx.strokeStyle = WALL_TRUE;
    G.lines.forEach(function (ln) {
      ctx.beginPath(); ctx.moveTo(ln[0][0], ln[0][1]);
      for (var i = 1; i < ln.length; i++) ctx.lineTo(ln[i][0], ln[i][1]);
      ctx.stroke();
    });
    ctx.restore();
  }

  function drawTruePath(ctx, P, s) {
    var G = P.G, N = G.N;
    ctx.save();
    ctx.setLineDash([3, 5]); ctx.lineWidth = 1.5; ctx.strokeStyle = 'rgba(141,153,147,.65)';
    ctx.beginPath();
    for (var i = 0; i <= N; i++) {
      var p = G.pts[i % N];
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    }
    ctx.closePath(); ctx.stroke();
    ctx.restore();
    /* 起终点标记 */
    ctx.beginPath(); ctx.arc(G.pts[0].x, G.pts[0].y, 4.5, 0, TAU);
    ctx.fillStyle = '#fff'; ctx.fill(); ctx.lineWidth = 2; ctx.strokeStyle = WALL_TRUE; ctx.stroke();
  }

  function drawEstPath(ctx, P, s, lam) {
    var G = P.G, cur = s * G.N;
    ctx.lineWidth = 2.6; ctx.strokeStyle = ORANGE; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
    ctx.beginPath();
    var n = Math.floor(cur), i;
    for (i = 0; i <= n; i++) {
      var p = poseOf(P, i / G.N, lam);
      if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
    }
    var curPose = poseOf(P, s, lam);
    ctx.lineTo(curPose.x, curPose.y);
    ctx.stroke();
    /* 位姿图关键帧（每 16 个采样点一个） */
    ctx.fillStyle = '#fff'; ctx.strokeStyle = ORANGE; ctx.lineWidth = 1.4;
    for (i = 0; i <= n; i += 16) {
      var q = poseOf(P, i / G.N, lam);
      ctx.fillRect(q.x - 2.6, q.y - 2.6, 5.2, 5.2);
      ctx.strokeRect(q.x - 2.6, q.y - 2.6, 5.2, 5.2);
    }
  }

  function drawLoopLink(ctx, P, ph, s) {
    var G = P.G;
    if (!P.loopOn) return;
    if (ph.k !== 'loop' && ph.k !== 'opt' && ph.k !== 'finish' && ph.k !== 'hold') return;
    var cur = P.corr[Math.round(s * G.N)] || P.corr[0];
    var start = P.corr[0];
    var pulse = (ph.k === 'loop') ? (0.55 + 0.45 * Math.sin(ph.t * Math.PI * 6)) : 0.85;
    ctx.save();
    ctx.setLineDash([6, 4]); ctx.lineWidth = 2.4; ctx.strokeStyle = PINK; ctx.globalAlpha = pulse;
    ctx.beginPath(); ctx.moveTo(cur.x, cur.y); ctx.lineTo(start.x, start.y); ctx.stroke();
    ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(start.x, start.y, 11 + (ph.k === 'loop' ? 4 * Math.sin(ph.t * Math.PI * 6) : 0), 0, TAU);
    ctx.stroke(); ctx.restore();
    /* 标签 */
    ctx.font = '700 11px "Microsoft YaHei", sans-serif'; ctx.fillStyle = PINK; ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
    ctx.fillText('回环约束', (cur.x + start.x) / 2 + 8, (cur.y + start.y) / 2 - 6);
  }

  function drawRobot(ctx, P, pose, ph, s) {
    var doc = P.doc;
    /* 观测效果：激光扇 / 相机视锥 / 粒子 */
    if (doc.style === 'lidar') {
      var rays = 25, half = 2.1;
      ctx.save();
      ctx.strokeStyle = 'rgba(14,138,109,.28)'; ctx.lineWidth = 1.1;
      ctx.beginPath();
      for (var k = 0; k < rays; k++) {
        var ang = pose.th + (-half + 2 * half * k / (rays - 1));
        var dx = Math.cos(ang), dy = Math.sin(ang), best = 1e9;
        for (var si = 0; si < P.G.segs.length; si++) {
          var h = segRay(pose.x, pose.y, dx, dy, P.G.segs[si]);
          if (h > 0 && h < best) best = h;
        }
        if (best > 1e8) best = 150;
        best = Math.min(best, 150);
        ctx.moveTo(pose.x, pose.y); ctx.lineTo(pose.x + dx * best, pose.y + dy * best);
      }
      ctx.stroke();
      ctx.fillStyle = 'rgba(14,138,109,.5)';
      ctx.beginPath();
      for (var k2 = 0; k2 < rays; k2 += 2) {
        var a2 = pose.th + (-half + 2 * half * k2 / (rays - 1));
        var dx2 = Math.cos(a2), dy2 = Math.sin(a2), b2 = 1e9;
        for (var sj = 0; sj < P.G.segs.length; sj++) {
          var h2 = segRay(pose.x, pose.y, dx2, dy2, P.G.segs[sj]);
          if (h2 > 0 && h2 < b2) b2 = h2;
        }
        if (b2 < 1e8) { ctx.beginPath(); ctx.arc(pose.x + dx2 * b2, pose.y + dy2 * b2, 1.4, 0, TAU); ctx.fill(); }
      }
      ctx.restore();
    } else if (doc.style === 'vision') {
      var rad = 150, halfA = 0.52;
      var grd = ctx.createRadialGradient(pose.x, pose.y, 4, pose.x, pose.y, rad);
      grd.addColorStop(0, 'rgba(95,61,196,.28)'); grd.addColorStop(1, 'rgba(95,61,196,0)');
      ctx.fillStyle = grd;
      ctx.beginPath(); ctx.moveTo(pose.x, pose.y); ctx.arc(pose.x, pose.y, rad, pose.th - halfA, pose.th + halfA); ctx.closePath(); ctx.fill();
      /* 路标点：真实位置（实心菱形）与“按估计位姿投影”的位置（空心圆） */
      var tp = truePose(P, s);
      var lc = Math.cos(tp.th), ls = Math.sin(tp.th);
      ctx.save();
      LANDMARKS.forEach(function (lm, li) {
        var d = Math.hypot(lm[0] - tp.x, lm[1] - tp.y);
        if (d > 155) return;
        var dx = lm[0] - tp.x, dy = lm[1] - tp.y;
        var lx = dx * lc + dy * ls, ly = -dx * ls + dy * lc;
        var cc = Math.cos(pose.th), ss = Math.sin(pose.th);
        var mx = pose.x + lx * cc - ly * ss, my = pose.y + lx * ss + ly * cc;
        ctx.strokeStyle = 'rgba(95,61,196,.5)'; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(pose.x, pose.y); ctx.lineTo(mx, my); ctx.stroke();
        ctx.fillStyle = PURPLE;
        ctx.beginPath(); ctx.arc(mx, my, 3, 0, TAU); ctx.fill();
        ctx.strokeStyle = 'rgba(95,61,196,.85)'; ctx.lineWidth = 1.2;
        ctx.beginPath(); ctx.arc(lm[0], lm[1], 5.5, 0, TAU); ctx.stroke();
      });
      ctx.restore();
    }
    if (doc.pf) {
      var spread = 5 + P.driftEff * 46;
      if (P.mods.indexOf('proposal') >= 0) spread *= 0.55;
      ctx.save();
      for (var pi = 0; pi < 24; pi++) {
        var ox = (frac(pi * 3 + 1) - 0.5) * 2 * spread + (frac(pi * 7 + 2) - 0.5) * 5;
        var oy = (frac(pi * 5 + 9) - 0.5) * 2 * spread + (frac(pi * 11 + 4) - 0.5) * 5;
        ctx.fillStyle = 'rgba(95,61,196,' + (0.25 + 0.3 * frac(pi + 5)) + ')';
        ctx.beginPath(); ctx.arc(pose.x + ox, pose.y + oy, 1.8, 0, TAU); ctx.fill();
      }
      ctx.restore();
    }
    /* 机器人本体 */
    if (doc.style === 'none') ctx.globalAlpha = 0.85;
    ctx.save();
    ctx.translate(pose.x, pose.y); ctx.rotate(pose.th);
    ctx.fillStyle = '#fff'; ctx.strokeStyle = doc.style === 'none' ? '#8d9993' : ORANGE; ctx.lineWidth = 2.4;
    ctx.beginPath(); ctx.arc(0, 0, 12, 0, TAU); ctx.fill(); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(4, -5); ctx.lineTo(12, 0); ctx.lineTo(4, 5); ctx.closePath();
    ctx.fillStyle = doc.style === 'none' ? '#8d9993' : ORANGE; ctx.fill();
    ctx.restore();
    ctx.globalAlpha = 1;
    if (doc.style === 'none') {
      ctx.font = '800 15px "Microsoft YaHei", sans-serif'; ctx.fillStyle = '#c2410c'; ctx.textAlign = 'center';
      ctx.fillText('?', pose.x + 16, pose.y - 14);
    }
  }

  function drawFinishMarks(ctx, P, ph, s, lam) {
    if (P.style === 'none' || P.style === 'drift') return;
    if (ph.k !== 'finish' && ph.k !== 'hold') return;
    var G = P.G;
    var end = poseOf(P, 1, lam);
    var startP = G.pts[0];
    var err = Math.hypot(end.x - startP.x, end.y - startP.y);
    ctx.save();
    ctx.strokeStyle = '#1f2a26'; ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.arc(end.x, end.y, 9, 0, TAU); ctx.stroke();
    ctx.restore();
    var txt = err < 1.5 ? '回到起点 ✓' : '偏差 ≈ ' + Math.round(err * PX2CM) + 'cm';
    ctx.font = '700 12px "Microsoft YaHei", sans-serif';
    ctx.fillStyle = err < 1.5 ? '#0b7a5f' : '#c2410c';
    ctx.textAlign = 'left'; ctx.textBaseline = 'alphabetic';
    ctx.fillText(txt, Math.min(end.x + 14, 470), Math.max(end.y - 10, 24));
  }

  function drawHud(ctx, P) {
    var txt;
    if (P.style === 'none') txt = '无定位 · 不建图';
    else if (P.style === 'drift') txt = '航位推算 · 示意漂移 ' + P.driftBase.toFixed(2);
    else txt = '漂移 ' + P.driftBase.toFixed(2) + (Math.abs(P.driftEff - P.driftBase) > 1e-9 ? ' → ' + P.driftEff.toFixed(2) : '');
    pill(ctx, 10, 9, txt, 'rgba(255,255,255,.92)', '#1f2a26');
    if (P.hasMap) {
      var t2 = (P.loopOn ? '回环 ✓' : '回环 ✗') + ' · 优化 ' + (P.optOn ? '✓' : '✗');
      ctx.font = '700 11px "Microsoft YaHei", sans-serif';
      var w2 = ctx.measureText(t2).width + 14;
      pill(ctx, 620 - 10 - w2, 9, t2, P.optOn ? 'rgba(231,246,240,.95)' : 'rgba(255,244,236,.95)', P.optOn ? '#0b6b56' : '#c2410c');
    }
  }

  function draw() {
    var P = st.P; if (!P) return;
    var cv = $('#slam-canvas'), ctx = cv.getContext('2d');
    var W = cv.width, H = cv.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#eef5f1'; ctx.fillRect(0, 0, W, H);
    ctx.fillStyle = '#f9fcfb';
    ctx.fillRect(ROOM.x0, ROOM.y0, ROOM.x1 - ROOM.x0, ROOM.y1 - ROOM.y0);

    var ph = phaseAt(P, st.u);
    var s = sAt(P, ph), lam = lamAt(P, ph);

    drawTruePath(ctx, P, s);
    drawTrueFrame(ctx, P);
    if (P.hasMap) drawMapFrame(ctx, P, s, lam);
    if (P.style !== 'none') {
      drawEstPath(ctx, P, s, lam);
      drawLoopLink(ctx, P, ph, s);
    }
    var pose;
    if (P.style === 'none') pose = truePose(P, s);
    else pose = poseOf(P, s, lam);
    drawFinishMarks(ctx, P, ph, s, lam);
    drawRobot(ctx, P, pose, ph, s);
    if (P.style === 'drift' && (ph.k === 'run' || ph.k === 'hold')) {
      /* 航向误差小表盘 */
      var tp = truePose(P, s);
      var dth = wrap(pose.th - tp.th);
      ctx.font = '700 12px "Microsoft YaHei", sans-serif'; ctx.fillStyle = '#c2410c'; ctx.textAlign = 'left';
      ctx.fillText('航向偏 ' + Math.round(Math.abs(dth) * 180 / Math.PI) + '°', Math.min(pose.x + 16, 500), Math.max(pose.y - 12, 70));
    }
    drawHud(ctx, P);

    /* DOM：进度条 + 阶段文字 + 步骤高亮 */
    var prog = Math.round(st.u * 1000);
    if (st.lastProg !== prog) { st.lastProg = prog; var pr = $('#slam-prog'); if (pr) pr.value = String(prog); }
    var cap = caption(P, ph);
    if (st.lastCap !== cap) { st.lastCap = cap; $('#slam-phase').textContent = cap; $('#slam-play').textContent = st.playing ? '⏸ 暂停' : (st.u >= 1 ? '▶ 重播' : '▶ 播放'); }
  }

  function caption(P, ph) {
    var doc = P.doc;
    if (ph.k === 'intro') return '① 准备：灰虚线 = 真实房间与真实路线，机器人从起点出发';
    if (ph.k === 'run') {
      var pct = Math.round(ph.t * 100);
      if (doc.style === 'none') return '无定位（' + pct + '%）：没有地图、没有位置估计，只能乱走碰运气';
      if (doc.style === 'drift') return '航位推算（' + pct + '%）：只积分轮子/陀螺仪，橙色估计线越走越偏';
      if (doc.pf) return '粒子滤波（' + pct + '%）：撒粒子 → 激光扫描匹配打分 → 重采样 → 贴地图';
      if (doc.style === 'vision') return '视觉里程计（' + pct + '%）：跟踪特征点 → 算位姿 → 按估计位姿贴地图墙';
      return '扫描匹配（' + pct + '%）：激光打墙 → 算位姿 → 按估计位姿把观测贴到地图上';
    }
    if (ph.k === 'loop') return '🔁 回环检测：回到老地方了！当前帧和第一个关键帧匹配上 → 加一条回环约束';
    if (ph.k === 'opt') return P.loopOn
      ? '📐 位姿图优化（Ceres / GTSAM / SPA）：把闭环误差摊回整条轨迹 → 地图墙对齐了'
      : '📐 位姿图优化（Ceres / SPA）：把累计误差摊回整条轨迹 → 地图墙对齐了';
    if (ph.k === 'finish') return '收尾：继续走完这一圈';
    if (P.style === 'drift') return '走完一圈：橙色估计没回到起点，估计偏差 ≈ ' + Math.round(P.endErr * PX2CM) + 'cm';
    if (P.style === 'none') return '绕完一圈：没有地图也没有轨迹估计';
    if (P.optOn) return '完成：回环 + 全局优化后，绕一圈回到起点 ✓（整条轨迹最大偏差 ' + Math.round(P.maxEst * PX2CM) + ' → ' + Math.round(P.maxCorr * PX2CM) + 'cm）';
    return '完成：没有回环 → 误差留在图里，绕一圈偏差 ≈ ' + Math.round(P.endErr * PX2CM) + 'cm，地图墙和真墙错开';
  }

  /* ===================== 右侧讲解栏 ===================== */
  function fmtDrift(v) { return (Math.round(v * 1000) / 1000).toFixed(3).replace(/0+$/, '').replace(/\.$/, ''); }

  function renderInfo() {
    var P = st.P, doc = P.doc, node = P.node;
    var meta = node.meta || {};
    var html = '';
    html += '<div class="si-head"><span class="si-name">' + esc(node.name) + '</span><span class="si-cat">' + esc(node.sub ? node.sub + ' · ' + node.catName : node.catName) + '</span></div>';
    html += '<p class="si-tag">' + esc(doc.tagline) + '</p>';
    html += '<div class="si-sec"><h4>怎么跑（4 步）</h4><ol class="si-how">' + doc.how.map(function (h) { return '<li>' + esc(h) + '</li>'; }).join('') + '</ol></div>';
    html += '<dl class="si-kv">' +
      '<dt>前端</dt><dd>' + esc(doc.front) + '</dd>' +
      '<dt>后端</dt><dd>' + esc(doc.back) + '</dd>' +
      '<dt>回环</dt><dd>' + esc(doc.loop) + '</dd>' +
      '<dt>优点</dt><dd>' + esc(doc.pros) + '</dd>' +
      '<dt>缺点</dt><dd>' + esc(doc.cons) + '</dd>' +
      '<dt>硬件</dt><dd>' + esc(D.reqText(node) || '不需要') + '</dd>' +
      (meta.year ? '<dt>出处</dt><dd>' + meta.year + (meta.paper ? ' · ' + esc(meta.paper) : (meta.note ? ' · ' + esc(meta.note) : '')) + '</dd>' : '') +
      '</dl>';
    var links = [];
    if (meta.repo) links.push('<a class="si-link" href="https://github.com/' + esc(meta.repo) + '" target="_blank" rel="noopener">GitHub · ' + esc(meta.repo) + '</a>');
    if (links.length) html += '<div>' + links.join('') + '</div>';

    var panelHas = !!(st.getNav && st.getNav() && st.getNav().id === st.id);
    if (node.mods && node.mods.length) {
      html += '<div class="si-mods"><h4>改进项（点一下开关，看漂移和动画变化）</h4>' +
        '<p class="si-modhint">' + (panelHas ? '这里的勾选会同步到「软件算法」面板' : '当前算法没选在面板里：这里只做演示预览') + '</p>' +
        node.mods.map(function (m) {
          var on = st.mods.indexOf(m.id) >= 0;
          return '<button class="si-modbtn' + (on ? ' on' : '') + '" data-mod="' + m.id + '" title="' + esc(m.desc) + '">' + (on ? '✓ ' : '+ ') + esc(m.name) + '</button>';
        }).join('') +
        node.mods.map(function (m) {
          return '<div style="font-size:10.5px;color:#5a5346;margin-top:3px"><b>' + esc(m.name) + '：</b>' + esc(m.desc) + '</div>';
        }).join('') +
        '</div>';
    }

    if (doc.style === 'none') {
      html += '<div class="si-drift">无定位：没有地图也没有位置估计<small>只能搭配随机弹跳 / 螺旋这类反应式路线，覆盖率靠运气</small></div>';
    } else if (doc.style === 'drift') {
      html += '<div class="si-drift">示意漂移 ' + fmtDrift(P.driftBase) + '（动画用值）<small>游戏模拟里「编码器里程计 / IMU / EKF」同属 loc=1：EKF 转向耗时 ÷1.15；它们都建不了图，绕一圈估计偏差 ≈ ' + Math.round(P.endErr * PX2CM) + 'cm</small></div>';
    } else {
      var parts = ['基础漂移 ' + fmtDrift(P.driftBase)];
      if (Math.abs(P.driftEff - P.driftBase) > 1e-9) parts.push('开启改进后 ' + fmtDrift(P.driftEff));
      html += '<div class="si-drift">' + parts.join(' → ') +
        '<small>' + (P.optOn
          ? '动画：绕一圈终点偏差 ≈ ' + Math.round(P.endErr * PX2CM) + 'cm → 回环优化后回到起点；整条轨迹最大偏差 ' + Math.round(P.maxEst * PX2CM) + ' → ' + Math.round(P.maxCorr * PX2CM) + 'cm（示意图，1px≈1.25cm）'
          : '动画：没有回环/全局优化，绕一圈终点偏差 ≈ ' + Math.round(P.endErr * PX2CM) + 'cm，地图墙会和真墙错开（示意图）') +
        '</small></div>';
    }

    var box = $('#slam-info');
    box.innerHTML = html;
    $$('#slam-info .si-modbtn').forEach(function (b) {
      b.addEventListener('click', function () { toggleMod(b.dataset.mod); });
    });
  }

  function renderList() {
    var box = $('#slam-list');
    var cats = D.TREE.nav.cats, html = '';
    cats.forEach(function (c) {
      var items = c.nodes.filter(function (n) { return !!D.SLAM_DOC[n.id]; });
      if (!items.length) return;
      html += '<div class="slam-cat">' + esc(c.name) + '</div>';
      items.forEach(function (n) {
        html += '<button class="slam-item' + (n.id === st.id ? ' on' : '') + '" data-id="' + n.id + '">' + esc(n.name) + '<small>' + esc(n.sub || D.SLAM_DOC[n.id].style) + '</small></button>';
      });
    });
    box.innerHTML = html;
    $$('#slam-list .slam-item').forEach(function (b) {
      b.addEventListener('click', function () { pick(b.dataset.id); });
    });
  }

  /* ===================== 状态切换与播放控制 ===================== */
  function rebuild() {
    st.P = buildP(st.id, st.mods);
    st.u = 0; st.lastCap = ''; st.lastProg = -1;
  }
  function pick(id) {
    if (!D.SLAM_DOC[id]) return;
    st.id = id;
    /* 如果软件面板里当前选的就是它，沿用面板里已勾的改进项 */
    var nav = st.getNav ? st.getNav() : null;
    st.mods = (nav && nav.id === id) ? (nav.mods || []).slice() : [];
    rebuild(); renderList(); renderInfo(); start();
  }
  function toggleMod(mid) {
    var i = st.mods.indexOf(mid);
    if (i >= 0) st.mods.splice(i, 1); else st.mods.push(mid);
    if (typeof st.onMods === 'function') st.onMods(st.mods.slice(), st.id);
    rebuild(); renderInfo(); start();
  }
  function stop() {
    if (st.raf) cancelAnimationFrame(st.raf);
    st.raf = 0;
  }
  function tick(ts) {
    if (!st.playing) return;
    if (!st.last) st.last = ts;
    var dt = Math.min(0.05, (ts - st.last) / 1000);
    st.last = ts;
    st.u += (dt / st.P.sched.total) * st.speed;
    if (st.u >= 1) { st.u = 1; st.playing = false; }
    draw();
    if (st.playing) st.raf = requestAnimationFrame(tick);
    else { st.raf = 0; updatePlayBtn(); }
  }
  function updatePlayBtn() {
    var b = $('#slam-play'); if (b) b.textContent = st.playing ? '⏸ 暂停' : (st.u >= 1 ? '▶ 重播' : '▶ 播放');
  }
  function start() {
    stop(); st.playing = true; st.last = 0; updatePlayBtn(); draw();
    st.raf = requestAnimationFrame(tick);
  }
  function replay() { st.u = 0; start(); }
  function togglePlay() {
    if (st.playing) { st.playing = false; stop(); updatePlayBtn(); }
    else { if (st.u >= 1) st.u = 0; start(); }
  }

  function open(opts) {
    opts = opts || {};
    if (opts.id && D.SLAM_DOC[opts.id]) st.id = opts.id;
    st.getNav = opts.getNav || null;
    st.onMods = opts.onMods || null;
    if (opts.mods) st.mods = opts.mods.slice();
    else {
      var nav = st.getNav ? st.getNav() : null;
      st.mods = (nav && nav.id === st.id) ? (nav.mods || []).slice() : [];
    }
    $('#slamdemo').hidden = false;
    rebuild(); renderList(); renderInfo(); start();
  }
  function close() {
    stop(); st.playing = false;
    var el = $('#slamdemo'); if (el) el.hidden = true;
  }

  function bind() {
    if (!$('#slamdemo')) return;
    $('#slam-close').addEventListener('click', close);
    $('#slam-play').addEventListener('click', togglePlay);
    $('#slam-replay').addEventListener('click', replay);
    $('#slam-speed').addEventListener('change', function () { st.speed = Number(this.value) || 1; });
    $('#slam-prog').addEventListener('input', function () {
      st.playing = false; stop();
      st.u = clamp(Number(this.value) / 1000, 0, 1);
      draw(); updatePlayBtn();
    });
    $('#slamdemo').addEventListener('click', function (e) { if (e.target === $('#slamdemo')) close(); });
  }
  bind();

  window.RLSlamDemo = {
    open: open, close: close,
    isOpen: function () { var el = $('#slamdemo'); return !!(el && !el.hidden); },
    /* 供自动化测试用 */
    _state: st
  };
})();