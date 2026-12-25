/* 扫地机器人工程师 v2 —— 清扫模拟器（确定性：同一套装备 + 同一 seed 必然得到同一结果）
   新增：分区算法（BCD / 形态学连通域 / 分水岭）、SLAM 漂移与建图耗时、路径规划器、传感器安装朝向、贴墙沿边 */
(function (global) {
  'use strict';

  const CS = 0.2;        // 每个格子的边长（米）
  const TURN = 4.2;      // 原地转向角速度 rad/s
  const DT = 0.05;       // 内部步长（秒）
  const SAMPLE_DT = 0.5; // 轨迹采样间隔（秒）
  const DIRS = [[1, 0], [0, 1], [-1, 0], [0, -1]];

  function norm(a) {
    while (a > Math.PI) a -= 2 * Math.PI;
    while (a < -Math.PI) a += 2 * Math.PI;
    return a;
  }
  function mulberry32(a) {
    return function () {
      a |= 0; a = a + 0x6D2B79F5 | 0;
      let t = Math.imul(a ^ a >>> 15, 1 | a);
      t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t;
      return ((t ^ t >>> 14) >>> 0) / 4294967296;
    };
  }
  function deg2rad(d) { return d * Math.PI / 180; }

  /* 每种避障方案用到的传感器、朝前允许的半角(°) 与探测距离(米) */
  const AVOID_KINDS = {
    'avoid-bump':   { kinds: ['sensor-bump'],   half: 60, range: 0.16 },
    'avoid-ir':     { kinds: ['sensor-ir'],     half: 35, range: 0.40 },
    'avoid-tof':    { kinds: ['sensor-tof', 'sensor-lidar'], half: 15, range: 0.85 },
    'avoid-lidar':  { kinds: ['sensor-lidar'], half: 180, range: 1.10 },   // 360° 激光雷达测距：不挑朝向
    'avoid-vision': { kinds: ['sensor-camera'], half: 30, range: 0.65 }
  };

  /* 传感器安装层高度（米；传感器顶部 = 层高 + 0.02m 外壳） */
  const LAYER_H = { low: 0.02, mid: 0.05, high: 0.08, tower: 0.095 };
  /* 净高家具字符 → 离地净高（米）：u 沙发底 12cm，U 床底 10cm */
  const CLEAR_H = { u: 0.12, U: 0.10 };
  const DEFAULT_BODY = { id: 'body-disc', shape: 'disc', L: 0.35, W: 0.35, H: 0.096, turnMul: 1, corner: 0, tower: true, climbMod: 0 };

  /* 传感器安装朝向：0° = 正前方；+45° = 右前方（顺时针，俯视）；安装层：low/mid/high/tower */
  function buildConfig(build, sw) {
    const sensors = build.sensors || [];
    const body = build.body || DEFAULT_BODY;
    function layerOf(s) {
      if (!s || !s.layers || !s.layers.length) return null;
      const ch = build.layers && build.layers[s.id];
      return (ch && s.layers.indexOf(ch) >= 0) ? ch : s.layers[0];
    }
    function mountable(s) {
      if (!s) return false;
      // 只有塔顶层的传感器（旋转激光雷达）需要机身有塔位；低矮机没塔位装不了
      if (s.layers && s.layers.length === 1 && s.layers[0] === 'tower' && !body.tower) return false;
      return true;
    }
    const active = sensors.filter(mountable);
    function has(id) { return active.some(function (s) { return s && s.id === id; }); }
    function posOf(id) { return (build.pos && typeof build.pos[id] === 'number') ? build.pos[id] : 0; }
    function facing(id, half) { return has(id) && Math.abs(norm(deg2rad(posOf(id)))) <= deg2rad(half) + 1e-6; }
    const power = Math.round((build.wheel.power + build.board.power + build.cleaner.power +
      sensors.reduce(function (a, s) { return a + s.power; }, 0)) * 10) / 10;

    /* 有效高度 = max(机身高度 H, 最高的已装传感器顶部) */
    let hEff = body.H || 0.096;
    active.forEach(function (s) { const l = layerOf(s); if (l && LAYER_H[l] != null) hEff = Math.max(hEff, LAYER_H[l] + 0.02); });
    hEff = Math.round(hEff * 1000) / 1000;

    function kindRange(kind) {
      if (kind === 'sensor-lidar') return has('sensor-lidar') ? 1.10 : 0;   // 顶部 360°
      if (kind === 'sensor-bump') return facing('sensor-bump', 60) ? 0.16 : 0;
      if (kind === 'sensor-ir') return facing('sensor-ir', 35) ? 0.40 : 0;
      if (kind === 'sensor-tof') return facing('sensor-tof', 15) ? 0.85 : 0;
      if (kind === 'sensor-camera') return facing('sensor-camera', 30) ? 0.65 : 0;
      return 0;
    }
    const avoidId = sw.avoid.id;
    const spec = AVOID_KINDS[avoidId];
    let bestRange = 0;
    if (spec) spec.kinds.forEach(function (k) { bestRange = Math.max(bestRange, kindRange(k)); });
    let avoidEff, look;
    if (bestRange > 0) { avoidEff = avoidId; look = bestRange; }
    else if (kindRange('sensor-bump') > 0) { avoidEff = 'avoid-bump'; look = 0.16; }
    else { avoidEff = 'blind'; look = 0.12; }
    const cliffWorks = facing('sensor-cliff', 45);
    // 避障方案失效时：退化为碰壁转向（会撞、略慢）；连碰撞开关都没朝前 → 盲走（一路磕碰，明显更慢）
    let avoidPenalty = 1;
    if (avoidEff === 'blind') avoidPenalty = 1.32;
    else if (avoidEff === 'avoid-bump') avoidPenalty = 1.05;

    const navFx = (sw.nav && sw.nav.fx) || {};
    const coverFx = (sw.cover && sw.cover.fx) || {};
    const naviFx = (sw.navi && sw.navi.fx) || {};
    const dockFx = (sw.dock && sw.dock.fx) || {};
    const coverId = sw.cover.id;
    let pattern = coverFx.pattern;
    if (!pattern) pattern = coverId.indexOf('zones') >= 0 ? 'zones' : coverId.replace('cover-', '');
    const dockMode = dockFx.dock || String(sw.dock.id || '').replace('dock-', '');
    const climbCm = Math.round((build.wheel.climb + (body.climbMod || 0)) * 10) / 10;
    return {
      speed: build.wheel.speed,
      speedEff: Math.round(build.wheel.speed / avoidPenalty * 1000) / 1000,
      avoidPenalty: avoidPenalty,
      climbCm: climbCm,
      canClimb: climbCm >= 2,
      canHighClimb: climbCm >= 3,                 // 3cm 高门槛（^）：只有履带能过
      canCarpet: !!build.cleaner.carpet,
      canLongCarpet: build.cleaner.id === 'clean-power',  // 长毛地毯（c）：只有强力滚刷+边刷
      antiTangle: !!build.cleaner.carpet,         // 防缠绕（L 线缆/拖鞋）：带滚刷的清洁模块
      cleanRadius: build.cleaner.radius + (has('sensor-dust') ? 0.03 : 0),
      hasDust: has('sensor-dust'),
      hasCliff: cliffWorks, cliffWorks: cliffWorks,
      batteryWh: build.battery.wh,
      power: power,
      nav: sw.nav.id, cover: coverId, avoid: avoidId, avoidEff: avoidEff, dock: sw.dock.id, dockMode: dockMode,
      look: look,
      pattern: pattern,
      zoneMethod: coverFx.zoneMethod || 'morph',
      edge: !!coverFx.edge, dense: !!coverFx.dense, orderNear: !!coverFx.orderNear,
      navi: naviFx.navi || 'astar',
      planTime: (naviFx.planTime != null) ? naviFx.planTime : 0.15,
      timeMul: naviFx.timeMul || 1,
      slam: navFx.slam || null, loc: navFx.loc || 0,
      drift: navFx.drift || 0, mapTime: navFx.mapTime || 0,
      turn: TURN * (navFx.turnMul || 1) * (body.turnMul || 1),
      body: body.id || 'body-disc',
      shape: body.shape || 'disc',
      tower: !!body.tower,
      hEff: hEff,
      cornerBonus: body.corner || 0,
      pos: Object.assign({}, build.pos || {})
    };
  }

  /* ================= 分区（纯函数，演示面板也会直接用） =================
     rows: 地图字符串数组；cfg: {canClimb, cliffWorks}；method: 'bcd' | 'morph' | 'water'
     返回 { labels: Int16Array(每格分区号，0=不可扫), zones:[{id,area,cells,cx,cy,minx,maxx,miny,maxy}], debug, method, W, H } */
  function partitionZones(rows, cfg, method) {
    const H = rows.length, W = rows[0].length, N = W * H;
    cfg = cfg || {};
    const floor = new Uint8Array(N);
    for (let y = 0; y < H; y++) {
      for (let x = 0; x < W; x++) {
        const ch = rows[y][x];
        // 没有悬崖传感器时，机器人不知道那是楼梯口，会把它当成普通地板来分区/规划（然后开过去跌落）
        // 净高家具 u(12cm)/U(10cm)：机身高 + 1cm ≤ 净高 才进得去（cfg.hEff 由 buildConfig 给出）
        const fit = (ch === 'u' || ch === 'U') && cfg.hEff != null && cfg.hEff + 0.01 <= CLEAR_H[ch] + 1e-9;
        floor[y * W + x] = (ch === '.' || ch === 'C' || ch === 'c' || ch === 'D' || fit ||
          (ch === '=' && cfg.canClimb) || (ch === '^' && cfg.canHighClimb) ||
          (ch === 'L' && cfg.antiTangle) || (ch === 'X' && cfg.cliffWorks === false)) ? 1 : 0;
      }
    }
    const raw = new Int32Array(N);
    const debug = { method: method };

    if (method === 'morph') {
      // ① 障碍物（含墙、家具、门槛、楼梯口）膨胀 1 格 = 把离障碍只有 1 格的地板“吃掉”，窄门（≤2 格宽）被封住
      const kept = new Uint8Array(N);
      for (let y = 0; y < H; y++) {
        for (let x = 0; x < W; x++) {
          const i = y * W + x;
          if (!floor[i]) continue;
          let ok = 1;
          for (let k = 0; k < 4; k++) {
            const nx = x + DIRS[k][0], ny = y + DIRS[k][1];
            if (nx < 0 || ny < 0 || nx >= W || ny >= H || !floor[ny * W + nx]) { ok = 0; break; }
          }
          kept[i] = ok;
        }
      }
      // ② 剩下的核心地板做 4 连通域标号
      let next = 1;
      const stack = [];
      for (let i = 0; i < N; i++) {
        if (!kept[i] || raw[i]) continue;
        raw[i] = next; stack.push(i);
        while (stack.length) {
          const c = stack.pop(), cx = c % W, cy = (c - cx) / W;
          for (let k = 0; k < 4; k++) {
            const nx = cx + DIRS[k][0], ny = cy + DIRS[k][1];
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
            const ni = ny * W + nx;
            if (kept[ni] && !raw[ni]) { raw[ni] = next; stack.push(ni); }
          }
        }
        next++;
      }
      // ③ 被吃掉的地板按 BFS 就近归还给最近的核心连通域
      const q = [];
      for (let i = 0; i < N; i++) if (raw[i]) q.push(i);
      let qi = 0;
      while (qi < q.length) {
        const c = q[qi++], cx = c % W, cy = (c - cx) / W;
        for (let k = 0; k < 4; k++) {
          const nx = cx + DIRS[k][0], ny = cy + DIRS[k][1];
          if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
          const ni = ny * W + nx;
          if (floor[ni] && !raw[ni]) { raw[ni] = raw[c]; q.push(ni); }
        }
      }
      const dg = new Uint8Array(N);
      for (let i = 0; i < N; i++) dg[i] = floor[i] ? (kept[i] ? 2 : 1) : 0;
      debug.grid = dg;
    } else if (method === 'bcd') {
      // 牛耕式细胞分解：一条竖线从左往右扫，每列的“可扫区间”和上一列比较：
      // 新出现 / 一分为二 / 二合为一 → 开新细胞；延续 → 沿用旧细胞
      let next = 1;
      let prev = [];
      for (let x = 0; x < W; x++) {
        const cur = [];
        let y = 0;
        while (y < H) {
          if (floor[y * W + x]) {
            const y0 = y;
            while (y < H && floor[y * W + x]) y++;
            cur.push({ y0: y0, y1: y - 1, label: 0, prevs: [] });
          } else y++;
        }
        cur.forEach(function (c) {
          c.prevs = prev.filter(function (p) { return !(p.y1 < c.y0 || p.y0 > c.y1); });
        });
        const use = {};
        cur.forEach(function (c) { c.prevs.forEach(function (p) { use[p.label] = (use[p.label] || 0) + 1; }); });
        cur.forEach(function (c) {
          if (c.prevs.length === 1 && use[c.prevs[0].label] === 1) c.label = c.prevs[0].label; // 延续（floor / ceiling 事件）
          else c.label = next++;                                                              // 新细胞（in / out / middle 事件）
          for (let yy = c.y0; yy <= c.y1; yy++) raw[yy * W + x] = c.label;
        });
        prev = cur.map(function (c) { return { y0: c.y0, y1: c.y1, label: c.label }; });
      }
      debug.rawMax = next - 1;
    } else {
      // 距离变换 + 分水岭
      const dist = new Int16Array(N).fill(-1);
      const q = [];
      for (let i = 0; i < N; i++) if (!floor[i]) { dist[i] = 0; q.push(i); }
      let qi = 0;
      while (qi < q.length) {
        const c = q[qi++], cx = c % W, cy = (c - cx) / W;
        for (let k = 0; k < 4; k++) {
          const nx = cx + DIRS[k][0], ny = cy + DIRS[k][1];
          if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
          const ni = ny * W + nx;
          if (dist[ni] < 0) { dist[ni] = dist[c] + 1; q.push(ni); }
        }
      }
      // 种子：距离场的局部极大值（离墙最远的“山顶”）
      const cells = [];
      let maxD = 0;
      for (let i = 0; i < N; i++) if (floor[i]) { cells.push(i); if (dist[i] > maxD) maxD = dist[i]; }
      cells.sort(function (a, b) { return dist[b] - dist[a] || a - b; });
      const isSeed = new Uint8Array(N);
      const seedPos = [];
      const seedInfo = [];
      const R = Math.max(3, Math.round(maxD * 0.6));   // 种子间最小抑制半径：避免把一间房切得太碎
      let next = 1;
      cells.forEach(function (i) {
        if (dist[i] < 2 || isSeed[i] || raw[i]) return;
        const cx = i % W, cy = (i - cx) / W;
        let isMax = true, hasSeed = false;
        for (let dy = -1; dy <= 1; dy++) {
          for (let dx = -1; dx <= 1; dx++) {
            if (!dx && !dy) continue;
            const nx = cx + dx, ny = cy + dy;
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
            const ni = ny * W + nx;
            if (!floor[ni]) continue;
            if (dist[ni] > dist[i]) isMax = false;
            if (isSeed[ni]) hasSeed = true;
          }
        }
        if (!isMax || hasSeed) return;
        for (let k = 0; k < seedPos.length; k++) {
          if (Math.abs(seedPos[k][0] - cx) <= R && Math.abs(seedPos[k][1] - cy) <= R) return;
        }
        raw[i] = next++; isSeed[i] = 1; seedPos.push([cx, cy]);
        seedInfo.push({ x: cx, y: cy, d: dist[i], label: raw[i] });
      });
      // 从高到低按“水位”淹没，两片水相遇处就是分水岭（分区边界）
      const buckets = [];
      for (let d = 0; d <= maxD; d++) buckets.push([]);
      for (let i = 0; i < N; i++) if (isSeed[i]) buckets[dist[i]].push(i);
      for (let d = maxD; d >= 1; d--) {
        const bk = buckets[d];
        for (let bi = 0; bi < bk.length; bi++) {
          const c = bk[bi], cx = c % W, cy = (c - cx) / W;
          for (let k = 0; k < 4; k++) {
            const nx = cx + DIRS[k][0], ny = cy + DIRS[k][1];
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
            const ni = ny * W + nx;
            if (floor[ni] && !raw[ni]) { raw[ni] = raw[c]; buckets[dist[ni]].push(ni); }
          }
        }
      }
      // 兜底：没被淹没到的（一般不会发生）
      for (let i = 0; i < N; i++) {
        if (floor[i] && !raw[i]) {
          const cx = i % W, cy = (i - cx) / W;
          let lab = 0;
          for (let k = 0; k < 4 && !lab; k++) {
            const nx = cx + DIRS[k][0], ny = cy + DIRS[k][1];
            if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
            lab = raw[ny * W + nx];
          }
          raw[i] = lab || next++;
        }
      }
      debug.dist = dist;
      debug.maxD = maxD;
      debug.seeds = seedInfo;   // [{x,y,d,label}] 供分区演示动画画“山顶种子”
      debug.seedR = R;
    }

    debug.rawLabels = raw.slice();   // 合并碎块之前的原始细胞（分区演示面板画“中间过程”用）

    // 工程化收尾：把面积过小（< 1 ㎡）的碎块并入共享边界最长的邻居分区
    (function mergeSmallCells(minCells) {
      for (let pass = 0; pass < 64; pass++) {
        const size = {};
        for (let i = 0; i < N; i++) if (raw[i]) size[raw[i]] = (size[raw[i]] || 0) + 1;
        let small = -1, smallSize = Infinity;
        Object.keys(size).forEach(function (k) {
          const l = Number(k);
          if (size[l] < minCells && size[l] < smallSize) { smallSize = size[l]; small = l; }
        });
        if (small < 0) break;
        const adj = {};
        for (let y = 0; y < H; y++) {
          for (let x = 0; x < W; x++) {
            const i = y * W + x;
            if (raw[i] !== small) continue;
            if (x + 1 < W && raw[i + 1] && raw[i + 1] !== small) adj[raw[i + 1]] = (adj[raw[i + 1]] || 0) + 1;
            if (y + 1 < H && raw[i + W] && raw[i + W] !== small) adj[raw[i + W]] = (adj[raw[i + W]] || 0) + 1;
            if (x > 0 && raw[i - 1] && raw[i - 1] !== small) adj[raw[i - 1]] = (adj[raw[i - 1]] || 0) + 1;
            if (y > 0 && raw[i - W] && raw[i - W] !== small) adj[raw[i - W]] = (adj[raw[i - W]] || 0) + 1;
          }
        }
        let best = -1, bestScore = -1;
        Object.keys(adj).forEach(function (k) {
          const sc = adj[k] * 1000 + (size[k] || 0);
          if (sc > bestScore) { bestScore = sc; best = Number(k); }
        });
        if (best < 0) break; // 孤立碎块（不与其他分区相邻）保留
        for (let i = 0; i < N; i++) if (raw[i] === small) raw[i] = best;
      }
    })(25);

    // 归一化：按首次出现顺序把标签压成 1..K
    const map = {};
    let K = 0;
    for (let i = 0; i < N; i++) {
      const l = raw[i];
      if (!l) continue;
      if (!map[l]) map[l] = ++K;
      raw[i] = map[l];
    }
    const labels = new Int16Array(N);
    const zs = [];
    for (let k = 0; k < K; k++) zs.push({ id: k + 1, cells: 0, sx: 0, sy: 0, minx: W, maxx: 0, miny: H, maxy: 0 });
    for (let i = 0; i < N; i++) {
      const l = raw[i];
      if (!l) continue;
      labels[i] = l;
      const z = zs[l - 1], x = i % W, y = (i - x) / W;
      z.cells++; z.sx += x; z.sy += y;
      if (x < z.minx) z.minx = x;
      if (x > z.maxx) z.maxx = x;
      if (y < z.miny) z.miny = y;
      if (y > z.maxy) z.maxy = y;
    }
    const zones = zs.filter(function (z) { return z.cells > 0; }).map(function (z) {
      return {
        id: z.id, cells: z.cells, area: z.cells * CS * CS,
        cx: (z.sx / z.cells + 0.5) * CS, cy: (z.sy / z.cells + 0.5) * CS,
        minx: z.minx, maxx: z.maxx, miny: z.miny, maxy: z.maxy
      };
    });
    return { labels: labels, zones: zones, debug: debug, method: method, W: W, H: H };
  }

  /* ================= 主模拟 ================= */
  function runSimulation(level, build, sw, seed) {
    const cfg = buildConfig(build, sw);
    const rows = level.map, H = rows.length, W = rows[0].length, N = W * H;
    const dirt = new Uint8Array(N);
    const cleanT = new Float32Array(N).fill(-1);
    let totalDirt = 0, dockIdx = -1;
    for (let y = 0; y < H; y++) {
      for (let x = 0; x < W; x++) {
        const ch = rows[y][x];
        if (ch === '.' || ch === 'C' || ch === 'c' || ch === 'u' || ch === 'U' || ch === 'L') { dirt[y * W + x] = 1; totalDirt++; }   // L 上的灰也算：没防缠绕就永远扫不到
        else if (ch === 'D') dockIdx = y * W + x;
      }
    }
    const dock = { x: ((dockIdx % W) + 0.5) * CS, y: (((dockIdx / W) | 0) + 0.5) * CS };
    const rng = mulberry32(seed == null ? 1 : seed);
    function rand() { return rng(); }

    const sim = {
      t: 0, x: dock.x, y: dock.y, th: -Math.PI / 2,
      battery: cfg.batteryWh, collisions: 0, cleaned: 0, total: totalDirt,
      lastProgress: 0, mode: 'clean', fell: false, docked: false,
      reason: null, wasBlocked: false,
      events: [], trace: []
    };

    let lastEv = { text: '', t: -99 };
    function ev(text) {
      if (lastEv.text === text && sim.t - lastEv.t < 4) return;
      lastEv = { text: text, t: Math.round(sim.t * 10) / 10 };
      sim.events.push({ t: Math.round(sim.t * 10) / 10, text: text });
    }

    function chAt(x, y) {
      const cx = Math.floor(x / CS), cy = Math.floor(y / CS);
      if (cx < 0 || cy < 0 || cx >= W || cy >= H) return '#';
      return rows[cy][cx];
    }
    function passable(ch) {
      if (ch === '.' || ch === 'C' || ch === 'c' || ch === 'D') return true;
      if (ch === 'u' || ch === 'U') return cfg.hEff + 0.01 <= CLEAR_H[ch] + 1e-9;     // 钻得进净高家具才可走
      if (ch === '=') return cfg.canClimb;                                            // 2cm 门槛
      if (ch === '^') return cfg.canHighClimb;                                        // 3cm 高门槛（履带）
      if (ch === 'L') return cfg.antiTangle;                                          // 线缆/拖鞋（防缠绕滚刷）
      return false;
    }
    function cellOf(x, y) {
      const cx = Math.max(0, Math.min(W - 1, Math.floor(x / CS)));
      const cy = Math.max(0, Math.min(H - 1, Math.floor(y / CS)));
      return cy * W + cx;
    }
    function walkable(i) {
      const ch = rows[(i / W) | 0][i % W];
      return passable(ch) || (ch === 'X' && !cfg.cliffWorks); // 没有悬崖传感器：不知道是台阶，会开过去
    }
    function frontBlocked(look) {
      const dx = Math.cos(sim.th), dy = Math.sin(sim.th);
      for (let d = 0.07; d <= look + 1e-9; d += 0.03) {
        const ch = chAt(sim.x + dx * d, sim.y + dy * d);
        if (ch === '#') return { blocked: true, dist: d, kind: 'wall' };
        if (ch === 'T') return { blocked: true, dist: d, kind: 'furniture' };
        if ((ch === 'u' || ch === 'U') && !passable(ch)) return { blocked: true, dist: d, kind: 'lowfurniture' };
        if (ch === 'L' && !cfg.antiTangle) return { blocked: true, dist: d, kind: 'cable' };
        if (ch === '=' && !cfg.canClimb) return { blocked: true, dist: d, kind: 'threshold' };
        if (ch === '^' && !cfg.canHighClimb) return { blocked: true, dist: d, kind: 'threshold' };
        if (ch === 'X' && cfg.cliffWorks) return { blocked: true, dist: d, kind: 'cliff' };
      }
      return { blocked: false, dist: Infinity, kind: '' };
    }
    function moveForward(d) {
      const nx = sim.x + Math.cos(sim.th) * d, ny = sim.y + Math.sin(sim.th) * d;
      const ch = chAt(nx, ny);
      if (ch === 'X' && !cfg.cliffWorks) { sim.fell = true; sim.x = nx; sim.y = ny; return false; }
      if (!passable(ch)) return false;
      sim.x = nx; sim.y = ny;
      return true;
    }
    function turnToward(target, dt) {
      const d = norm(target - sim.th);
      const step = cfg.turn * dt;
      if (Math.abs(d) <= step) { sim.th = norm(target); return true; }
      sim.th = norm(sim.th + Math.sign(d) * step);
      return false;
    }
    function clean() {
      const r = cfg.cleanRadius;
      const rxI = Math.floor(sim.x / CS), ryI = Math.floor(sim.y / CS);
      const botCh = (ryI >= 0 && ryI < H && rxI >= 0 && rxI < W) ? rows[ryI][rxI] : '#';
      const under = (botCh === 'u' || botCh === 'U');   // 机器人自己已钻进净高家具下面
      const cx0 = Math.max(0, Math.floor((sim.x - r) / CS)), cx1 = Math.min(W - 1, Math.floor((sim.x + r) / CS));
      const cy0 = Math.max(0, Math.floor((sim.y - r) / CS)), cy1 = Math.min(H - 1, Math.floor((sim.y + r) / CS));
      for (let cy = cy0; cy <= cy1; cy++) {
        for (let cx = cx0; cx <= cx1; cx++) {
          const i = cy * W + cx;
          if (!dirt[i]) continue;
          const cc = rows[cy][cx];
          if (cc === 'C' && !cfg.canCarpet) continue;
          if (cc === 'c' && !cfg.canLongCarpet) continue;
          if (cc === 'L' && !cfg.antiTangle) continue;   // 没防缠绕：线缆缠住滚刷，扫不了
          // 净高家具底下的灰：只有机器人自己钻进去了才扫得到（站在床沿外面边刷够不到里面）
          if ((cc === 'u' || cc === 'U') && !under) continue;
          const dx = (cx + 0.5) * CS - sim.x, dy = (cy + 0.5) * CS - sim.y;
          if (dx * dx + dy * dy <= r * r) {
            dirt[i] = 0; cleanT[i] = sim.t;
            sim.cleaned++; sim.lastProgress = sim.t;
          }
        }
      }
    }
    function isBoundary(cx, cy) {
      for (let d = 0; d < 4; d++) {
        const nx = cx + DIRS[d][0], ny = cy + DIRS[d][1];
        const c = (nx < 0 || ny < 0 || nx >= W || ny >= H) ? '#' : rows[ny][nx];
        if (c === '#' || c === 'T') return true;
      }
      return false;
    }
    function bfsPath(startIdx, goalTest, boundaryOnly) {
      const dist = new Int32Array(N).fill(-1);
      const prev = new Int32Array(N).fill(-1);
      const q = new Int32Array(N);
      let qh = 0, qt = 0;
      dist[startIdx] = 0; q[qt++] = startIdx;
      while (qh < qt) {
        const cur = q[qh++];
        if (cur !== startIdx && goalTest(cur)) {
          const path = [];
          let c = cur;
          while (c !== startIdx) { path.push(c); c = prev[c]; }
          path.reverse();
          return path;
        }
        const cx = cur % W, cy = (cur / W) | 0;
        for (let d = 0; d < 4; d++) {
          const nx = cx + DIRS[d][0], ny = cy + DIRS[d][1];
          if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
          const ni = ny * W + nx;
          if (dist[ni] >= 0) continue;
          if (!walkable(ni)) continue;
          if (boundaryOnly && ni !== dockIdx && !isBoundary(nx, ny)) continue;
          dist[ni] = dist[cur] + 1; prev[ni] = cur; q[qt++] = ni;
        }
      }
      return null;
    }
    /* A* 栅格最短路（曼哈顿启发式） */
    function astarPath(fromIdx, toIdx) {
      if (fromIdx === toIdx) return [];
      const g = new Float32Array(N).fill(Infinity);
      const prev = new Int32Array(N).fill(-1);
      const open = [fromIdx];
      const inOpen = new Uint8Array(N);
      const tx = toIdx % W, ty = (toIdx / W) | 0;
      g[fromIdx] = 0; inOpen[fromIdx] = 1;
      while (open.length) {
        let bi = 0, bf = Infinity;
        for (let k = 0; k < open.length; k++) {
          const c = open[k];
          const f = g[c] + Math.abs(c % W - tx) + Math.abs(((c / W) | 0) - ty);
          if (f < bf) { bf = f; bi = k; }
        }
        const c = open.splice(bi, 1)[0]; inOpen[c] = 0;
        if (c === toIdx) break;
        const cx = c % W, cy = (c / W) | 0;
        for (let k = 0; k < 4; k++) {
          const nx = cx + DIRS[k][0], ny = cy + DIRS[k][1];
          if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
          const ni = ny * W + nx;
          if (!walkable(ni)) continue;
          const ng = g[c] + 1;
          if (ng < g[ni]) { g[ni] = ng; prev[ni] = c; if (!inOpen[ni]) { open.push(ni); inOpen[ni] = 1; } }
        }
      }
      if (prev[toIdx] < 0) return null;
      const path = [];
      for (let c = toIdx; c !== fromIdx; c = prev[c]) path.push(c);
      path.reverse();
      return path;
    }
    /* 按所选“导航与路径规划”算法求一条路：A* 与 JPS 用 A*；Dijkstra / 不规划用 BFS；DWA/APF/RRT 用 A* 但耗时系数更大 */
    function plannerPath(fromIdx, toIdx) {
      if (cfg.navi === 'dijkstra' || cfg.navi === 'none') return bfsPath(fromIdx, function (i) { return i === toIdx; }, false);
      return astarPath(fromIdx, toIdx);
    }

    /* ---------- 分区结果（仅分区模式需要） ---------- */
    let gr = null;
    if (cfg.pattern === 'zones') {
      gr = partitionZones(rows, { canClimb: cfg.canClimb, canHighClimb: cfg.canHighClimb, antiTangle: cfg.antiTangle, cliffWorks: cfg.cliffWorks, hEff: cfg.hEff }, cfg.zoneMethod);
    }

    const brain = {
      sp: { L: 0.5, trav: 0, turns: 0, sign: 1, mode: 'spiral', edgeLeft: 0, turnTo: null },
      bo: { laneDir: 1, shiftDir: 0, phase: 'lane', shiftLeft: 0, first: true, seekDir: 3 },
      rpath: null, returnSpeed: 1, wait: 0, zDone: false,
      wp: null, phase: null, lastZone: 0
    };

    /* ---------- 贴墙沿边：按“最近未访问边界格”串成一条绕边路线，再合并共线点 ---------- */
    function boundarySteps() {
      const list = [];
      for (let i = 0; i < N; i++) {
        const x = i % W, y = (i / W) | 0;
        if (!walkable(i)) continue;
        if (isBoundary(x, y)) list.push(i);
      }
      const used = new Uint8Array(N);
      const out = [];
      let cur = cellOf(sim.x, sim.y);
      while (true) {
        let bi = -1, bd = Infinity;
        const cx = cur % W, cy = (cur / W) | 0;
        for (let k = 0; k < list.length; k++) {
          const c = list[k];
          if (used[c]) continue;
          const d = Math.abs(c % W - cx) + Math.abs(((c / W) | 0) - cy);
          if (d < bd) { bd = d; bi = k; }
        }
        if (bi < 0) break;
        const c = list[bi]; used[c] = 1; out.push(c); cur = c;
      }
      const simp = [];
      for (let k = 0; k < out.length; k++) {
        const c = out[k];
        if (simp.length >= 2) {
          const a = simp[simp.length - 2], b = simp[simp.length - 1];
          const d1x = (b % W) - (a % W), d1y = ((b / W) | 0) - ((a / W) | 0);
          const d2x = (c % W) - (b % W), d2y = ((c / W) | 0) - ((b / W) | 0);
          const adj1 = Math.abs(d1x) + Math.abs(d1y) === 1, adj2 = Math.abs(d2x) + Math.abs(d2y) === 1;
          if (adj1 && adj2 && d1x === d2x && d1y === d2y) { simp[simp.length - 1] = c; continue; }
        }
        simp.push(c);
      }
      return simp.map(function (c) { return { cell: c, zone: 0, edge: true }; });
    }

    /* ---------- 分区内弓字路线：沿分区较长的边铺 lane（默认 3 格一条，加密模式 2 格一条），按奇偶来回 ----------
       每条 lane 的“扫幅”要罩住本行 ±1 行：所以取段时把 row-1..row+1 三行里属于本分区的位置都算进来，
       端点选在本分区内真实可站的格子（优先本行），路径由路点规划器连接 —— 这样分区形状不规则也不会漏边 */
    function zoneLanes(z) {
      const lanes = [];
      const horiz = (z.maxx - z.minx) >= (z.maxy - z.miny);
      const c0 = horiz ? z.miny : z.minx, c1 = horiz ? z.maxy : z.maxx;
      const maxRow = horiz ? H - 1 : W - 1;
      const step = cfg.dense ? 2 : 3;
      const rowsAt = [];
      for (let c = c0; c <= c1; c += step) rowsAt.push(c);
      if (rowsAt[rowsAt.length - 1] < c1) rowsAt.push(c1);
      function inZoneAt(rr, cc) {
        if (horiz) { if (rr < 0 || rr >= H || cc < 0 || cc >= W) return false; return gr.labels[rr * W + cc] === z.id; }
        if (cc < 0 || cc >= W || rr < 0 || rr >= H) return false; return gr.labels[rr * W + cc] === z.id;
      }
      function pickCell(rr, cc) {
        // 横向 lane：在列 cc 上挑本行/±1 行属于本分区的格；纵向 lane：在行 rr 上挑本列/±1 列属于本分区的格
        if (horiz) {
          const cand = [rr, rr - 1, rr + 1];
          for (let t = 0; t < 3; t++) {
            const r2 = cand[t];
            if (r2 >= 0 && r2 < H && gr.labels[r2 * W + cc] === z.id) return r2 * W + cc;
          }
        } else {
          const cand = [cc, cc - 1, cc + 1];
          for (let t = 0; t < 3; t++) {
            const c2 = cand[t];
            if (c2 >= 0 && c2 < W && gr.labels[rr * W + c2] === z.id) return rr * W + c2;
          }
        }
        return -1;
      }
      for (let k = 0; k < rowsAt.length; k++) {
        let j = 0;
        const r = rand();
        if (cfg.drift > 0 && k > 0 && k < rowsAt.length - 1) j = Math.round((r * 2 - 1) * cfg.drift / CS); // SLAM 漂移 → 每条 lane 横向偏一点
        const row = rowsAt[k] + j;
        if (row < 0 || row > maxRow) continue;
        const runs = [];
        if (horiz) {
          let firstX = -1, lastX = -1;
          for (let x = z.minx; x <= z.maxx + 1; x++) {
            const inZ = x <= z.maxx && (inZoneAt(row, x) || inZoneAt(row - 1, x) || inZoneAt(row + 1, x));
            if (inZ) { if (firstX < 0) firstX = x; lastX = x; }
            else if (firstX >= 0) { runs.push([firstX, lastX]); firstX = -1; lastX = -1; }
          }
          const picked = [];
          runs.forEach(function (rn) {
            const a = pickCell(row, rn[0]), b = pickCell(row, rn[1]);
            if (a >= 0 && b >= 0) picked.push([a, b]);
          });
          if (!picked.length) continue;
          if (k % 2 === 1) picked.reverse();
          picked.forEach(function (rn) {
            const rev = k % 2 === 1;
            const a = rev ? rn[1] : rn[0], b = rev ? rn[0] : rn[1];
            lanes.push(a);
            if (b !== a) lanes.push(b);
          });
        } else {
          let firstY = -1, lastY = -1;
          for (let y = z.miny; y <= z.maxy + 1; y++) {
            const inZ = y <= z.maxy && (inZoneAt(y, row) || inZoneAt(y, row - 1) || inZoneAt(y, row + 1));
            if (inZ) { if (firstY < 0) firstY = y; lastY = y; }
            else if (firstY >= 0) { runs.push([firstY, lastY]); firstY = -1; lastY = -1; }
          }
          const picked = [];
          runs.forEach(function (rn) {
            const a = pickCell(rn[0], row), b = pickCell(rn[1], row);
            if (a >= 0 && b >= 0) picked.push([a, b]);
          });
          if (!picked.length) continue;
          if (k % 2 === 1) picked.reverse();
          picked.forEach(function (rn) {
            const rev = k % 2 === 1;
            const a = rev ? rn[1] : rn[0], b = rev ? rn[0] : rn[1];
            lanes.push(a);
            if (b !== a) lanes.push(b);
          });
        }
      }
      return lanes;
    }
    function zoneOrderNear() {
      const ids = gr.zones.map(function (z) { return z.id; });
      if (!ids.length) return ids;
      const dockZone = gr.labels[dockIdx] || ids[0];
      const rest = ids.filter(function (i) { return i !== dockZone; });
      const out = [dockZone];
      let cx = dock.x, cy = dock.y;
      while (rest.length) {
        let bi = 0, bd = Infinity;
        for (let k = 0; k < rest.length; k++) {
          const z = gr.zones[rest[k] - 1];
          const d = Math.hypot(z.cx - cx, z.cy - cy);
          if (d < bd) { bd = d; bi = k; }
        }
        const id = rest.splice(bi, 1)[0];
        out.push(id);
        cx = gr.zones[id - 1].cx; cy = gr.zones[id - 1].cy;
      }
      return out;
    }
    function buildZonePlan() {
      const steps = [];
      if (cfg.edge) boundarySteps().forEach(function (s) { steps.push(s); });
      const order = cfg.orderNear ? zoneOrderNear() : gr.zones.map(function (z) { return z.id; });
      order.forEach(function (zid) {
        const z = gr.zones[zid - 1];
        if (!z) return;
        zoneLanes(z).forEach(function (c) { steps.push({ cell: c, zone: zid }); });
      });
      return steps;
    }

    if (cfg.pattern === 'zones') {
      brain.wp = { steps: buildZonePlan(), i: 0, path: null };
    } else if (cfg.pattern === 'boustro' && cfg.edge) {
      brain.wp = { steps: boundarySteps(), i: 0, path: null };
      brain.phase = 'edge';
    }

    function stepRandom(dt) {
      if (brain.wait > 0) { brain.wait -= dt; return; }
      const f = frontBlocked(cfg.look);
      if (f.blocked) {
        const turn = Math.PI * (0.55 + 0.9 * rand());
        sim.th = norm(sim.th + (rand() < 0.5 ? turn : -turn));
        brain.wait = 1.6;
        return;
      }
      if (!moveForward(cfg.speedEff * dt)) {
        sim.th = norm(sim.th + Math.PI * (0.45 + 0.5 * rand()));
        return;
      }
      if (rand() < dt / 3.2) sim.th = norm(sim.th + (rand() - 0.5) * 0.8);
    }

    function blockedDir(angle, look) {
      const dx = Math.cos(angle), dy = Math.sin(angle);
      for (let d = 0.07; d <= look + 1e-9; d += 0.03) {
        const ch = chAt(sim.x + dx * d, sim.y + dy * d);
        if (ch === '#' || ch === 'T') return true;
        if (ch === '=' && !cfg.canClimb) return true;
        if (ch === '^' && !cfg.canHighClimb) return true;
        if ((ch === 'u' || ch === 'U') && !passable(ch)) return true;
        if (ch === 'L' && !cfg.antiTangle) return true;
        if (ch === 'X' && cfg.cliffWorks) return true;
      }
      return false;
    }

    function stepSpiral(dt) {
      const sp = brain.sp;
      const look = Math.min(cfg.look, 0.3);
      if (sp.mode === 'edge') {
        if (sp.turnTo != null) {
          if (!turnToward(sp.turnTo, dt)) return;
          sp.turnTo = null;
        }
        if (blockedDir(sim.th, look)) { sp.turnTo = norm(sim.th - Math.PI / 2); return; }
        if (!blockedDir(sim.th + Math.PI / 2, 0.32)) { sp.turnTo = norm(sim.th + Math.PI / 2); return; }
        if (!moveForward(cfg.speedEff * dt)) { sp.turnTo = norm(sim.th - Math.PI / 2); return; }
        sp.edgeLeft -= dt;
        if (sp.edgeLeft <= 0) {
          sim.th = norm(sim.th - Math.PI / 2);
          brain.sp = { L: 0.5, trav: 0, turns: 0, sign: -1, mode: 'spiral', edgeLeft: 0, turnTo: null };
        }
        return;
      }
      if (blockedDir(sim.th, look) || !moveForward(cfg.speedEff * dt)) {
        sp.mode = 'edge'; sp.edgeLeft = 5; sp.turnTo = null;
        return;
      }
      sp.trav += cfg.speedEff * dt;
      if (sp.trav >= sp.L) {
        sp.trav = 0; sp.turns++;
        sim.th = norm(sim.th + sp.sign * Math.PI / 2);
        if (sp.turns % 2 === 0) sp.L += 0.4;
      }
    }

    function stepBoustro(dt) {
      const bo = brain.bo;
      if (bo.phase === 'lane') {
        const target = bo.laneDir * Math.PI / 2;
        if (!turnToward(target, dt)) return;
        const f = frontBlocked(0.24);
        if (f.blocked) {
          if (f.kind === 'cliff') ev('悬崖传感器：检测到落差，绕开');
          if (bo.first) { bo.first = false; bo.laneDir = (bo.laneDir + 2) % 4; return; }
          bo.phase = 'shift';
          bo.shiftLeft = cfg.dense ? 0.2 : 0.4;
          return;
        }
        moveForward(cfg.speedEff * dt);
      } else {
        const target = bo.shiftDir * Math.PI / 2;
        if (!turnToward(target, dt)) return;
        const f = frontBlocked(0.24);
        if (f.blocked || !moveForward(cfg.speedEff * dt)) {
          bo.laneDir = (bo.laneDir + 2) % 4;
          bo.phase = 'lane';
          return;
        }
        bo.shiftLeft -= cfg.speedEff * dt;
        if (bo.shiftLeft <= 0) { bo.laneDir = (bo.laneDir + 2) % 4; bo.phase = 'lane'; }
      }
    }

    function followPath(path, dt, speed) {
      if (!path || !path.length) return true;
      let guard = 0;
      while (path.length && guard++ < 12) {
        const i = path[0];
        const tx = (i % W + 0.5) * CS, ty = (((i / W) | 0) + 0.5) * CS;
        if (Math.hypot(tx - sim.x, ty - sim.y) < 0.1) { path.shift(); continue; }
        break;
      }
      if (!path.length) return true;
      const i = path[0];
      const tx = (i % W + 0.5) * CS, ty = (((i / W) | 0) + 0.5) * CS;
      const ang = Math.atan2(ty - sim.y, tx - sim.x);
      const diff = norm(ang - sim.th);
      if (Math.abs(diff) > 0.3) {
        sim.th = norm(sim.th + Math.sign(diff) * Math.min(Math.abs(diff), cfg.turn * dt));
        return false;
      }
      sim.th = norm(sim.th + Math.max(-cfg.turn * dt, Math.min(cfg.turn * dt, diff)));
      if (!moveForward(speed * dt)) sim.th = norm(sim.th + (diff >= 0 ? 1 : -1) * 1.5 * dt);
      return false;
    }

    /* 路点队列：分区弓字 / 贴墙沿边都用它。返回 true 表示队列全部走完 */
    function stepWaypoints(dt) {
      const wp = brain.wp;
      if (!wp || wp.i >= wp.steps.length) return true;
      if (!wp.path) {
        const st = wp.steps[wp.i];
        const from = cellOf(sim.x, sim.y);
        if (from === st.cell) { wp.i++; wp.path = null; return wp.i >= wp.steps.length; }
        if (cfg.planTime > 0) { sim.t += cfg.planTime; sim.battery -= cfg.power * cfg.planTime / 3600; }
        const p = plannerPath(from, st.cell);
        if (!p) {
          wp.i++; wp.path = null; return wp.i >= wp.steps.length; // 到不了（例如门槛爬不过去）
        }
        if (cfg.timeMul > 1) {
          const extra = p.length * CS / cfg.speed * (cfg.timeMul - 1);
          sim.t += extra; sim.battery -= cfg.power * extra / 3600;
        }
        wp.path = p;
        if (st.zone && st.zone !== brain.lastZone) {
          brain.lastZone = st.zone;
          const z = gr.zones[st.zone - 1];
          if (z) ev('进入分区 ' + st.zone + '（' + z.area.toFixed(1) + ' ㎡）');
        }
        if (!wp.path.length) { wp.i++; wp.path = null; return wp.i >= wp.steps.length; }
      }
      const done = followPath(wp.path, dt, cfg.speedEff);
      if (done || wp.path.length === 0) { wp.i++; wp.path = null; }
      return wp.i >= wp.steps.length;
    }

    function startReturn(cause) {
      sim.mode = 'return';
      if (cause === 'done') ev('清扫完成，开始回充');
      else if (cause === 'low') ev('电量不足，提前返回充电座');
      else if (cause === 'plateau') ev('有些地方清扫不到，尝试回充');
      else ev('清扫完成，开始回充');
      if (cfg.dockMode === 'manual') { finish('noDock'); return; }
      const boundary = cfg.dockMode === 'wall';
      const from = cellOf(sim.x, sim.y);
      let path;
      if (boundary) {
        path = bfsPath(from, function (i) { return i === dockIdx; }, true);
        if (!path) path = bfsPath(from, function (i) { return i === dockIdx; }, false);
      } else {
        if (cfg.planTime > 0) { sim.t += cfg.planTime; sim.battery -= cfg.power * cfg.planTime / 3600; }
        path = plannerPath(from, dockIdx);
        if (!path) path = bfsPath(from, function (i) { return i === dockIdx; }, false);
      }
      if (!path) { finish('stuck'); return; }
      brain.rpath = path;
      if (boundary) { brain.returnSpeed = Math.max(0.08, cfg.speedEff * 0.5); ev('沿墙搜索充电座…'); }
      else if (cfg.dockMode === 'irmap') { brain.returnSpeed = cfg.speedEff * 1.08; ev('地图导航 + 红外信标对准入座'); }
      else brain.returnSpeed = cfg.speedEff / cfg.timeMul;
    }

    function stepReturn(dt) {
      if (!brain.rpath) return;
      followPath(brain.rpath, dt, brain.returnSpeed);
      if (brain.rpath.length === 0) { sim.docked = true; finish('docked'); }
    }

    let finished = false;
    function finish(reason) {
      if (finished) return;
      finished = true;
      sim.reason = reason;
      sim.mode = 'done';
      if (reason === 'docked') ev('已回到充电座');
      else if (reason === 'fall') ev('跌落！前方是向下的台阶');
      else if (reason === 'battery') ev('电量耗尽');
      else if (reason === 'timeout') ev('时间到，试运行结束');
    }

    /* SLAM 建图 / 优化阶段：先把建图耗时与耗电算进去 */
    if (cfg.mapTime > 0) {
      const mt = Math.min(cfg.mapTime, Math.max(0, level.timeLimit - 1));
      sim.t = mt;
      sim.battery = Math.max(0, sim.battery - cfg.power * mt / 3600);
      ev('SLAM 建图与优化：用时 ' + Math.round(mt) + ' 秒');
    }

    let nextSample = 0;
    while (!finished && sim.t < level.timeLimit) {
      if (sim.mode === 'clean') {
        if (brain.phase === 'edge' || brain.phase === 'back') {
          if (stepWaypoints(DT)) {
            if (brain.phase === 'edge') {
              // 贴墙沿边走完后先回到充电座旁边，再按原弓字走法从墙角起扫（弓字只往一侧平移，必须从边缘开始）
              brain.phase = 'back';
              brain.wp = { steps: [{ cell: dockIdx, zone: 0 }], i: 0, path: null };
            } else {
              brain.phase = null; brain.wp = null;
              brain.bo = { laneDir: 1, shiftDir: 0, phase: 'lane', shiftLeft: 0, first: true };
            }
          }
        } else if (cfg.pattern === 'random') stepRandom(DT);
        else if (cfg.pattern === 'spiral') stepSpiral(DT);
        else if (cfg.pattern === 'boustro') stepBoustro(DT);
        else {
          if (stepWaypoints(DT)) brain.zDone = true;
        }

        clean();
        const blockedNow = frontBlocked(cfg.look).blocked;
        if (blockedNow && !sim.wasBlocked && (cfg.avoidEff === 'avoid-bump' || cfg.avoidEff === 'blind')) sim.collisions++;
        sim.wasBlocked = blockedNow;

        if (sim.fell) { finish('fall'); break; }
        sim.battery -= cfg.power * DT / 3600;
        if (sim.battery <= 0) { sim.battery = 0; finish('battery'); break; }

        const cov = sim.cleaned / sim.total;
        const idle = sim.t - sim.lastProgress;
        const zoneSettled = cfg.pattern !== 'zones' || brain.zDone;
        if (sim.cleaned >= sim.total) startReturn('done');
        else if (cfg.pattern === 'zones' && brain.zDone && idle > 6) startReturn(cov >= level.goal ? 'done' : 'plateau');
        else if (idle > 15 && cov >= level.goal && zoneSettled) startReturn('done');
        else if (idle > 45 && zoneSettled) startReturn('plateau');
        else if (sim.battery < cfg.batteryWh * 0.2) startReturn('low');
      } else if (sim.mode === 'return') {
        if (cfg.dockMode !== 'manual') stepReturn(DT);
        sim.battery -= cfg.power * DT / 3600;
        if (sim.battery <= 0) { sim.battery = 0; finish('battery'); }
      }
      sim.t += DT;
      if (sim.t >= nextSample) {
        nextSample += SAMPLE_DT;
        sim.trace.push({
          t: Math.round(sim.t * 100) / 100,
          x: Math.round(sim.x * 1000) / 1000,
          y: Math.round(sim.y * 1000) / 1000,
          cleaned: sim.cleaned,
          battery: Math.round(sim.battery / cfg.batteryWh * 1000) / 10,
          collisions: sim.collisions
        });
      }
      if (sim.mode === 'done') break;
    }
    if (!finished) finish('timeout');
    if (!sim.trace.length || sim.trace[sim.trace.length - 1].t < sim.t) {
      sim.trace.push({
        t: Math.round(sim.t * 100) / 100, x: Math.round(sim.x * 1000) / 1000, y: Math.round(sim.y * 1000) / 1000,
        cleaned: sim.cleaned, battery: Math.round(sim.battery / cfg.batteryWh * 1000) / 10, collisions: sim.collisions
      });
    }

    const coverage = Math.min(1, sim.cleaned / sim.total + (cfg.cornerBonus || 0));   // 方形 / 长方形机身：贴边好，四角覆盖加成
    const dirtyLeft = [];
    for (let i = 0; i < dirt.length; i++) if (dirt[i]) dirtyLeft.push(i);
    const success = sim.reason === 'docked' && coverage >= level.goal - 1e-9;
    return {
      success: success,
      reason: sim.reason,
      coverage: Math.round(coverage * 1000) / 10,
      time: Math.round(sim.t),
      collisions: sim.collisions,
      batteryLeft: Math.round(sim.battery * 10) / 10,
      batteryPct: Math.round(sim.battery / cfg.batteryWh * 100),
      docked: sim.docked,
      fell: sim.fell,
      cfg: cfg,
      W: W, H: H, CS: CS,
      map: rows,
      dock: dock,
      trace: sim.trace,
      events: sim.events,
      cleanT: cleanT,
      dirtyLeft: dirtyLeft,
      zones: gr ? {
        method: gr.method,
        labels: gr.labels,
        list: gr.zones.map(function (z) { return { id: z.id, area: Math.round(z.area * 100) / 100, cells: z.cells, cx: z.cx, cy: z.cy }; })
      } : null
    };
  }

  const api = { runSimulation: runSimulation, buildConfig: buildConfig, partitionZones: partitionZones, CS: CS };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else global.RLSim = api;
})(typeof window !== 'undefined' ? window : globalThis);