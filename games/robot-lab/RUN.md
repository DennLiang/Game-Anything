# 扫地机器人工程师 · Sweeper Engineer

在仓库根目录运行 `node harness/cli/ga.mjs serve games/robot-lab`（或在本目录运行 `npx ga serve .`），
打开终端显示的链接（当前预览：`http://127.0.0.1:26074/game/index.html`）。
**每次改完 `game/` 下的文件都要重启 serve**（serve 是启动时快照）。
也可以直接双击 `game/index.html`（`file://`）：功能完整，只有 3D 回放里的 GLB 道具会退回程序化占位体（浏览器禁止 `file://` 读 GLB）。

## 怎么玩（v5）

**十二关**：① 单间出租屋（入门）→ ② 客厅 + 地毯 + 门槛（进阶）→ ③ 复式客厅（楼梯 + 多房间，挑战）→
④ 环形走廊双房（窄门，进阶）→ ⑤ 三室大平层（地毯 + 门槛，进阶+）→ ⑥ 复式大宅（楼梯 + 双门 + 地毯，终极）→
⑦ 老宅双室（楼梯 + 门槛，**预算紧** ¥700，只够摄像头路线）→ ⑧ 地毯大平层（3 室 + 大地毯，**预算紧+** ¥1000）→
⑨ 五室全能宅（楼梯×2 + 门槛 + 地毯 + 窄门，**终极+** ¥1250）→
⑩ **床底迷城**（净高家具：12cm 床底 `u` + 10cm 沙发底 `U`，低矮机身才能钻，¥820）→
⑪ **阁楼高槛**（3cm 高门槛 `^`，只有履带过得了；长毛地毯 `c`，只有强力滚刷+边刷吸得动，¥1020）→
⑫ **线缆客厅**（线缆/拖鞋 `L`，只有带滚刷的清洁模块防缠绕；另有 2cm 门槛与地毯，¥900）。
每关分三步：

1. **硬件装配**：货架上先选**机身形态**（圆盘标准机 ¥0 Ø350×96 有雷达塔位 / 方形机 ¥60 贴边好、四角覆盖 +1.2% / 长方形 ¥90 覆盖 +1.5% 但转向最慢 / 超薄低矮机 ¥120 Ø330×75 无雷达塔位、越障 -1 档），
   再挑驱动轮组（两轮差速 / 四驱 / 麦克纳姆 / 履带，履带越障 3.5cm 过 `^`）、主控板（8 位 / 32 位 / Linux SoC）、
   电池（镍氢 / 锂电 / 大容量）、清洁模块（普通吸口 / 滚刷 / 强力滚刷+边刷——只有它吸长毛毯 `c`，滚刷系防缠绕 `L`），
   再从 10 种传感器里多选（碰撞、红外、悬崖、光电编码器、IMU、ToF、激光雷达、摄像头、灰尘、回充红外接收）。
   **带高度的玩法**：有朝向的传感器（红外/ToF/摄像头）和回充要选**安装层** L1 贴地 2cm / L2 低位 5cm / L3 高位 8cm / L4 塔顶 9.5cm（激光雷达只能 L4 雷达塔，低矮机没塔位装不了）；传感器卡片上有 `L2 ⇄` 小按钮可点着换层。
   右侧实时显示花费、总功率、续航和**整机有效高**（机身与最高传感器顶部取大者）；超过 12cm 变橙。
   右边 **3D 演示**（`game/robot3d.js` Canvas2D 伪 3D）按机身形态画出圆盘 / 方形 / 长方形 / 低矮机身与雷达塔（低矮机无塔），
   点「打开 3D 装配台」可**拖动带朝向的传感器绕机身转（吸附 45°）**、换安装层、旋转视角、滚轮缩放，
   并画出**高度标尺**与 10cm 床底 / 12cm 沙发底参考线，实时显示「整机有效高 X cm：✓/✗ 钻得进 Xcm 床底」。
2. **软件算法（树状图）**：五层，每层点「选择 ▾」展开 **① 类别 → ② 算法 → ③ 改进项** 三级树，逐层下钻：
   - ① 定位与建图：无定位 / 航位推算（编码器里程计、IMU 航位推算、轮速+IMU EKF）/ 2D 激光 SLAM（GMapping、Hector、Karto、Cartographer、LIO-SAM）/ 视觉 SLAM（ORB-SLAM3、VINS-Mono、RTAB-Map）。每个 SLAM 带论文年份、引用、GitHub 仓库和改进项（改进提议分布、重采样、多分辨率、SPA、分支定界回环、Ceres 位姿图、因子图回环…）。
     每个定位节点下方有「🎬 看这种 SLAM 怎么跑（动画讲解）」/「🎬 看这种定位怎么漂（动画讲解）」按钮。
   - ② 清扫路线：反应式（随机弹跳）/ 几何覆盖（螺旋、弓字形 + 贴墙沿边）/ 分区全局规划（BCD 牛耕式分解、形态学连通域、分水岭 + 最近邻分区顺序、加密扫距）。
   - ③ 导航与路径规划：不规划 / 图搜索（A*、Dijkstra、JPS）/ 局部规划（DWA、APF、RRT）。
   - ④ 避障与脱困：接触式（碰壁转向）/ 测距式（红外避障、ToF 测距、**激光雷达测距避障**）/ 视觉避障。
   - ⑤ 回充方式：人工抱回 / 沿墙搜索 / 信标导引 / 地图回充 / 地图+信标混合。
   没满足硬件要求的算法会灰掉并写明“需要：…”。
3. **试运行**：在真实户型的网格地图上回放机器人清扫（可跳过动画）。结束后看覆盖率、用时、碰撞、剩余电量、花费、分区数、诊断建议（会点名是 3cm 高门槛 / 长毛毯 / 线缆 / 钻不进净高家具哪一项卡住了）。
   结果页新增 **「🥽 3D 空间回放」**（`game/scene3d.js` + three.js）：把本关地图搬成立体房间——1.25m 剖切墙、家具、床/沙发的四角支脚与悬空净高、2cm 门槛/3cm 高槛、楼梯口、地毯/长毛毯、散落的线缆卷与拖鞋、充电座；
   机器人按 `result.trace` 回放：灰尘逐粒消失、第一次扫到的格子逐格亮成浅绿色；可拖动旋转、滚轮缩放、双击复位，底部有播放/暂停、进度条、0.5×–8× 速度、跟随、视角复位。
   HTTP 预览下用 GLTFLoader 载入 `game/assets/props/*.glb`（Blender 建模的床/沙发/茶几/椅子）替换占位体。
   **R8 起·卧室主题**：⑩ 床底迷城的地面换成拼板木地板贴图、墙体换成竖条纹壁纸+木盖条，GLB 改载入 `game/assets/room20/`（R7 的 Gemini 拆件 → Blender 建模 20 件套）里的 6 种：床 `01_bed`、沙发 `04_sofa`、大茶几 `05_coffee_table_big`、小茶几 `06_coffee_table_small`、三斗矮柜 `09_sideboard`、椅子 `07_chair`（按槽位 `T/U/u` 的尺寸映射，等比缩放）。

## 演示浮层（3 个）+ 3D 卧室样板间

- **🏠 3D 卧室样板间**（`game/roomview.js`，R8）：开场页点按钮打开全屏浮层——按 R7 成品场景原样摆回 **20 种 21 处** GLB（床、床头柜、台灯、沙发、大/小茶几、椅子×2、圆凳、三斗矮柜、书柜、落地灯、窗与窗帘、风景画、植物画、绿植、相框、点纹地毯、充电座+机器人、线缆+拖鞋、门外脚垫），房间壳是程序化拼板木地板 + 条纹壁纸 + 白踢脚线 + 木盖条 + 门槛 + 墙面插座，暖光台灯/落地灯点光；拖动旋转、滚轮缩放、双击/「↺ 视角」复位、自动环绕开关，顶部 chips 显示「已载入 20/20 件 | 摆放 21 处」。需 HTTP 预览（`file://` 会提示）。
- **🧩 看「分区清扫」怎么分区（三方法动画）**：BCD / 形态学连通域 / 分水岭，播放/暂停/重播/下一步/0.5–2× 速度/时间轴可拖；图例含新地形配色（2cm 门槛橙、3cm 高槛深橙、长毛毯粉、床底蓝、线缆绿）。
- **🎬 SLAM 动画讲解（12 种定位 / 建图算法）**：概览 → 4 步流程 → 前端/后端/回环 → 优缺点 → 硬件要求 → 论文/GitHub，改进项芯片同步改变动画与漂移数值。
- **📜 算法与论文发展史 1959→2022**：29 条里程碑，点「在游戏里试试 →」跳到树状图选中对应算法。

## 文件

- `game/data.js`：货物目录（含 `CATALOG.body` 机身 4 种、`LAYER_INFO` 安装层、`CLEARANCE` 净高、`effHeight()` / `fitsUnder()`）、五层树 `TREE` 与 `SOFTWARE`、**12 关** `LEVELS`、29 条 `HISTORY`、12 个 `SLAM_DOC`、`optionAvailable()`。
- `game/sim.js`：确定性清扫模拟器。`buildConfig`（朝向、避障退化链、`climbCm = wheel.climb + body.climbMod`、`canHighClimb`、`canLongCarpet`、`antiTangle`、`hEff`）、`partitionZones`（bcd/morph/water）、`runSimulation`；新地形：`^` 3cm 高槛（履带）、`c` 长毛毯（clean-power）、`L` 线缆/拖鞋（滚刷系，否则不可走且永远扫不到）、`u`/`U` 净高家具（`hEff+1cm ≤ 净高` 才可进，里面的灰只有自己钻进去才扫得到）、`dirtyLeft` 余灰。
- `game/robot3d.js`：Canvas2D 伪 3D 装配台（4 种机身/层高/高度标尺）。
- `game/slamdemo.js`：SLAM 动画讲解浮层。
- `game/scene3d.js`：three.js 3D 空间回放（`window.RLS3.open(level, result, build)`），含程序化占位体与 GLB 道具替换；R8 起 `level.id === 'bedroom'` 用卧室主题贴图（`rlPlankTexture` 木地板 / `rlWallpaperTexture` 条纹壁纸），`tryLoadProps` 按槽位 `kind` + `cells` 映射到 room20 的 6 种 GLB。
- `game/roomview.js`：R8 新增，3D 卧室样板间全屏浮层（`window.RLRoom = {open, close, active}`，`#rlr` / `#rlr-canvas` / `#rlr-loaded` / `#rlr-pos` / `#rlr-orbit` / `#rlr-close`，就绪标志 `window.__RLROOM_READY__`、信息 `window.__RLROOM_INFO__`）。
- `game/vendor/rl3d.lib.js`：three 0.188 + GLTFLoader 的 esbuild IIFE 包（`window.RL3DLIB`，约 789 KB）。重建（打包入口在跟踪仓库）：`cd Game-Anything; $env:NODE_PATH='node_modules'; node_modules\.bin\esbuild 'D:\ai projects\robot-lab-tracker\tools\build3d\entry.js' --bundle --format=iife --minify --outfile=games/robot-lab/game/vendor/rl3d.lib.js`。
- `game/assets-props.js` + `game/assets/props/*.glb` + `game/assets/room20/*.glb` + `game/assets/manifest.json`：道具 GLB 清单与资产台账（MIT + sha256，共 24 条）。`RL_PROPS` 指向 room20 的 6 个槽位模型（bed→01_bed、sofa→04_sofa、table→05_coffee_table_big、table_small→06_coffee_table_small、sideboard→09_sideboard、chair→07_chair）；`RL_ROOM20` 记 room20 目录、房间参数（5.4×4.2×1.75m）、20 个文件名与 **21 条摆放**（`[key, x, y, z, rotY°]`，椅子两把：`[3.66,0,1.02,90]` 与 `[2.62,0,2.48,0]`）；旧 `assets/props/*.glb`（4 件）保留在包里。
- `game/app.js`：界面与交互。
- 跟踪仓库 `D:\ai projects\robot-lab-tracker\tools\build3d\entry.js`：three 打包入口（开发工具放跟踪仓库，不进游戏提交包；`ga verify` 的 packageSafety 要求提交包内不放进程脚本）。
- 跟踪仓库 `D:\ai projects\robot-lab-tracker\tools\props_pipeline\`：P4 资产管线——`blender_props.py`（Blender CLI 后台批量建模导出 GLB）、`build_props.ps1`（一键重建 + `assets-props.js` + `game/assets/manifest.json`（MIT 许可 + sha256），UTF-8 BOM 供 Windows PowerShell 5.1）、`prompts/props_sheet_prompt.txt` + `prompts/split_spec.json`（vdesk+Gemini 效果图与拆件规格）、`README.md`。
  - 一键重建 GLB：`powershell -NoProfile -ExecutionPolicy Bypass -File 'D:\ai projects\robot-lab-tracker\tools\props_pipeline\build_props.ps1'`（Blender 5.2.2 LTS，路径 `C:\Program Files\Blender Foundation\Blender 5.2\blender.exe`；可用 `-GameDir` 改目标）。
- `design/knowledge.json`：K1–K15 知识点（K13 机身形态/高度层/净高家具、K14 3D 空间回放与 GLB 道具、K15 效果图→拆件→Blender→摆回的三维样板间还原）。
- `requirements.json`：R1–R21 需求（frozen；R20「现在试试接入游戏」、R21「完成后录制一段游戏清扫过程」）。
- `ga.json`：Game-Anything 清单（29 步 `play` 走完 ⑩ 床底迷城 参考解：超薄低矮机 + 摄像头 L2 + 滚刷 + 编码器 → RTAB-Map+词袋回环 → 分区 BCD+最近邻 → A* → 视觉避障 → 建图回充；`ga verify` 限制 `play.steps` ≤ 32，无法把 ⑩⑪⑫ 塞进同一串，旧 ① 路线与三关合并的 113 步路线原文归档在 tracker `tools/play/`，三关脚本回归用 `tools/play/e2e_r5_levels.cjs`）。

模拟器是确定性的（同一套配置 + 同一 seed 必得同一结果）。

## 三个新关参考解（node 矩阵实测）

| 关 | 机身 · 硬件 · 软件 | 花费 | 结果 |
|---|---|---|---|
| ⑩ 床底迷城 | 超薄低矮机 + 2WD + 32 位 MCU + 锂电 + 滚刷 + 摄像头(L2) + 编码器；RTAB-Map(回环) + BCD(最近邻) + A* + 视觉避障 + 地图回充 | ¥710 / ¥820 | 95.8% · 706s PASS |
| ⑪ 阁楼高槛 | 圆盘机 + 履带 + 32 位 MCU + 锂电 + 强力滚刷+边刷 + 激光雷达 + 编码器；Karto+SPA 或 GMapping++ + BCD + A* + 雷达测距避障 + 地图回充 | ¥970 / ¥1020 | 96.6% · 821s PASS |
| ⑫ 线缆客厅 | 圆盘机 + 4WD + 32 位 MCU + 锂电 + 滚刷 + 激光雷达 + 编码器；Karto+SPA + BCD + A* + 雷达避障 + 地图回充 | ¥850 / ¥900 | 93.2% · 712s PASS |

## 已知边界

- P4 的「vdesk + Gemini 效果图 → 拆件」步骤本轮未执行：本机没有监听 9226 的 Gemini CDP 会话，也没有 `gemini-web-image-gen` 技能目录；提示词与拆件规格已落盘，GLB 目前按同一配色/结构规格由 Blender 程序化建模，补出效果图后可对照微调 `blender_props.py` 重跑 `build_props.ps1`。
- 3D 回放里“格子何时算扫到”是按轨迹采样点 + 清洁半径近似重建，不是逐帧仿真状态。

# Sweeper Engineer

Run `node harness/cli/ga.mjs serve games/robot-lab` from the repository root (or `npx ga serve .` from this
folder) and open the printed URL (current preview `http://127.0.0.1:26074/game/index.html`); restart the server
after editing files under `game/`. Opening `game/index.html` directly also works — only GLB props fall back to
procedural placeholders on `file://`.

Twelve levels: studio → living room (carpet + threshold) → duplex (stairwell) → loop corridor → three-room flat →
triplex → oldflat (tight ¥700) → carpet (¥1000) → mansion (¥1250) → **bedroom** (12 cm bed `u` / 10 cm sofa `U`
clearances — only a low body gets under) → **attic** (3 cm high step `^` needs tracks; long-pile carpet `c`
needs the power brush) → **cables** (cables/slippers `L` need an anti-tangle roller; plus a 2 cm threshold and a
carpet). Hardware now starts with a **body shape** (disc / square / rectangular / low-profile) and every directional
sensor picks a **mount layer** (L1 2 cm, L2 5 cm, L3 8 cm, L4 tower 9.5 cm); the effective robot height decides
which low-clearance furniture it can enter and is drawn with a height ruler in the 3D rig bay. Software, the trial
run, the three overlays (zone partition, SLAM explainer, history timeline) and the result diagnosis (naming the
`^` / `c` / `L` / clearance bottleneck) work as before.

New: the result page opens a **3D replay** (`game/scene3d.js`, three.js r188 bundled as an IIFE in
`game/vendor/rl3d.lib.js`): the level map becomes a dollhouse room (cut walls, furniture, raised beds/sofas on
legs, thresholds, high steps, stairwells, carpets, cable coils & slippers, dock), the robot replays
`result.trace`, dust specks vanish and cleaned cells light up; drag to orbit, wheel to zoom, play/pause, scrub,
0.5–8× speed, follow and reset. Over HTTP the four Blender-modelled GLBs in `game/assets/props/` (bed, sofa, table,
chair; rebuilt by `robot-lab-tracker/tools/props_pipeline/build_props.ps1` and declared in `game/assets/manifest.json`) replace the placeholders via GLTFLoader.

Files: `game/data.js` (bodies, layers, clearance, 12 levels), `game/sim.js` (new terrain rules), `game/app.js`,
`game/robot3d.js`, `game/scene3d.js`, `game/slamdemo.js`, `game/assets-props.js`, `game/assets/props/*.glb`,
`game/vendor/rl3d.lib.js`, `game/assets/manifest.json`, `design/knowledge.json` (K1–K14),
`requirements.json`, `ga.json`.