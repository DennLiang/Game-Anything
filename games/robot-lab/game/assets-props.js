/* 道具 GLB 清单（R8：接入「卧室 20 件套」；来源 room_scene：Gemini 成品场景 → 拆件 → Blender CLI 逐件建模）
 * RL_PROPS：scene3d.js 3D 空间回放的槽位 kind → GLB 路径（床 / 沙发 / 大茶几 / 小茶几 / 矮柜 / 椅子）
 * RL_ROOM20：游戏内「3D 卧室样板间」浮层（roomview.js）用的 20 件套清单（含房间壳尺寸，单位 m）
 * 仅 HTTP 预览下可加载 GLB；file:// 时 3D 回放退回程序化占位体、样板间会提示需 HTTP 预览。 */
window.RL_PROPS = {
  bed: 'assets/room20/01_bed.glb',
  sofa: 'assets/room20/04_sofa.glb',
  table: 'assets/room20/05_coffee_table_big.glb',
  table_small: 'assets/room20/06_coffee_table_small.glb',
  sideboard: 'assets/room20/09_sideboard.glb',
  chair: 'assets/room20/07_chair.glb'
};

window.RL_ROOM20 = {
  version: 1,
  dir: 'assets/room20/',
  room: { W: 5.4, D: 4.2, WH: 1.75 },
  files: [
    '01_bed', '02_nightstand', '03_table_lamp', '04_sofa', '05_coffee_table_big', '06_coffee_table_small',
    '07_chair', '08_ottoman', '09_sideboard', '10_bookshelf', '11_floor_lamp', '12_window',
    '13_art_landscape', '14_art_botanical', '15_plant', '16_photo_frame', '17_rug', '18_dock_robot',
    '19_cable_slipper', '20_door_mat'
  ],
  /* 摆放表：[key, x, y(底面), z, 绕 Y 旋转°]，坐标系同 room_scene（x∈[0,5.4] 沿右后墙，z∈[0,4.2] 沿左后墙） */
  placements: [
    ['01_bed', 1.15, 0, 2.52, -90],
    ['02_nightstand', 0.32, 0, 3.64, 90],
    ['03_table_lamp', 0.33, 0.52, 3.62, 0],
    ['04_sofa', 2.46, 0, 0.52, 180],
    ['05_coffee_table_big', 2.02, 0, 1.62, 0],
    ['06_coffee_table_small', 3.18, 0, 2.28, 0],
    ['07_chair', 3.66, 0, 1.02, 90],
    ['07_chair', 2.62, 0, 2.48, 0],
    ['08_ottoman', 2.30, 0.012, 3.22, 0],
    ['09_sideboard', 4.36, 0, 0.31, 0],
    ['10_bookshelf', 0.78, 0, 0.21, 0],
    ['11_floor_lamp', 0.34, 0, 0.46, 0],
    ['12_window', 0.03, 0.44, 0.95, -90],
    ['13_art_landscape', 0.04, 1.26, 2.50, 90],
    ['14_art_botanical', 2.46, 1.30, 0.04, 0],
    ['15_plant', 4.14, 0.80, 0.31, 0],
    ['16_photo_frame', 4.66, 0.80, 0.29, 17],
    ['17_rug', 2.22, 0, 3.36, 0],
    ['18_dock_robot', 0.31, 0, 0.98, 90],
    ['19_cable_slipper', 0.92, 0, 3.72, 0],
    ['20_door_mat', 0.78, 0, 4.60, 0]
  ]
};