let ws = null;
let latestState = null;
let draggingSlider = -1;
let draggingGripSlider = false;
let lastPlotReq = { mode: 'text', content: 'MK-VI' };
let configLoaded = false;
let activeTabIdx = 0;

// Bilingual i18n (EN / 中文) with auto browser detection & URL/localStorage override
const _urlLang = new URLSearchParams(location.search).get('lang');
let uiLang = (_urlLang === 'en' || _urlLang === 'zh')
  ? _urlLang
  : (localStorage.getItem('mk6_lang') || ((navigator.language || '').toLowerCase().startsWith('zh') ? 'zh' : 'en'));

const I18N = {
  zh: {
    pageTitle: 'MK-VI V3.4 · 机械臂控制台',
    simOpt: '虚拟仿真（免硬件）',
    refresh: '刷新', connect: '连接', reconnect: '重连', switchSim: '切回仿真', connecting: '连接中...',
    confirmDisconnectHw: '当前正在连接真机，确认切回虚拟仿真（并关闭真机串口）吗？',
    wsReconnecting: '⚠️ 与控制台后台断线，正在自动重连...',
    wsDisconnectedToast: '后台尚未连接，请稍候重连',
    hwQuickBar: '真机校准 · 先调正再点设为 0°',
    btnDiag: '诊断', btnDiagReg: '诊断寄存器', btnRepairAll: '一键修复',
    setZeroBtn: '设0°', thAct: '操作', testJogBtn: '测转',
    confirmZero: '确认将 ID {id} 当前物理位置永久设为新的 0° (#2048) 吗？（请确保舵盘已调到正十字/竖直位置）',
    toolGrip: '双指爪', toolPen: '写字头',
    estop: '急停 Space', torqueOn: '已上力', torqueOff: '已卸力 (手掰)',
    resetStraightBtn: '扳直重设', resetStraightBtnActive: '重设中...',
    resetWizardText: '🛠️ 重设中（已松劲）：请用手把机械臂本体 (J1~J6) 掰直，扶稳后点右侧锁定（ID 7 夹爪将自动跳过，无需掰开）',
    resetBurnChk: '同时写入舵机硬件 2048',
    resetConfirmBtn: '✅ 掰直了，设为默认 0° 并上力',
    resetCancelBtn: '取消',
    camHint: '直接拖末梢红绿蓝箭头移动 · 左键旋转视角 · 右键平移 · 滚轮缩放',
    camGizmo: '拖拽柄', camPersp: '透视', camTop: '俯视', camSide: '侧视', camLow: '仰视', camReset: '复位',
    dockTitle: '7 轴舵机实时状态', dockLegend: '角度 / 刻度(2048=0°) · 限位 · 负载 · 温度',
    dockHide: '收起 ▾', dockShow: '展开 ▴',
    tab0: '操控', tab1: '示教', tab2: '写字', tab3: '状态',
    presetsTitle: '常用姿态（1–5）', preReady: '待机', preGrab: '抓取', prePen: '写字', preFold: '折叠', preHome: '归零',
    modeCart: '位置移动', mode2D: '2D 平面', modeJoint: '单轴微调', stepHold: '按住连动',
    dirCamTitle: '方向移动（跟随当前视角）', dirWorldTitle: '三色方向移动（对应画面箭头）',
    btnCamDirOn: '视角方向', btnCamDirOff: '世界 XY',
    dirCamHint: '切换移动方向是否跟随当前 3D 镜头朝向',
    jogFwd: '前', jogLeft: '左', jogRight: '右', jogBack: '后', jogUp: '上升', jogDown: '下降',
    plan2DTitle: '2D 俯视平面 · Z 高度',
    zHigh: '高空 140', zHover: '悬停 45', zGrab: '抓取 14', zDesk: '贴桌 0',
    plan2DHint: '拖左图移 XY · 双击方块悬停 · 拖右条调高度',
    oriTitle: '爪子朝向', ori180: '垂直下抓', ori135: '斜抓 45°', ori90: '水平前伸',
    gripTitle: '夹爪开合（Z / X）', gripOpen: '张开', gripClose: '闭合', gripPenMounted: '写字头已装',
    gripCalBtn: '标定夹爪', gripCalDone: '完成标定',
    gripCalHint: 'ID 7 已单独卸力，大臂保持上力稳固；卡紧时点轻力退开，无需硬掰。',
    gripNudgeBack: '轻力退 -3°', gripNudgeFwd: '轻力进 +3°', gripCalSave: '✅ 保存安全行程',
    kbHint: '快捷键: W/S 上下 · A/D 左右 · E/Q 前后 · 方向键通用 · Shift 精调',
    jointCtrlTitle: '单轴关节控制', jointSafeTag: 'V3.4 安全限位',
    j0: 'J1 底座', j1: 'J2 大臂', j2: 'J3 肘部', j3: 'J4 小臂', j4: 'J5 手腕', j5: 'J6 旋腕', j6: 'J7 夹爪',
    ikFold: '输入精确坐标前往 (IK)', ikX: 'X 前伸', ikY: 'Y 左右', ikZ: 'Z 高度', ikP: '倾角 °', ikR: '旋转 °', ikGo: '前往',
    physTitle: '物理仿真沙盒', physOn: '物理: 开', physOff: '物理: 关', physHw: '真机模式', physReset: '重置',
    blkWood: '木块 35g', blkAlu: '铝块 85g', blkSteel: '铁块 180g', deskResLabel: '桌面接触阻力',
    teachTitle: '示教录制', teachDesc: '点击顶部【已上力→卸力】后手动摆好姿态记录点位，切回上力即可平滑回放。',
    teachDwell: '停留 (s)', teachSpeed: '速度', teachLabel: '点位名称', teachOpt: '可选',
    teachRec: '记录当前点位', teachPlay: '回放', stopBtn: '停止', teachClear: '清空', teachLoop: '循环',
    savedWp: '已录点位', delBtn: '删', noWp: '暂无点位',
    plotTitle: '同轴写字与图形（写完持久保留，点清笔迹擦除）', plotPh: '输入英文字母 / 数字', plotPrev: '预览',
    shpStar: '五角星', shpCircle: '圆形', shpSquare: '方形', shpHeart: '爱心', shpSpiral: '螺旋',
    plotCX: '中心 X', plotCY: '中心 Y', plotPZ: '纸面 Z', plotLift: '抬笔高度', plotH: '字高', plotR: '图形半径',
    plotRun: '开始书写', plotClearInk: '清笔迹',
    telTitle: '舵机实时状态', thState: '状态', thAng: '角度', thTemp: '温度', thLoad: '负载', thVolt: '供电',
    online: '在线', offline: '离线',
    calTitle: '参数与标定', calPen: '笔尖伸出', calPZ: '纸面 Z', calTq: '扭矩上限',
    calGripTq: '夹爪扭矩(ID7)', calGripForceLoad: '夹爪力停(%)',
    calHwSafe: '真机新手慢速保护（≤45°/s，首次通电建议开启）',
    calNorm: '正向 +1', calInv: '反向 -1', calSave: '保存标定配置', cfgSaved: '配置已保存',
    mapBase: '底座', mapFwd: '前 +X', mapLeft: '左 +Y', mapRight: '右 -Y', railDesk: '桌面 0',
    cadLoading: '加载 3D 实体模型...',
    ps5PanelTitle: '🎮 PS5 DualSense 手柄适配与设置',
    ps5Guide: '蓝牙配对：同时按住 PS + Create 约 3 秒至灯条快闪，在 Mac 蓝牙中连接 DualSense（或直插 USB-C），连上后按任意键激活。',
    ps5LayoutLabel: '布局', ps5LayoutPlanar: '桌面 XY', ps5LayoutVert: '上下左右',
    ps5DzLabel: '死区', ps5ExpoLabel: '微调柔顺曲线', ps5RumbleLabel: '力反馈震动',
    ps5InvFwd: '反转前后', ps5InvZ: '反转上下',
    ps5TestRumble: '测震动', ps5ZeroStick: '校准中位',
    ps5MapLStick: '前后/左右', ps5MapRStick: '升降 · 旋腕 J6',
    ps5MapTrig: '夹爪张开/闭合', ps5MapL1: '按住 0.3× 精调',
    ps5MapR1: '按住转 3D 视角', ps5MapDpad: '↑↓俯仰 ←→速度',
    ps5MapCircle: '急停卸力', ps5MapCross: '录制示教点',
    ps5MapTri: '待机姿态', ps5MapSq: '切爪子朝向',
    ps5MapOpt: '卸力时恢复上力', ps5MapCreate: '固定/跟随视角',
  },
  en: {
    pageTitle: 'MK-VI V3.4 · 3D Robot Arm Digital Twin Console',
    simOpt: 'Virtual Sim (No HW)',
    refresh: 'Refresh', connect: 'Connect', reconnect: 'Reconnect', switchSim: 'Switch Sim', connecting: 'Connecting...',
    confirmDisconnectHw: 'Hardware is currently connected. Disconnect and switch back to Virtual Sim?',
    wsReconnecting: '⚠️ Disconnected from backend, reconnecting...',
    wsDisconnectedToast: 'Backend disconnected, please wait...',
    hwQuickBar: 'HW Calibration · Align then Set 0°',
    btnDiag: 'Diag', btnDiagReg: 'Diagnose', btnRepairAll: 'Repair All',
    setZeroBtn: '0°', thAct: 'Action', testJogBtn: 'Test',
    confirmZero: 'Permanently set ID {id} current physical angle as center 0° (#2048)?',
    toolGrip: 'Gripper', toolPen: 'Pen',
    estop: 'E-STOP Space', torqueOn: 'Torque ON', torqueOff: 'Limp (Drag)',
    resetStraightBtn: 'Reset 0°', resetStraightBtnActive: 'Resetting...',
    resetWizardText: '🛠️ Reset Mode (Torque OFF): Straighten arm body (J1–J6) by hand, then lock as 0° (ID 7 gripper skipped)',
    resetBurnChk: 'Also burn servo EEPROM 2048',
    resetConfirmBtn: '✅ Straight! Set 0° & Lock',
    resetCancelBtn: 'Cancel',
    camHint: 'Drag RGB tip arrows · Left-drag orbit · Right-drag pan · Scroll zoom',
    camGizmo: 'Gizmo', camPersp: 'Persp', camTop: 'Top', camSide: 'Side', camLow: 'Low', camReset: 'Reset',
    dockTitle: '7-Axis Live Servo Telemetry', dockLegend: 'Angle / Ticks (2048=0°) · Limits · Load · Temp',
    dockHide: 'Hide ▾', dockShow: 'Show ▴',
    tab0: 'Control', tab1: 'Teach', tab2: 'Plotter', tab3: 'Status',
    presetsTitle: 'Presets (1–5)', preReady: 'Ready', preGrab: 'Grab', prePen: 'Pen', preFold: 'Fold', preHome: 'Home',
    modeCart: 'Cartesian', mode2D: '2D Plane', modeJoint: 'Joints', stepHold: 'Hold',
    dirCamTitle: 'Move (Camera-Relative)', dirWorldTitle: 'Move (World Axes)',
    btnCamDirOn: 'Cam Dir', btnCamDirOff: 'World XY',
    dirCamHint: 'Toggle XY movement alignment with current 3D camera view',
    jogFwd: 'Fwd', jogLeft: 'Left', jogRight: 'Right', jogBack: 'Back', jogUp: 'Up', jogDown: 'Down',
    plan2DTitle: '2D Top-Down · Z Height',
    zHigh: 'High 140', zHover: 'Hover 45', zGrab: 'Grab 14', zDesk: 'Desk 0',
    plan2DHint: 'Drag XY · Dbl-click block · Drag Z',
    oriTitle: 'Tool Orientation', ori180: 'Top-Down', ori135: '45° Tilt', ori90: 'Horiz',
    gripTitle: 'Gripper (Z / X)', gripOpen: 'Open', gripClose: 'Close', gripPenMounted: 'Pen Mounted',
    gripCalBtn: 'Calibrate', gripCalDone: 'Done',
    gripCalHint: 'Only ID 7 is limp while J1–J6 stay locked. Use gentle nudge if stuck tight.',
    gripNudgeBack: 'Nudge -3°', gripNudgeFwd: 'Nudge +3°', gripCalSave: '✅ Save Safe Range',
    kbHint: 'Keys: W/S Up/Dn · A/D L/R · E/Q Fwd/Bk · Arrows · Shift fine',
    jointCtrlTitle: 'Single-Joint Control', jointSafeTag: 'V3.4 Safe Limits',
    j0: 'J1 Base', j1: 'J2 Shldr', j2: 'J3 Elbow', j3: 'J4 Forearm', j4: 'J5 Wrist', j5: 'J6 Roll', j6: 'J7 Grip',
    ikFold: 'Go to Exact Pose (IK)', ikX: 'X Reach', ikY: 'Y Lat', ikZ: 'Z Height', ikP: 'Pitch °', ikR: 'Roll °', ikGo: 'Go',
    physTitle: 'Physics Sandbox', physOn: 'Physics: ON', physOff: 'Physics: OFF', physHw: 'HW Mode', physReset: 'Reset',
    blkWood: 'Wood 35g', blkAlu: 'Alu 85g', blkSteel: 'Steel 180g', deskResLabel: 'Desk Contact Resistance',
    teachTitle: 'Teach & Replay', teachDesc: 'Switch Torque OFF above to pose manually, record waypoints, then re-enable Torque to replay.',
    teachDwell: 'Dwell (s)', teachSpeed: 'Speed', teachLabel: 'Label', teachOpt: 'Optional',
    teachRec: 'Record Pose', teachPlay: 'Play', stopBtn: 'Stop', teachClear: 'Clear', teachLoop: 'Loop',
    savedWp: 'Saved Waypoints', delBtn: 'Del', noWp: 'No waypoints yet',
    plotTitle: 'Coaxial Pen Plotter (persistent ink strokes)', plotPh: 'Enter letters / digits', plotPrev: 'Preview',
    shpStar: 'Star', shpCircle: 'Circle', shpSquare: 'Square', shpHeart: 'Heart', shpSpiral: 'Spiral',
    plotCX: 'Center X', plotCY: 'Center Y', plotPZ: 'Paper Z', plotLift: 'Pen Lift', plotH: 'Text H', plotR: 'Radius',
    plotRun: 'Start Writing', plotClearInk: 'Clear Ink',
    telTitle: 'Live Servo Status', thState: 'State', thAng: 'Angle', thTemp: 'Temp', thLoad: 'Load', thVolt: 'Volt',
    online: 'Online', offline: 'Offline',
    calTitle: 'Parameters & Calibration', calPen: 'Pen Tip', calPZ: 'Paper Z', calTq: 'Max Torque',
    calGripTq: 'Gripper TQ (ID7)', calGripForceLoad: 'Force Stop (%)',
    calHwSafe: 'Hardware safe speed limit (≤45°/s, recommended)',
    calNorm: 'Normal +1', calInv: 'Invert -1', calSave: 'Save Calibration', cfgSaved: 'Config saved',
    mapBase: 'Base', mapFwd: 'Fwd +X', mapLeft: 'L +Y', mapRight: 'R -Y', railDesk: 'Desk 0',
    cadLoading: 'Loading 3D CAD meshes...',
    ps5PanelTitle: '🎮 PS5 DualSense Controller & Setup',
    ps5Guide: 'Bluetooth: hold PS + Create for ~3s until lightbar flashes, pair DualSense in macOS Bluetooth (or plug USB-C), then press any button.',
    ps5LayoutLabel: 'Layout', ps5LayoutPlanar: 'Planar XY', ps5LayoutVert: 'Up/Dn/L/R',
    ps5DzLabel: 'Deadzone', ps5ExpoLabel: 'Fine Curve', ps5RumbleLabel: 'Haptics',
    ps5InvFwd: 'Inv Fwd', ps5InvZ: 'Inv Z',
    ps5TestRumble: 'Rumble', ps5ZeroStick: 'Zero Drift',
    ps5MapLStick: 'Fwd/Bk · L/R', ps5MapRStick: 'Height · J6 Roll',
    ps5MapTrig: 'Grip Open/Close', ps5MapL1: 'Hold 0.3× Fine',
    ps5MapR1: 'Hold Orbit Cam', ps5MapDpad: '↑↓Pitch ←→Speed',
    ps5MapCircle: 'E-STOP Limp', ps5MapCross: 'Record Pose',
    ps5MapTri: 'Ready Pose', ps5MapSq: 'Cycle Pitch',
    ps5MapOpt: 'Re-Enable Torque', ps5MapCreate: 'Fixed/Cam Dir',
  },
};

const SERVO_SHORT_NAMES_I18N = {
  zh: ['底座', '大臂', '肘部', '小臂', '手腕', '旋腕', '夹爪'],
  en: ['Base', 'Shldr', 'Elbow', 'Arm', 'Wrist', 'Roll', 'Grip'],
};
function tr(key) { return (I18N[uiLang] && I18N[uiLang][key]) || I18N.zh[key] || key; }
function trBlockLabel(lbl) {
  if (!lbl || uiLang !== 'en') return lbl || '';
  return lbl.replace('木块', 'Wood').replace('铝块', 'Alu').replace('铁块', 'Steel');
}
function trStatusMsg(msg) {
  if (!msg || uiLang !== 'en') return msg || '';
  if (msg.includes('虚拟仿真模式')) return 'Ready (Virtual Sim)';
  if (msg.includes('急停已触发')) return 'E-STOP Triggered';
  if (msg.includes('物理仿真已开启')) return 'Physics Sandbox ON';
  if (msg.includes('物理仿真已关闭')) return 'Physics Sandbox OFF';
  if (msg.startsWith('执行预设姿态:')) {
    const p = msg.replace('战斗待机', 'Ready').replace('桌面抓取', 'Grab').replace('写字待机', 'Pen Ready').replace('低耗折叠', 'Fold').replace('机械归零', 'Home');
    return 'Preset: ' + p.split(':').slice(1).join(':').trim();
  }
  if (msg.startsWith('IK 到位')) return msg.replace('IK 到位', 'IK Reached');
  if (msg.startsWith('末端朝向:')) return msg.replace('末端朝向:', 'Tool:').replace('倾角', 'Pitch').replace('旋转', 'Roll');
  if (msg.startsWith('真机已连接')) return msg.replace('真机已连接', 'HW Connected').replace('在线', 'Online').replace('颗', 'servos');
  if (msg.includes('切换工具:')) return msg.replace('切换工具:', 'Tool:').replace('夹爪', 'Gripper').replace('同轴写字头', 'Pen');
  if (msg.includes('已生成木块') || msg.includes('已生成铝块') || msg.includes('已生成铁块') || msg.includes('生成物理')) {
    return msg.replace('已生成', 'Spawned ').replace('木块', 'Wood').replace('铝块', 'Alu').replace('铁块', 'Steel');
  }
  if (msg.includes('重置物理场景')) return 'Physics Scene Reset';
  return msg;
}

// UI Control State
let ctrlMode = 'cart'; // 'cart' | 'plan2d' | 'joint'
let followCamDir = false;
let controlFacingDeg = 0;
let wasdLayout = 'planar'; // 'planar' (W=Fwd,S=Back,A=Left,D=Right,E=Up,Q=Down) | 'vertical'
let lastDynSig = '';
let lastDirCheckSig = '';
let plan2DDragging = false;
let zRailDragging = false;
let zRailTargetZ = null;
let zPressTimer = null;
let lastPlan2DSend = 0;
let plan2DHoverBlock = null;
let plan2DDragCmdXY = null;
let stepTier = 0;      // 0: cont, 1: small, 2: mid, 3: large
const STEP_CARTS = [0, 1.0, 5.0, 20.0];
const STEP_ANGLES = [0, 1.0, 5.0, 15.0];
let contSpeedIdx = 1;  // 0: 慢/Low, 1: 中/Med, 2: 快/High
const CONT_SPEEDS = [
  { label: { zh: '速度 慢', en: 'Low' }, pos: 28, rot: 26, grip: 32, joint: 24, srv: 420 },
  { label: { zh: '速度 中', en: 'Med' }, pos: 62, rot: 54, grip: 64, joint: 52, srv: 780 },
  { label: { zh: '速度 快', en: 'High' }, pos: 112, rot: 88, grip: 95, joint: 92, srv: 1150 },
];

// Studio Camera
let camYaw = 0.62, camPitch = 0.36, camDist = 590;
let camTarget = [72, 0, 128];
let dragMode = null, lastMX = 0, lastMY = 0;

// 3D Drag Gizmo
let gizmoEnabled = true;
let hoveredAxis = null;
let gizmoAxis = null;
let gizmoStartTip = [0, 0, 0];
let gizmoStartMX = 0, gizmoStartMY = 0;
let gizmoScreenDir = [1, 0];
let gizmoPxPerMm = 1.0;
let lastGizmoSend = 0;
let latestViewProj = null;
let latestTipWorld = [245.3, 0, 126.7];

// 60fps Visual Interpolation + Dirty Flags
let visAngles = [0, 15, 58, 0, 62, 0, -18];
const visBlocks = new Map();
let lastFrameMs = performance.now();
let dynLinesDirty = true;
let cachedPreviewSig = '';
let cachedInkSig = '';
let cachedPhysEnabled = true;
let lastPhysSig = '';
let lastAlertSig = '';
let lastRecSig = '';
let telRowsReady = false;

// Active Continuous Velocity Hold (Keyboard or Button)
const heldKeys = new Set();
let btnHoldSpec = null; // { kind: 'cart'|'joint', spec: ... }
let activeVelHeartTimer = null;

const armCanvas = document.getElementById('armCanvas');
const plotCanvas = document.getElementById('plotPreview');
const pctx = plotCanvas.getContext('2d');

const SERVO_DEFAULT_LIMITS = [[-140,140],[-75,80],[-92,100],[-150,150],[-92,100],[-150,150],[-95,5]];
let servoDockCollapsed = false;
let servoCardRefs = null;

