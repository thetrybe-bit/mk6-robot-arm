[English](README.md) | [简体中文](README_CN.md)

# Project MK-VI (V3.5) — 开源桌面级六轴机械臂

[![CI](https://github.com/thetrybe-bit/mk6-robot-arm/actions/workflows/ci.yml/badge.svg)](https://github.com/thetrybe-bit/mk6-robot-arm/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/thetrybe-bit/mk6-robot-arm?include_prereleases&label=CAD%20%26%20SW)](https://github.com/thetrybe-bit/mk6-robot-arm/releases)
[![Live Docs](https://img.shields.io/badge/Docs-GitHub%20Pages-38bdf8)](https://thetrybe-bit.github.io/mk6-robot-arm/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-3776ab)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-MIT%20%2F%20CC%20BY--SA%204.0-orange)](LICENSE)

**一套总成本约 ¥720–¥850（~$100–$120）的开源 6 轴 + 夹爪桌面机械臂：基于纯 Python 参数化 Code-CAD（`manifold3d`）生成并自动验证零干涉，搭载 7 颗飞特 ST-3215-C018 总线舵机，自带免硬件即可运行的 WebGL2 3D 数字孪生控制台与刚体物理沙盒。**

<p align="center">
  <img src="assets/hero-render.png" alt="Project MK-VI V3.4 纯粹黑武士六轴机械臂 CAD 渲染图" width="100%">
</p>

<p align="center">
  <a href="https://thetrybe-bit.github.io/mk6-robot-arm/#film">
    <img src="assets/film-poster.png" alt="Project MK-VI V3.4 — 45 秒宣传动画（点击在线观看完整有声版）" width="100%">
  </a>
  <br><sub><em>▶ <a href="https://thetrybe-bit.github.io/mk6-robot-arm/#film">点击在浏览器直接观看 45 秒高清有声宣传片</a> &nbsp;·&nbsp; <a href="https://github.com/thetrybe-bit/mk6-robot-arm/releases/download/v3.3.0/MK6_Film.mp4">下载 1080p 原片 (36 MB)</a></em></sub>
</p>

<p align="center">
  <img src="assets/grasp-demo.gif" alt="MK-VI V3.4 数字孪生抓取堆叠与目标投递演示" width="100%">
  <br><sub><em>WebGL2 数字孪生 + 刚体物理沙盒实录：真实 STL 机械臂抓取铝块 (85g) 叠放至木块 (35g) 上方，并抓取铁块 (180g) 精准投递至目标圆环。</em></sub>
</p>

> [!NOTE]
> **项目当前进度（`V3.5`）：** **袖珍版双对称齿轮齿条横移平夹机械爪已正式设为默认末端！** 在 Code-CAD、WebGL2 控制台以及新增的 **MuJoCo 4.2.0 + Studio 物理沙盒**（[`simulation/mujoco/`](simulation/mujoco/)）中全面替代旧版侧翻单铰链夹爪：总宽仅 **`58 mm`**、指尖高 **`115 mm`**、有效平行开距 **`0.4–50.4 mm`**、`Ø27 mm` `Z=16` 中心渐开线齿轮 + `Ø22.6 mm` 镂空视窗，零螺母零轴承，直接兼容现有 V3.4 `05B` 燕尾快换座！并内置 **`22%` 夹爪限扭、50Hz 力反馈软停离合与两点校准向导**。

---

## 核心亮点

- **纯代码参数化 CAD + 自动化零干涉核验：** [`cad/generate_mk6_cad.py`](cad/generate_mk6_cad.py) 一键生成全部 **18 件水密可打印 STL**（含全新 7 件 **V3.5 袖珍齿轮平夹爪**、后窗挡板 `01C_Rear_IO_Bezel.stl` 与可选手腕摄像头机甲舱 `08_Wrist_Camera_Pod.stl`）及 **17 件 MuJoCo 装配坐标系网格**，全项 `0.0000 mm³` 零干涉（含旋转中的 4 颗齿轮 M3 螺丝头与 `5264-3P` 粗线弯折包络）。
- **MuJoCo 4.2.0 & Studio 物理仿真沙盒（`simulation/mujoco/`）：** 真实 `<equality><joint>` 齿轮齿条耦合（误差 `<0.01 mm`）、支持抓木块后 `J6` 空中转 90° 放下演示，以及可调 **ST-3215 真实度模拟器**（50Hz 总线延迟/丢包、12-bit 量化、齿轮背隙、死区微颤、静动摩擦与 12V 压降）。详见 [`simulation/mujoco/README.md`](simulation/mujoco/README.md)。
- **零硬件可玩的 WebGL2 数字孪生 + 物理沙盒：** 无需购买任何舵机，克隆仓库即可直接在浏览器加载真实 STL 网格、在带实体桌面物理阻挡与库仑摩擦阻力的三维工作台上操控、体验 6 轴解析+数值逆解、在纯 NumPy 3D 刚体物理引擎中抓取/堆叠木块与铁块、支持视角跟随移动与 `2D 平面` 俯视雷达+Z轴高度/压桌条、常驻 7 轴舵机实时遥测栏、PS5 DualSense 手柄按压震动遥控、示教录放与单线矢量自动写字。
- **真机控制 OS 与硬件安全诊断（`v3.3.1`）：** 支持自动识别当前在线舵机链路并按加权 DLS 雅可比实时分配运动（部分串联或接近限位时自动让渡负载）、固定默认朝向 + 平面 `W/S/A/D` + `E/Q` 控制、单轴缓慢 `+6°` 安全测向与零跳变方向反转、两步防呆「扳直重设」归零向导，以及 ST-3215 堵转/温度校验与硬件中位（`2048`）EEPROM 校准。
- **高性价比免螺母结构设计（约 ¥720–¥850）：** 全机统一采用 7 颗 **飞特 ST-3215-C018**（12V 30 kg·cm 双轴总线舵机）+ 1 块 **微雪 Bus Servo Adapter (A)**，全机仅用 **`M2×6` 和 `M3×6` 两种螺丝**，底座内置 1.18 kg 钢珠配重仓，末端标配 60° **燕尾快拆**（双指机械爪 / 同轴弹簧写字头）。
- **防撞 ID 校准向导：** [`calibrate_servos.py`](software/calibration/calibrate_servos.py) 内置总线多舵机防撞拦截（防止一次改乱所有 ID）、`2048` 归零与扭矩限幅设置，并提供 `--sim` 离线演练模式。

---

## 在线交互式文档（GitHub Pages）

无需下载，直接在浏览器中交互查看结构与拼装流程：

- **[文档总入口](https://thetrybe-bit.github.io/mk6-robot-arm/)**
- **[3D X-Ray 透视与爆炸拆解检查器](https://thetrybe-bit.github.io/mk6-robot-arm/xray-inspector.html)** —— 一键透视外壳、查看 76 颗螺丝点位、串联走线路径与爆炸运动学
- **[交互式模块化拼装全指南（含进度打卡）](https://thetrybe-bit.github.io/mk6-robot-arm/assembly-guide.html)** —— 含 5 条防死锁铁律、自攻/过孔说明与分步检查清单

<p align="center">
  <img src="assets/console-preview.png" alt="MK-VI V3.4 WebGL2 数字孪生控制台" width="49%">
  <img src="assets/xray-inspector.png" alt="MK-VI V3.4 3D X-Ray 结构核验图解" width="49%">
</p>

---

## 快速开始（零硬件即可体验）

环境要求：**Python 3.10+** 及支持 WebGL2 的现代浏览器。

```bash
git clone https://github.com/thetrybe-bit/mk6-robot-arm.git
cd mk6-robot-arm
pip install -r software/requirements.txt

# 启动 3D 数字孪生控制台（自动检测 8765..8785 空闲端口并打开浏览器）
python3 software/console/launch.py
```

### 离线校准演练与单元测试

```bash
# 无需硬件，使用 --sim 模式演练舵机设 ID 与归零流程
python3 software/calibration/calibrate_servos.py --sim

# 运行校准脚本自动化自检
python3 software/calibration/calibrate_servos.py --self-test

# 运行运动学、STS3215 协议、写字轨迹与物理引擎单元测试
python3 -m unittest discover -s software/console/tests -v
```

### 从源码重新生成 STL（可选）

```bash
pip install -r cad/requirements-cad.txt
python3 cad/generate_mk6_cad.py
```

---

## V3.4 CAD 核验数据摘要

已对照官方 `ST3215.dxf` / `ST3215.step` 双凸台包络尺寸（总高 `35.00 mm`）及实体一号机实装反馈完成全项校验：

| 核验项目 | 实测结果 | 说明 |
| :--- | :---: | :--- |
| **10 姿态多轴干涉校验** | `0.0000 mm³` | 待机、垂直零位、深探偏转、极限反折及 J1/J3/J5 限位全零干涉 |
| **7 舵机 0–65 mm 滑入扫掠** | `0.0000 mm³` | 底装关节（`ID_1/4/6`）已连同 **5264-3P 插头弯折包络**一起扫掠验证 |
| **3D 插头与粗总线弯折包络** | `0.0000 mm³` | 7 颗舵机尾部 `14.5 mm` 5264-3P 插头+弯折包络在 10 姿态全零干涉 |
| **手腕摄像头舱 360° `J6` 旋腕核验** | `0.0000 mm³` | `08_Wrist_Camera_Pod.stl` + IMX415/AR0234 模组包络在 22 组 `J6`/`J7` 极限扫掠全零干涉 |
| **螺丝沉头避让与最坏咬合** | `0.0000 mm³` | 32× `M2×6`（已修正 `-29.00 mm`）+ 44× `M3×6`（副盘最坏咬合 `49.60 mm³`）+ 2× 摄像头舱 `M3×6`（`53.00 mm³`） |
| **水密单连通流形导出** | `18 / 18 PASS` | 底座/后窗挡板/笔头 4 件（`cad/stl/asa/`）+ 机械臂/V3.5 齿轮平夹爪/摄像头舱 14 件（`cad/stl/cf/`） |
| **底座钢珠配重容积** | `244.3 cm³`（约 `1.18 kg`） | 3 格独立扇形仓 + 下调顶板为 `7.0 mm` 深 `R=29 mm` 环槽留足 2.4 mm 隔层 |
| **最长总线走线跨度** | `139.2 mm / 200 mm` | 最长段 `ID_2 → ID_3`（含 +28 mm 弯曲余量）完全兼容原装 20cm 线 |

---

## 硬件采购、打印与拼装文档

- **[物料清单（BOM）](docs/BOM.md)** —— 完整电子件、螺丝（`32× M2×6`、`44× M3×6`）、配重钢珠与耗材清单
- **[3D 打印指南](docs/PRINTING.md)** —— 11 件外包尺寸、切片参数、材料耐热提示（PLA 55°C 蠕变提醒）与摆放方向
- **[中文拼装全指南（纯文字版）](docs/ASSEMBLY_CN.md)** · **[English Assembly Guide](docs/ASSEMBLY.md)** —— 模块化预装顺序、副盘 4+2 螺丝原则与通电体检步骤

打包好的全套 STL 打印包也可以直接在 **[Releases 页面](https://github.com/thetrybe-bit/mk6-robot-arm/releases)** 下载。

---

## 仓库目录结构

```text
mk6-robot-arm/
├── .github/                  # GitHub Actions CI 与 Issue 模板
├── assets/                   # 高清渲染头图、控制台与 X-Ray 截图
├── cad/
│   ├── generate_mk6_cad.py   # manifold3d 参数化建模与干涉校验脚本
│   ├── mk6_fit_verification.json
│   ├── requirements-cad.txt
│   └── stl/                  # 13 件可打印 STL（asa/ + cf/）与整机预览 preview/
├── docs/                     # GitHub Pages 静态站、X-Ray 检查器、BOM/打印/拼装文档
└── software/
    ├── requirements.txt      # FastAPI, Uvicorn, WebSockets, NumPy, SciPy, PySerial
    ├── calibration/          # 飞特 ST-3215 设 ID 与归零向导
    └── console/              # WebGL2 数字孪生控制台、IK、物理沙盒、PS5 遥操与单测
```

---

## 后续路线图（Roadmap）

- [x] V3.3 官方 ST-3215 双凸台 CAD 修正、10 姿态 + 7 舵机滑入零干涉验证
- [x] WebGL2 真实 STL 数字孪生控制台、NumPy 刚体物理沙盒与 PS5 手柄遥操
- [x] 真机动态活跃链雅可比 WASD、安全 `+6°` 测向、两步扳直重设与 ST-3215 硬件诊断（`v3.3.1`）
- [x] V3.4 实体首装三大硬伤修正：`-29.00 mm` 顶面 M2 孔位、Ø20.4 mm 双耳内凸定位台 + 副盘最坏偏置核验、`≥15 mm` 5264-3P 插头与粗线理线舱（`v3.4`）
- [x] V3.5 袖珍齿轮齿条横移平夹爪（`58 × 115 mm`、`0.4–50.4 mm` 行程）全面设为默认 + MuJoCo 4.2.0 Studio 物理沙盒（`simulation/mujoco/`）与 ST-3215 真实度模拟器（`v3.5`）
- [ ] 真机实拍动作演示、实测负载基准与摄像头视觉扩展模块（俯拍/腕部相机下国际象棋、物体识别分类与视觉引导写字）
- [ ] 多轴时间同步 S 曲线加减速插补 + `SYNC READ (0x82)` 独立高频串口控制线程
- [ ] 支持 Hugging Face LeRobot 数据集录制

---

## 开源协议

本项目采用双协议开源：
- **软件代码与 Code-CAD 脚本**（`software/`、`cad/*.py`）：**[MIT License](LICENSE-CODE)**
- **3D 打印模型与工程文档**（`cad/stl/`、`docs/`、`assets/`）：**[CC BY-SA 4.0](LICENSE-HARDWARE)**

详情见根目录 [`LICENSE`](LICENSE)。
