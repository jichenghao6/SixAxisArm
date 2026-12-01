# SixAxisArm — 六轴桌面机械臂开源工程与控制栈

完整的全商业化七执行器（**J1–J6 + 平行夹爪**）六轴桌面机械臂开源工程：涵盖 **SolidWorks 2024 参数化装配与整机 STEP AP214 出口**、**MATLAB/Simscape 多体-接触-电气系统联合仿真**、**Stage B 物理安全运行包络（H8-I9 3D 有限元 / 2D 热图 / 27 工况参数扫频与硬件审计）**，以及不依赖 Simulink 的 **Stage C 通用 6-DOF 控制栈（双轨 URDF + 100% DLS IK/SOE 规划器 + 零依赖 C++17 / Python `500 Hz` 实时控制核与 `pytest` 回归套件）**。

---

## 核心验证指标（全链路已复验通过）

| 阶段 / 模块 | 核心实测结果与数据源 |
|---|---|
| **整机 STEP & 统一 BOM** | 原生整机装配导出 [SixAxisArm_AllDrives.STEP](cad/SixAxisArm_AllDrives.STEP)（STEP AP214，`6.49 MB`）；全套物料与硬件审计合订清单见 [BOM.md](BOM.md) / [BOM.csv](BOM.csv) |
| **J2-DriveSim（带级 GT3 仿真）** | `GT3Scenario` 放件 XY 误差 **`0.1315 mm`**、J2 电机峰值/RMS **`0.2335 / 0.1953 N·m`**（< `0.20 N·m` 连续热限） |
| **FullDriveSim（7 轴饱和建模）** | `Nominal` 放件误差 **`0.1968 mm`**，全七轴（J1–J6 + 夹爪）峰值力矩均低于手册饱和限，最小夹持力 **`6.98 N`** |
| **ElectricalSim（24 V DC 母线 + 编码器）** | `Nominal` 放件 XY 误差 **`0.1680 mm`**、最低母线 **`23.822 V`**、解码分数拍误差 **`4.55e-13`** |
| **SystemSim（8 工况电-机-接触全状态机）** | `Nominal` XY 误差 **`0.2134 mm`**；`120 g` 带载断电坠落 **`4.913 mm`** 持荷完好（无防护对照坠落 `103.20 mm`）；在线恢复预励磁 **`60.0 ms`** 接管下沉 **`0.00023 mm`** |
| **Phase 1 — B1（热裕度与双轨基线）** | Track A 折叠转运 `0.1738 N·m`（铜损 `-20.8%`）；Track B 换装 `MGL17-G10 (40:1)` J2 RMS 降至 **`0.0977 N·m`**，整机耦合热模型最高温升由 `59.9°C → 56.4°C`（总发热量降 **`10.0%`**） |
| **Phase 1 — B2（H8-I9 非协调元 3D FEA）** | `H8-I9` 悬臂梁挠度/应力误差 **`-2.02% / -14.07%`**；`ToolCarrier` **`17.24 MPa / 0.866 mm`**、`WristPitch` `92.41 MPa (SF=2.99)`、`GT3 MotorPlate` `14.9 MPa (SF=18.53)`、`120 g` 一阶频率 **`8.68 Hz`**、`10/13` 准则通过 |
| **Phase 1 — B3（27 工况安全包络 SOE）** | **`21/27`** 全过：`120 g` 断电 **`4.913 mm`**、`200 g` 断电 **`5.609 mm`**、涂脂失锁坠落 **`103.725 mm`**；划定 `80–200 g`、`22.8–25.2 V`、干摩擦自锁与双轨热半径 SOE |
| **Phase 2 — 硬件审计与保真度敏感性** | 识别 6 轴单/双出轴改型（`-S → -D`）、J3 抱闸降额至 `SWB-002`、GT3 `2×` 余量校验；完成 `Track B 40:1` 系统闭环与 **`15 mF` vs `47 mF`** / 慢续流二极管 / 齿隙回差蒙特卡洛（`P95 = 3.099 mm`） |
| **Phase 2 — C1（双轨 URDF 双引擎等价性）** | 输出 `SixAxisArm.urdf`（20:1）与 `SixAxisArm_TrackB_40to1.urdf`（40:1）；54 姿态 FK 误差 **`1.11e-16 m`**、重力 **`3.50e-12 N·m`**、RNE **`3.49e-12 N·m`** |
| **Phase 2 — C2（通用 DLS IK 与多工位闭环）** | 100 姿态暖/冷启动收敛均 **`100/100`**（`2.34 / 29.69 ms`）；`ElectricalSim` 全部 **`8/8`** 跨象限多工位任务全通过（XY 误差 `0.194–0.532 mm`，最低母线 `23.794–23.818 V`） |
| **Phase 2 — C3（C++17 / Python `500 Hz` 核与 SIL）** | 5/5 单元测试 + 2/2 闭环动力学 SIL（**`13,552` 拍** `0` 状态/抱闸错配）+ **`26,906` 拍**全工况回放 **`0` 差异**；C++ 单拍 **`0.25–0.38 µs`（P99 `0.50–0.90 µs`）** 远低于 `2000 µs` 预算 |

---

## 目录结构

```text
SixAxisArm/
├── BOM.csv / BOM.md                        # 全机 7 执行器、减速机、抱闸、编码器与传动统一物料清单（含硬件审计改型）
├── requirements.txt                        # Python 依赖（numpy, scipy, matplotlib, pytest）
├── LICENSE                                 # MIT 开源协议
├── README.md                               # 项目总览与快速复现指南
├── 六轴桌面机械臂技术报告.md               # 完整 18 章中文技术报告
├── cad/
│   └── SixAxisArm_AllDrives.STEP           # SolidWorks 导出的整机 STEP AP214 三维装配模型
├── sim/ & detail/                          # 早期基准仿真与网格模型
├── tests/
│   └── test_sixaxis_suite.py               # pytest 自动化校验与隐私/可移植性门禁测试
├── tools/
│   ├── Build-Cad.ps1 / Build-Detail.ps1    # 早期基线 SolidWorks CAD 构建脚本
│   ├── Resolve-SolidWorks.ps1              # 跨主机 SolidWorks 安装目录与模板自动发现
│   ├── Export-Step.ps1                     # 无 GUI 只读导出整机 STEP AP214 脚本
│   └── rebind_model_meshes.m               # Simulink File Solid 运行时跨平台 STL 重绑定工具
└── stages/
    ├── SixAxisArm-J2/                      # J2 肩关节早期传动设计 CAD
    ├── SixAxisArm-Integrated/              # J2 集成基线装配与载荷提取
    ├── SixAxisArm-J2-InputSupport/         # 输入轴双支撑轴承座 CAD
    ├── SixAxisArm-J2-DriveLayout/          # 带驱动电机/减速机封装与布线轮廓 CAD
    ├── SixAxisArm-J2-GT3/                  # Gates GT3 16T:64T 定型原生 SolidWorks 装配
    ├── SixAxisArm-J3J4J5-Drives/           # J3/J4/J5 商业驱动+24V抱闸+编码器原生装配
    ├── SixAxisArm-J1J6Grip-Drives/         # 全七轴商业化整机装配 SixAxisArm_AllDrives.SLDASM
    ├── SixAxisArm-J2-DriveSim/             # 阶段 1：J2 驱动与带限 Simscape 验证
    ├── SixAxisArm-FullDriveSim/            # 阶段 2：全七轴力矩饱和验证
    ├── SixAxisArm-ElectricalSim/           # 阶段 3：24 V 母线与编码器量化验证
    ├── SixAxisArm-SystemSim/               # 阶段 4：8 工况完整系统状态机与故障恢复
    ├── SixAxisArm-Robustness/              # Stage B：B1–B3 鲁棒性、硬件对齐审计与 Phase 2 保真度验证
    └── SixAxisArm-UniversalControl/        # Stage C：URDF、DLS IK/SOE 规划器与 C++17 / Python 500 Hz 控制核
```

---

## 快速复现与验证

### 1. 环境准备与全套自动化测试（无需 MATLAB / SolidWorks 即可秒级跑通）

```bash
pip install -r requirements.txt
pytest -v tests/test_sixaxis_suite.py
```

### 2. 编译并运行独立 C++17 `500 Hz` 闭环 SIL 校验（CMake 或 `g++`）

```bash
cd stages/SixAxisArm-UniversalControl

# 方式 A：CMake（推荐跨平台构建）
cmake -B build && cmake --build build --config Release
./build/sil_runner        # Windows MSVC/MinGW 按对应路径运行 ./build/Release/sil_runner.exe

# 方式 B：直接调用 g++
g++ -O3 -std=c++17 -Wall -Wextra -Icpp cpp/sil_runner.cpp -o cpp/sil_runner.exe
./cpp/sil_runner.exe

# Python 与 C++ 逐拍等价性全检（26,906 回放拍 + 13,552 闭环动力学拍）
python source/verify_and_plot_c3.py --verify
```

### 3. 运行 Simscape 仿真（MATLAB R2024b+ / R2025b）

克隆至任意路径后无需手动修改 `.slx` 模型中的绝对网格路径——所有 `sim/run_*.m` 在 `load_system` 后会自动调用 [rebind_model_meshes.m](tools/rebind_model_meshes.m) 完成 STL 路径重绑定：

```matlab
% 示例：运行 8 工况系统级 Simscape 验证
cd('stages/SixAxisArm-SystemSim/sim');
report = run_system_tests();
```

### 4. SolidWorks 2024 原生 CAD 构建与 STEP 重新导出（Windows + SolidWorks）

所有 `.ps1` 构建脚本均通过 [Resolve-SolidWorks.ps1](tools/Resolve-SolidWorks.ps1) 自动探测本机 SolidWorks 与模板路径（亦可通过 `-SolidWorksHome` 或 `$env:SOLIDWORKS_HOME` 显式指定）：

```powershell
# 只读校验全七轴最终装配与所有子装配
powershell -NoProfile -STA -ExecutionPolicy Bypass -File stages/SixAxisArm-J1J6Grip-Drives/source/Build-J16g.ps1 -Mode Verify

# 重新导出整机 STEP AP214 模型至 cad/SixAxisArm_AllDrives.STEP
powershell -NoProfile -STA -ExecutionPolicy Bypass -File tools/Export-Step.ps1
```

---

## 开源协议

本项目采用 [MIT License](LICENSE) 开源。作者：`jichenghao6`（`jichenghao6@users.noreply.github.com`）。
