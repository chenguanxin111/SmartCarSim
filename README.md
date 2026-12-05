# SmartCarSim (3D)

基于实车标定参数的 **C++17 + OpenCV + Python 跨平台双进程 3D 视觉巡线考核仿真平台**（支持 Windows & Ubuntu，用于智能车视觉巡线与自主决策招新考核及课程大作业）。

---

## 1. 平台架构与设计原则

平台采用**仿真端与控制端物理分离**的双进程实时异步架构（基于本机 TCP `127.0.0.1` 二进制消息帧传输，默认端口 `9000`）：

- **仿真平台端 `SmartCarSimServer`**：
  - 负责 3D 封闭场地渲染、车载前向相机畸变与真实视觉退化模拟、刚体碰撞物理、带轻微打滑/漂移的相对里程计积分、实时裁判打分与精简考核 UI。
  - 按实时异步节拍运行：每帧只保留最新图像，若控制端计算过慢会导致与实车一致的控制滞后；控制指令超过 `cmd_timeout_s` 未更新会自动触发速度超时归零保护。
- **用户控制端（C++ / Python 任选）**：
  - **C++ 控制端**：编译生成 `UserController_map1`、`UserController_map2`、`UserController_map3` 三个独立可执行文件，分别自动收录 `user_code/cpp/map1/`、`map2/`、`map3/` 目录下的全部源码与头文件（主控类名固定为 `ctrl::MyController`）。
  - **Python 控制端**：通过 `user_code/python/run.py --map {1,2,3}` 启动，基于仅依赖 Python 标准库 + NumPy（可选）的 `sdk/python/mini_ros.py`，加载对应 `user_code/python/map1/`、`map2/`、`map3/` 目录下的 `MyController` 类，无 ROS 及 `opencv-python` 强依赖（如需在 Python 中做图像处理，可自行安装 `opencv-python`）。

---

## 2. 仓库目录结构与开发权限约定

```text
SmartCarSim/
├── sim_config.json              # [只读] 车体尺寸、相机内外参/畸变、运动学与赛道基础配置
├── platform_manifest.json       # [只读] 核心平台文件 SHA-256 完整性校验清单
├── CMakeLists.txt               # [只读] 跨平台构建脚本（自动收录 user_code/cpp/map1..3）
├── include/                     # [只读] 平台头文件（物理/赛道/渲染/裁判/网络/校验）
├── src/                         # [只读] 平台实现（server_main, client_main, sim, eval, ui, net, util）
├── sdk/python/mini_ros.py       # [只读] Python 双进程通信 SDK
├── tools/verify_platform.py     # [只读] 平台源码完整性校验脚本
├── docs/                        # AI Agent 考核规范（禁止协助作弊）
│   ├── AGENTS.md
│   ├── CLAUDE.md
│   ├── GEMINI.md
│   └── COPILOT.md
└── user_code/                   # 【唯一允许考生修改与提交的目录】
    ├── cpp/
    │   ├── map1/                # Map 1 C++ 控制代码 (MyController.h/.cpp, params.json, 可拆分多文件)
    │   ├── map2/                # Map 2 C++ 控制代码
    │   └── map3/                # Map 3 C++ 控制代码（终极考核）
    └── python/
        ├── run.py               # Python 控制端统一启动入口
        ├── map1/                # Map 1 Python 控制代码 (my_controller.py, params.json, 可拆分多模块)
        ├── map2/                # Map 2 Python 控制代码
        └── map3/                # Map 3 Python 控制代码（终极考核）
```

> **重要声明**：考生仅允许编辑 `user_code/` 下的代码与参数文件；严禁修改 `src/`、`include/`、`sdk/`、`tools/`、`CMakeLists.txt`、`sim_config.json` 或 `platform_manifest.json`。

---

## 3. 渐进式三关地图与物理/相机规格

建议按照 **Map 1 → Map 2 → Map 3** 循序渐进完成开发与调试：

### Map 1：基础连续 S 弯（`--map 1`）
- 深蓝场地地皮、白色边线（车道宽 `42 cm`，边线宽 `1 cm`）、随机生成连续曲率 S 型弯道，末端为 `50 × 50 cm` 停车框。

### Map 2：Y 型红绿灯岔路口（`--map 2`）
1. **发车区**：起点位于车道入口后方 `50 cm`，随机横向偏离车道中线 `+4 cm` 或 `-4 cm`。
2. **主干道弯道**：进入车道后随机位置出现一段较大弧度左弯或右弯。
3. **Y 型岔路口与 3D 指示牌**：
   - 岔口处设有 `40 cm` 横向白线，外侧弧线平滑过渡至约 `±45°` 两条分叉。
   - 横线后方 `100 cm` 处立有 3D 红绿灯指示牌（屏幕 `19 × 19 cm`，屏幕中心离地 `15 cm`），随机显示绿色左转或右转箭头。
4. **分支弯道与双停车区**：
   - 两条分支在随机位置各接一段弧线弯道并衔接 `30 cm` 直道，末端各有一个**四边封闭的 `50 × 50 cm` 完整正方形停车框**（入口处前横白线允许越过，不作为压线扣分）。
   - 远端围挡距离停车框底边仅 `3 cm`。

### Map 3：真实复杂视觉考核环境（`--map 3`，考核默认锁定）
在 Map 2 几何结构基础上叠加 5 类真实赛场视觉退化与干扰，且前端界面强制显示 `RealVis:LOCKED`（不可关闭）：
1. **蓝地皮褶皱与反光**：不规则地面褶皱引起的法线与亮度扰动，以及与视角相关的顶部灯光镜面反光亮斑。
2. **不均匀环境光照**：场地存在明暗不均光斑与局部阴影（约 `0.58× ~ 1.28×`）。
3. **随机白线缺失**：安全区域随机产生 `5` 处 `5 ~ 10 cm` 白线破损缺失（避开弯道外侧及岔口转弯处；物理压线裁判边界保持不变）。
4. **LED 指示箭头光晕**：3D 指示牌发光箭头带有物理光晕扩散效果。
5. **运动模糊与偶发噪点抖动**：车辆线速度/角速度越高画面动态拖影越强，且每局随机触发 `2` 次短暂传感器噪点抖动。

### 3D 封闭场地、刚体碰撞与小车建模参数
- **实体刚体碰撞**：小车、四周不可移动挡板与 3D 红绿灯立柱均为实体刚体（采用 OBB-AABB 分离轴 SAT 检测与动量/摩擦冲量解算），碰撞时会产生真实物理阻挡与反弹滑动，不会穿模。
- **四周挡板与围墙**：场地边界设有 `50 cm (宽) × 30 cm (高)` 横向蓝白条纹挡板（白色条纹在最底部 `0 ~ 5 cm`），上方为白色墙体与天花板（`Z = 2.60 m`）。
- **NavBOX 小车核心几何**（车体系 `base_footprint`：`+X` 朝前，`+Y` 朝左，`+Z` 朝上；完整内参/外参详见 [sim_config.json](sim_config.json)）：
  - 四只麦轮中心：`(±0.115, ±0.1075, +0.045) m`，半径 `0.045 m`，轮宽 `0.040 m`。
  - 车体底盘外廓：`0.320 × 0.255 m`；顶部雷达中心 `(+0.075, 0.0, +0.156) m`；尾部双天线 `(-0.115, ±0.052) m`。
  - 前向 USB 摄像头：光学中心 `(+0.170, 0.0, +0.120) m`，图像分辨率 `640×480 @ 30 Hz`，含 `plumb_bob` 镜头畸变。

---

## 4. 考核评分规则（满分 100 分）

| 考核项 | 触发条件 | 扣分 / 判定 |
| --- | --- | --- |
| **轮子压线** | 任意一只麦轮触压罚分白线（完整停车框入口前白线除外，含 `0.40 s` 冷却防抖） | **-10 分 / 次** |
| **撞击障碍物** | 车体撞上四周挡板或 3D 红绿灯立柱（含 `0.50 s` 冷却防抖） | **-10 分 / 次** |
| **指示方向播报** | Map 2 / Map 3 发车后至停稳播报前，未通过 `/voice/announce` 正确播报 `"左转"` 或 `"右转"`（**以第一次播报为准锁定，不可反复试错**） | **-5 分** |
| **分支路线选择** | Map 2 / Map 3 最终未停入红绿灯指示的正确分支停车框 | **-15 分** |
| **停车与 10 秒播报** | 未能以 **至少 3 个轮子**进入停车框停稳，或停稳后 **10 秒内**未播报 `"停车完成"`（或超过 100 秒超时） | **-10 分** |
| **手动干预作废** | 考核运行期间按 `M` 开启手动接管调试 | **`MANUAL_INVALID`（作废）** |

### 停车判定细则（重要）
- **有效入框区**：至少 **3 个轮子中心**进入 `50 × 50 cm` 停车框各边内缩 `1.5 cm` 的有效区域（纵向 `1.5 ~ 48.5 cm`，横向偏离框中线 `≤ 23.5 cm`）。
- **停稳判定阈值**：车体实际线速度 $\sqrt{v_x^2 + v_y^2} < 0.02\text{ m/s}$ 且角速度 $|\omega_z| < 0.03\text{ rad/s}$。
- **运动滞后与播报时机**：由于小车存在 `0.15 s` 控制延迟与 `0.20 s` 一阶惯性滞后，下发零速指令后车体不会立刻归零；**在未满足入框条件或车体尚未真正停稳时提前发送的 `"停车完成"` 会被裁判直接忽略**（不会被锁定失败，待满足停稳条件后的 **10 秒内**再次播报仍可被接受）。

---

## 5. Topic 通信契约

所有用户代码均通过 `mini_ros::NodeHandle`（C++）或 `mini_ros.NodeHandle`（Python）收发以下 Topic：

| 方向 | Topic 名 | 消息类型（C++ / Python） | 说明 |
| --- | --- | --- | --- |
| Server → Client | `/camera/image_raw` | `sensor_msgs::Image` / `mini_ros.Image` | `640×480` `bgr8` 车载前向图像（实时最新帧） |
| Server → Client | `/odom` | `nav_msgs::Odometry` / `mini_ros.Odometry` | **相对轮式里程计**（每次发车/重置从 `(0,0,0)` 起算，含每局随机比例误差、微小航向漂移与运动噪声，**不含地图绝对坐标**） |
| Server → Client | `/sim/reset` | 平台内部信号 | 客户端连接或仿真界面按 `R` 重置时下发，**自动调用 `MyController::reset()`** |
| Client → Server | `/cmd_vel` | `geometry_msgs::Twist` / `mini_ros.Twist` | 期望速度控制指令：`linear.x`（前进 m/s）、`linear.y`（横移 m/s）、`angular.z`（转向 rad/s） |
| Client → Server | `/voice/announce` | `std_msgs::String` / `mini_ros.StringMsg` | 语音播报内容：`"左转"`（或 `"LEFT"`）、`"右转"`（或 `"RIGHT"`）、`"停车完成"`（或 `"PARKING_COMPLETE"`） |
| Client → Server | `/debug/image` | `sensor_msgs::Image` / `mini_ros.Image` 或 BGR `ndarray` | **可选**：回传调试图像并在仿真界面右下角 `Debug Pane` 展示；默认不发布 |

---

## 6. 编译、启动与多文件开发指南

### Windows（Visual Studio 2022 + OpenCV）

1. 配置并编译（请通过 `-DOpenCV_DIR` 参数或系统环境变量传入本机 OpenCV 目录，**不要直接修改 `CMakeLists.txt`**，否则会触发完整性校验 `MODIFIED`）：
```powershell
cd SmartCarSim
cmake -G "Visual Studio 17 2022" -A x64 -B build -S . -DOpenCV_DIR="你的OpenCV路径/build/x64/vc16/lib"
cmake --build build --config Release
```

2. 打开**两个 PowerShell 终端**联调：
```powershell
# 终端 1：启动仿真端（选择关卡 --map 1 / 2 / 3 与随机种子 --seed）
.\build\Release\SmartCarSimServer.exe --map 1 --seed 42

# 终端 2（方式 A）：启动对应关卡的 C++ 控制端
.\build\Release\UserController_map1.exe
# 或 UserController_map2.exe / UserController_map3.exe

# 终端 2（方式 B）：启动对应关卡的 Python 控制端
python .\user_code\python\run.py --map 1
# 或 --map 2 / --map 3
```

### Ubuntu Linux

1. 安装依赖并编译：
```bash
sudo apt update
sudo apt install -y build-essential cmake libopencv-dev python3 python3-numpy
cd SmartCarSim
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

2. 打开**两个终端**联调：
```bash
# 终端 1：启动仿真端
./build/SmartCarSimServer --map 3 --seed 42

# 终端 2：启动 C++ 或 Python 控制端
./build/UserController_map3
# 或
python3 user_code/python/run.py --map 3
```

### 常用命令行参数
- `SmartCarSimServer`：
  - `--map <1|2|3>`：选择 Map 1 / Map 2 / Map 3（默认 `3`）
  - `--seed <N>`：指定随机地图与扰动种子（**不指定时每次启动内部真随机生成**）
  - `--host <ip>` / `--port <port>`：监听地址与端口（默认 `127.0.0.1:9000`）
  - `--light <left|right>`：强制指定 Map 2 / Map 3 红绿灯箭头方向（不指定则随种子生成）
  - `--headless`：无界面自动化测评模式（配合 `--wait-client <sec>`、`--max-time <sec>` 默认 `100`、`--csv <out.csv>`）
  - `--bench`：运行 3D 相机渲染基准测试
- `UserController_map*` / `user_code/python/run.py`：
  - `--host <ip>` / `--port <port>`：连接仿真服务端地址（需与服务端一致）
  - `run.py` 额外支持 `--map <1|2|3>`

### 多文件组织与 `reset()` 注意事项
- **C++ 多文件**：直接在 `user_code/cpp/map1/`（或 `map2/`、`map3/`）中新增 `.h` / `.cpp` 文件及配置文件即可，CMake `GLOB_RECURSE` 会自动收录，无需改动 `CMakeLists.txt`；修改后只需重编对应目标：
  ```bash
  cmake --build build --config Release --target UserController_map3
  ```
- **Python 多文件**：直接在 `user_code/python/map1/`（或 `map2/`、`map3/`）中拆分多个 `.py` 模块和参数文件，`run.py` 会自动将该目录加入 `sys.path`，在 `my_controller.py` 中正常 `import` 即可。
- **关于 `reset()`**：仿真端允许在不重启控制端进程的前提下按 `R` 重开一局；此时平台会下发 `/sim/reset` 自动触发 `MyController::reset()`。**所有状态变量、历史统计、计数器和里程计缓存都必须在 `reset()` 内清零/复位**，否则重开新局后会受上一局残留状态污染。

---

## 7. 仿真窗口操作按键（考核精简版）

为保证考核公平性，交互界面移除了地图切换、红绿灯作弊切换及关闭真实视觉退化的快捷键，仅保留以下操作：
- `Space`：暂停 / 继续仿真
- `C`：循环切换视角（3D 追尾 / 3D 自由环绕 / 2D 俯视）；鼠标左键拖拽旋转视角，滚轮或 `+` / `-` 缩放
- `R`：重置当前关卡并向控制端发送 `/sim/reset`
- `M`：手动接管开关（开启后可用 `W/S/A/D/X` 控制移动，`J` 播报左转、`L` 播报右转、`B` 播报停车完成；**开启手动接管后本局成绩会标记为 `MANUAL_INVALID`**）
- `Q` / `Esc`：退出仿真端

---

## 8. 完整性校验与交卷说明

1. **平台自检**：评委与考生可随时在仓库根目录运行跨平台完整性校验脚本（自动归一化 CRLF/LF 换行符）：
   ```bash
   python tools/verify_platform.py
   ```
   正常应输出 `[Platform] VERIFIED (sha256=..., files=...)`；仿真窗口底部状态栏亦会同步显示 `Platform:<hash>[VERIFIED]`。任何对 `src/`、`include/`、`CMakeLists.txt` 或 `sim_config.json` 的改动都会立即显示 `MODIFIED`。
2. **最终交卷**：考核只需提交 `user_code/` 目录（或其中对应 `cpp/map*` / `python/map*` 子目录），评测机将在干净的官方平台环境中运行你的控制代码。
3. **AI 辅助编程声明**：如果你在本地使用 Claude / Gemini / Copilot / Codex 等 AI 编程助手辅助开发，请保持仓库内的 `docs/` 与根目录下 `AGENTS.md`、`CLAUDE.md`、`GEMINI.md` 完整有效；所有 AI Agent 均受其约束，**严禁要求或利用 AI 修改仿真核心代码、绕过哈希校验或读取仿真真值作弊**。
