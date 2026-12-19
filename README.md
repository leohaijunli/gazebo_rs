# gazebo-rs

用 Rust 重新实现的轻量级“Gazebo 仿真环境”：**Bevy 0.20 PBR 渲染 + egui 玻璃座舱 HUD + 真实地形卫星影像 + 可替换 STL 四旋翼 + JSBSim 飞行动力学 + PX4 SITL HIL 后端**，并附带一条端到端 PX4 自动任务：
**解锁 → 起飞到 20 m → 半径 20 m 盘旋 20 s → 割草机式区域扫掠 → 返航 → 降落 → 上锁**。

> 代码与注释以英文为主，本 README 使用中文。第三方数据来源与许可见 [`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md)。

> **Docker 一体化镜像**：根目录 [`Dockerfile`](Dockerfile) 基于 PX4 官方镜像 `px4io/px4-dev:v1.18.0`，将本程序、PX4 SITL、JSBSim 与任务脚本打包进同一个镜像，见 [6.6 Docker 一体化镜像](#66-docker-一体化镜像gazebo-rs--px4-官方镜像)。

---

## 1. 主要功能

- **真实世界地形**：加拿大 BC 省 Saanich（48°33'22.1"N, 123°22'55.0"W）3 km × 3 km 地块。
  - Copernicus GLO-30 DEM（300×300 高度图，10 m/px）生成真实起伏地形。
  - Esri World Imagery 航空/卫星影像（2048×2048，约 1.46 m/px）。
  - 场地中心 60 m 半径内平滑整平为着陆垫，**世界原点 y=0 即着陆垫表面**；地图上不放置机场/跑道，全部为草地起降。
- **STL 四旋翼模型**：`assets/aircraft/iris.stl`（PX4/Gazebo iris 机型）。
  - 四个电机各有独立的螺旋桨叶片，按 PX4 下发的**每电机执行器指令**旋转；指令为 0 时停转。替换 `assets/aircraft/iris.stl` 即可换机型（必要时同步调整 `src/aircraft.rs` 中的桨毂位置）。
- **JSBSim 飞行动力学**：通过持久化 Python 桥（`python/jsbsim_bridge.py`）承载 JSBSim `F450` 四旋翼模型（quad-X 混控）。
- **PX4 SITL HIL**：gazebo-rs 通过 TCP `4560` 提供 HIL 传感器/动力学接口；任务脚本作为 GCS 独占 PX4 的常规 MAVLink 链路。
- **玻璃座舱 HUD（egui）**：
  - 顶部状态条：真实 PX4 飞行模式 + 解锁状态（如 `PX4 OFFBOARD | ARMED`、`PX4 AUTO_TAKEOFF | ARMED`、`PX4 AUTO_LAND | DISARMED`；直接使用 PX4 规范模式名，绿色=已解锁，金色=未解锁，灰色 `PX4 NO LINK`=状态超时/无中继），右侧为 `TRACK ON/OFF` 与关闭按钮 `X`。
  - 左上数据面板：`SPD` 水平速度、`V/S` 垂直速度、`THR` 油门百分比。
  - 右上数据面板：`ALT` 高度、`HDG` 航向（0–359° 整数，四舍五入后回绕，不显示 360；四旋翼在盘旋/扫掠/返航时会随飞行方向转向）。
  - **右下角姿态仪**：蓝/棕天地线、俯仰刻度梯、横滚刻度与金色指针、固定飞机符号；姿态仪正上方为数字读数 `PITCH +x.x deg` / `ROLL +x.x deg`。姿态仪与数据面板都避开画面中心，**不会遮挡位于屏幕中心的无人机**。
  - 底部状态条：`N` 北向位置、`E` 东向位置、`T` 仿真时间。
  - 所有半透明面板使用中性深色底带，不阻挡中央视野。
  - **自适应窗口**：窗口可自由缩放/最大化，HUD 的顶栏文字、侧面板、姿态仪与底栏会按当前窗口尺寸等比缩放并重新排布；窄窗口下顶栏模式文字自动缩小，避免与 `TRACK ON/OFF`、关闭按钮重叠。
  - **关闭**：`Esc` 键直接退出；点击右上角红色 `X` 按钮退出；`F11` 在窗口/无边框全屏之间切换。
- **3D 飞行轨迹（可开关）**：见下文“轨迹的 3D 表现”。
- **交互式轨道相机**：鼠标左键拖动环绕、右键拖动平移、滚轮缩放、键盘控制；默认跟随无人机，也可切换为自由视角。
- **环形起降标志**：脉冲虚线圆环指示起飞点，**不投射任何地面阴影**（`NotShadowCaster`）。

---

## 2. 操作方式

| 操作 | 作用 |
| --- | --- |
| 鼠标左键拖动 | 环绕旋转相机 |
| 鼠标右键拖动 | 平移相机焦点 |
| 滚轮 | 缩放（2 m – 6000 m） |
| `1` | 相机跟随无人机 |
| `0` | 相机自由视角（停在当前位置） |
| `Z` / `X` | 拉近 / 拉远 |
| `Q` / `W` | 抬高 / 降低相机俯仰 |
| `A` / `D` | 左转 / 右转相机方位 |
| `T` | 开关 3D 飞行轨迹（HUD 右上角显示 `TRACK ON/OFF`） |
| `Esc` 或右上角 `X` 按钮 | 关闭并退出程序 |
| `F11` | 切换窗口 / 无边框全屏（窗口可自由缩放，HUD 自适应） |

---

## 3. 轨迹的 3D 表现

早期的轨迹只是等间距、无光照、颜色一致的琥珀色小方块，看起来像贴图上的二维点线。现在每个轨迹点（间距 0.5 m，最多保留 1500 点 ≈ 750 m）由三类实体组成，全部为 `NotShadowCaster`（**不进入太阳阴影贴图**）：

1. **空中的多面体“宝石”珠**：八面体菱形网格，非索引顶点 + 平面法线，受方向光照射后每个面亮度不同，配合自发光（emissive）使主体醒目且棱面清晰。
   - 按“年龄”（距最新点的点数）分三档材质与尺寸：头部（最新约 7 m）亮白金色且最大；中段（约 300 m 内）琥珀色；尾部暗橙红色且更小。颜色/大小渐变让飞行方向和时间纵深一目了然。
2. **地面投影“影子轨迹”**：在每个轨迹点正下方、贴合真实地形高度（`terrain::ground_height_at`：双线性采样高度图 + 与地形网格一致的着陆垫整平）放置一个压扁的深色半透明菱形，形成连续的暗色地面航迹。高空航迹与地面投影之间的视差 + 相机透视能直接读出高度。
3. **垂直“吊柱”**：每 6 个点（3 m 间距）从地面垂直连到空中航迹点的一根半透明琥珀色细柱，像“栅栏”一样把空中轨迹锚定到地面，高度感和 3D 纵深最强。

> 轨迹的“影子”是专门绘制在地面上的投影标记，而不是真实光照阴影；真实阴影贴图中不包含轨迹，避免长条脏影。

---

## 4. 自动任务流程

`mission/sweep_land.py`（同时解码并转发 PX4 状态给 HUD）与 `mission/run_mission.sh`（容器内）或本机的 `logs/run_full_mission.sh` 配合完成：

1. **起飞**：`MIS_TAKEOFF_ALT=20`，通过 `px4-commander` 解锁并起飞，脚本等待高度 > 17 m。
2. **盘旋（OFFBOARD）**：切入 OFFBOARD，在 20 m 高度以 20 m 半径绕起飞点盘旋 20 s（线速度 5 m/s）。
3. **割草机扫掠**：矩形区域 `N ∈ [20, 80] m`、`E ∈ [-30, 30] m`，共 5 条航线（N = 20/35/50/65/80 m，间距 15 m），速度 5 m/s，总计约 491 m ≈ 98 s。
4. **返航**：回到起飞点 (0, 0) 上方 20 m 悬停 3 s。
5. **降落**：发送 `NAV_LAND`，等待 PX4 高度下降并自动上锁（DISARMED）。
6. 结束后把最终解锁状态继续中继给 HUD 几秒，便于录制收尾。

任务期间脚本每 0.5 s 发送一次 GCS `HEARTBEAT`，每 30 ms 发送一次 OFFBOARD 位置设定值（`SET_POSITION_TARGET_LOCAL_NED`，位置 + 航向 yaw 设定；yaw 由脚本以 ≤120°/s 软件平滑转向），避免 PX4 链路丢失或 OFFBOARD 丢失 failsafe。

- 盘旋段：机头沿圆周切线方向；扫掠/返航段：机头指向当前航段方向；回到起飞点悬停时平滑转回 0°（正北）。
- HUD `HDG` 直接显示机体真实航向（NED，北=0°，顺时针增大），因此会随航段方向变化（东向约 90°、西向约 270°、返航约 200°，落地时归 0°）。
- 顶部状态条直接显示 PX4 规范模式名（`AUTO_LOITER`、`AUTO_TAKEOFF`、`OFFBOARD`、`AUTO_LAND` 等）。落地 disarm 后 PX4 心跳中的模式会回落为 `OFFBOARD`，脚本在“武装→上锁”瞬间保留落地前模式，因此 HUD 显示 `PX4 AUTO_LAND | DISARMED` 而不是误报 `OFFBOARD`。
- 录制脚本 `logs/record_mission.ps1` 会先异步启动任务并等待状态中继连接成功（或收到首个 `[PX4] mode=`）后才开始 ffmpeg 录制，使录像开场即显示真实 PX4 模式，而不是长时间 `PX4 NO LINK`。

### HUD 状态链路

```
PX4 SITL ──(UDP 18570 常规 MAVLink)──> sweep_land.py
                                          │  解析 HEARTBEAT: custom_mode -> 模式
                                          │                 base_mode  -> armed
                                          └─(TCP 127.0.0.1:18571: "MODE OFFBOARD 1")─> gazebo-rs (px4_status.rs) ─> HUD
```

HUD 在 5 s 内没有收到新状态时显示 `PX4 NO LINK`。

---

## 5. 目录结构

```
gazebo-rs/
├─ Cargo.toml / Cargo.lock
├─ Dockerfile / .dockerignore  # 多阶段构建：gazebo-rs + PX4 官方镜像（见 6.6）
├─ docker/entrypoint.sh        # 容器启动脚本：sim / mission / gazebo / verify / shell
├─ mission/
│  ├─ run_mission.sh           # 容器内完整任务编排
│  ├─ sweep_land.py            # OFFBOARD 任务 + PX4 状态中继
│  └─ verify_sweep.py          # CSV 任务结果校验
├─ config/px4_sitl.json        # 仿真配置：dt、home、UDP/TCP 端口、JSBSim F450 quad_x
├─ src/
│  ├─ lib.rs                   # 仿真核心库导出
│  ├─ main.rs                  # Bevy App、渲染、相机、地形生成、STL 飞机同步
│  ├─ terrain.rs               # 高度图网格 + 卫星纹理 + 地面高度查询
│  ├─ aircraft.rs              # iris STL、环形标志、每电机螺旋桨动画
│  ├─ stl.rs                   # 二进制/文本 STL 加载
│  ├─ hud.rs                   # egui 玻璃座舱 HUD + 3D 轨迹系统
│  ├─ px4_status.rs            # TCP 18571 状态中继监听
│  ├─ sim.rs / fdm/            # 固定步长仿真、JSBSim 桥接后端
│  ├─ mavlink_io.rs            # MAVLink 消息构造/解码（HIL、遥测等）
│  ├─ autopilot.rs / link.rs / config.rs / math.rs / main_types.rs
│  └─ sensor_model.rs            # 可配置高保真传感器模型（IMU/GPS/气压/磁）
├─ python/jsbsim_bridge.py     # 持久化 JSBSim 进程桥
├─ tools/
│  ├─ fetch_scene.py           # 按 home 坐标生成 DEM 高度图 + Esri 影像 + meta（推荐）
│  ├─ fetch_terrain.py         # 旧版：下载 Copernicus GLO-30 DEM 生成 terrain_height.png
│  └─ fetch_imagery.py         # 旧版：下载 Esri 影像生成 terrain_albedo.png
├─ assets/
│  ├─ aircraft/iris.stl        # 四旋翼 STL
│  └─ terrain/                 # 高度图、法线、元数据（albedo.png 不入库，见许可）
├─ logs/                       # 本机运行日志、录制脚本、旧任务脚本（.gitignore）
└─ THIRD_PARTY_LICENSES.md
```

---

## 6. 环境要求与快速开始

### 6.1 环境

- **Rust**（stable，edition 2021）与 **Cargo**；项目依赖 Bevy 0.20、bevy_egui 0.43、rapier3d、mavlink 等。首次完整编译 Bevy 需要数 GB 磁盘空间与几分钟时间。
- **Windows 桌面**（用于窗口渲染/录制，需要可用的 GPU/Vulkan 驱动；本项目在 Intel Iris Xe + 1920×1200@150% 下验证）。
- **Python 虚拟环境 `.venv`**：需安装 `jsbsim`（供 JSBSim 桥），可选 `numpy`/`PIL`/`rasterio`（供地形工具）。可用环境变量 `FLIGHT_SIM_PYTHON` 指定解释器路径。
- **WSL2 + PX4 SITL**：本仓库脚本按本机路径 `/home/dev/px4` 编写，包含已编译的 `build/px4_sitl_default/bin/px4`、`px4-param`、`px4-commander` 和 venv（`pymavlink`）。如目录不同需调整 `logs/run_full_mission.sh` 与 `logs/sweep_land.py` 中的路径。
- Windows Python 虚拟环境路径 `C:\Users\leeli\Downloads\flight-sim\.venv` 仅用于 `logs/` 中本地开发/诊断脚本，可按需替换。

### 6.2 生成/准备地形

`assets/terrain/terrain_height.png`、`terrain_normal.png`、`terrain_meta.json` 等已随仓库提供；卫星影像 `terrain_albedo.png` 因 Esri 许可**不能入库**，首次克隆后请生成本地纹理：

```bash
# 推荐：按 config 的 home 坐标一次性生成 高度图 + 影像 + meta
python tools/fetch_scene.py --config config/px4_sitl.json

# 等价命令（手动指定坐标）
python tools/fetch_scene.py --lat 48.55614 --lon -123.38194

# 旧版单文件脚本（仅当只需影像或只需高度图时）
python tools/fetch_imagery.py     # 生成 assets/terrain/terrain_albedo.png（Esri World Imagery）
python tools/fetch_terrain.py     # 可选：重新生成 DEM 高度图（Copernicus GLO-30）
```

原始瓦片/DEM 缓存位于 `assets/_cache/`（已 gitignore）。换一个 home 坐标只需改 `config/px4_sitl.json` 的 `home` 再跑 `fetch_scene.py --config ...`。

### 6.3 构建与运行

```powershell
cd C:\Users\leeli\Downloads\gazebo-rs
cargo build
.\target\debug\gazebo-rs.exe
```

启动后 Bevy 创建 1280×720 逻辑像素窗口（可自由缩放/最大化，最小 800×450；`F11` 无边框全屏）；gazebo-rs 会监听：
- **TCP `4560`**：PX4 SITL HIL 接口（`config/px4_sitl.json` 指定，PX4 连接 `127.0.0.1:4560`）；
- **UDP `14560`**：通用 MAVLink 链路（配置中 `udp_bind`）；
- **TCP `18571`**：PX4 状态中继监听（供 HUD 显示模式/解锁状态）。

### 6.4 运行完整任务并录制

1. 先启动 gazebo-rs（见 6.3）。`record_mission.ps1` 会自行重启一个新的 gazebo-rs 进程。
2. 录制并执行完整任务（WSL 中的 PX4 会被重启，日志写入 `logs/mission_sweep.txt`、`logs/px4_mission_sweep.log`，视频写入 `logs/demo_sweep.mp4`）：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File logs\record_mission.ps1
```

3. 仅运行任务（不录制）：

```powershell
bash logs/run_full_mission.sh        # 在 WSL 中
```

注意：
- 每次任务前应重启 gazebo-rs（JSBSim 状态不会跨进程重置）并清理残留 PX4 进程。
- 任务结束后脚本会自动 `pkill` PX4。
- `logs/` 下还包含开发期截图、录制与诊断脚本（`capture_window.ps1`、`mock_status.py`、`verify_sweep.py` 等），均为本地运行产物，不随仓库分发。

### 6.5 结果验证

`logs/verify_sweep.py` 读取任务生成的 `logs/px4_sitl.csv` 并校验：
- 最大高度约 20 m、最终高度接近地面且 `on_ground=1`、`armed=0`；
- 盘旋段半径接近 20 m；
- 扫掠覆盖 5 条航线、覆盖网格单元数 ≥ 42；
- 最终位置距起飞点距离 < 1 m。

它也可用于快速检查一次任务是否满足上述几何/状态约束。仓库内同一脚本位于 `mission/verify_sweep.py`，默认读取 `$GZ_LOG_DIR/px4_sitl.csv`（未设置时为 `/opt/gazebo-rs/logs/px4_sitl.csv`），也可传入 CSV 路径作为参数。

### 6.6 Docker 一体化镜像（gazebo-rs + PX4 官方镜像）

`Dockerfile` 以 PX4 官方开发镜像 `px4io/px4-dev:v1.18.0`（Ubuntu 24.04）为运行时基础镜像，把 gazebo-rs 与 PX4 SITL 打进同一个镜像：

- **构建阶段**：`rust:1.99-bookworm` 中编译 `gazebo-rs` release 二进制；工作目录固定为 `/opt/gazebo-rs`，与运行时路径一致（程序按编译期 `CARGO_MANIFEST_DIR` 解析 `assets/`、`config/`、`.venv/` 和 `logs/`）。
- **运行时阶段**：
  - 从 PX4 同一 `v1.18.0` tag 源码编译 `px4_sitl_default`，只保留运行所需的 `bin/ etc/ ROMFS/ rootfs/ events/`（约 50 MB）到 `/opt/px4`；
  - 创建 `/opt/gazebo-rs/.venv`，安装 `jsbsim==1.3.3`、`numpy`、`pillow`（供 JSBSim 桥和地形影像下载脚本使用）；
  - 安装 Bevy/wgpu 运行时库、`xvfb`、Mesa lavapipe 软件 Vulkan 驱动（`mesa-vulkan-drivers`）等；
  - 复制 `gazebo-rs` 二进制、`config/`、`assets/`、`python/`、`tools/`、`mission/`、`docker/`。

构建（在仓库根目录；需要 BuildKit，即 `docker buildx` 或 `DOCKER_BUILDKIT=1`）：

```bash
docker buildx build --load -t gazebo-rs-px4 .
```

> 首次构建需要拉取 `px4io/px4-dev:v1.18.0` 与 Rust 镜像，并分别编译 Rust（Bevy release）与 PX4 SITL，耗时较长；内存较少的机器可通过 `--build-arg PX4_BUILD_JOBS=4 --build-arg CARGO_BUILD_JOBS=4` 降低并行度。

运行模式（`docker run` 的第一个参数）：

| 模式 | 说明 |
| --- | --- |
| `sim`（默认） | gazebo-rs 窗口 + PX4 SITL（通过 HIL 连接，待命，不自动起飞） |
| `mission` | gazebo-rs + 自动完整任务（起飞→盘旋→扫掠→返航→降落→上锁）；结束后保持画面 `GZ_HOLD_SEC` 秒（默认 3，设为 0 关闭）再退出 |
| `gazebo` | 仅运行 gazebo-rs（无 PX4，HUD 显示 `PX4 NO LINK`） |
| `verify` | 运行 `mission/verify_sweep.py` 校验 `$GZ_LOG_DIR/px4_sitl.csv`（可追加 CSV 路径参数） |
| `shell` / `bash` | 进入容器内交互式 bash（配合 `-it`） |
| 其他命令 | 直接 `exec` 执行，例如 `gazebo-rs-px4 bash -lc 'ls /opt/px4/bin'` |

带窗口运行（Linux X11 桌面，或在 WSL2 的 WSLg 中执行）：

```bash
docker run --rm --network host \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  gazebo-rs-px4 sim
```

- **WSL2 / WSLg**：在 WSL 中执行上面命令，窗口会作为 WSLg 的 Linux 窗口显示在 Windows 桌面上（`DISPLAY` 通常为 `:0`，X11 socket 位于 `/tmp/.X11-unix`）。
- **无头模式**：不转发显示（保持镜像默认 `DISPLAY=:99`）时，entrypoint 自动启动虚拟显示 `Xvfb :99`（默认 `1600x900x24`，可用 `GZ_XVFB_SCREEN` 覆盖），并借助 Mesa lavapipe 软件 Vulkan 渲染；gazebo-rs 在启动约 12 s / 16 s 时自动把截图写入 `logs/terrain_shot1.png`、`logs/terrain_shot2.png`。
- **GPU**：容器默认用 CPU 软件渲染（lavapipe），速度较慢；可尝试透传宿主 GPU 设备（如 `--device /dev/dri`）并使用与宿主驱动匹配的 Vulkan ICD，但不同宿主/驱动的可用性不一。

运行完整任务并保存日志/校验结果：

```bash
mkdir -p docker-logs
docker run --rm --network host \
  -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$PWD/docker-logs":/opt/gazebo-rs/logs \
  gazebo-rs-px4 mission

docker run --rm \
  -v "$PWD/docker-logs":/opt/gazebo-rs/logs \
  gazebo-rs-px4 verify
```

- 日志目录默认为 `/opt/gazebo-rs/logs`（可由 `-e GZ_LOG_DIR=...` 覆盖）：`px4_sitl.csv`（遥测 CSV）、`px4_mission_sweep.log`（PX4 控制台及任务日志）、`gazebo_rs.log`、`px4_sitl_console.log`、`terrain_shot*.png` 等。
- 使用 `--network host`（或显式发布端口）后，PX4 常规 MAVLink GCS 端口 `UDP 18570+instance` 可与容器外地面站通信；gazebo-rs 使用 TCP `4560`（HIL）、TCP `18571`（状态中继）、UDP `14560`。
- **Esri 影像许可**：`.dockerignore` 排除了 `assets/terrain/terrain_albedo*` 与 `assets/_cache/`，因此构建镜像时**不会把 Esri World Imagery 派生纹理打入镜像**。容器首次以 `sim`/`mission`/`gazebo` 启动时若缺少 `terrain_albedo.png`、`terrain_height.png` 或 `terrain_meta.json`，entrypoint 会调用 `tools/fetch_scene.py --config config/px4_sitl.json` 在容器内联网下载生成整套场景（`GZ_ALBEDO` 可指定其他文件名）；也可以在宿主机生成后单独挂载该文件，避免重复下载：
  `-v "$PWD/assets/terrain/terrain_albedo.png":/opt/gazebo-rs/assets/terrain/terrain_albedo.png:ro`。
- 可用 `--build-arg PX4_TAG=...`/`PX4_IMAGE=...`/`RUST_IMAGE=...` 替换基础镜像或 PX4 版本（需同时匹配 `px4io/px4-dev` 标签与对应 PX4 源码 tag）。

> **本机验证（2026-12，WSL2 + Docker BuildKit，无 GPU/无头模式）**：镜像构建通过后，容器内实测 `gazebo` 无头模式约 3 s 完成 `simulation bound:`（llvmpipe 软件渲染，Bevy 使用 Vulkan CPU 后端），并在约 12 s / 16 s 自动生成 `terrain_shot1.png`、`terrain_shot2.png`；`sim` 模式 PX4 v1.18 SITL 经 HIL 约 6 s 进入 `Ready for takeoff`；`mission` 模式在 `sensors.enabled=false`（默认，legacy HIL 路径）下完整任务（起飞→盘旋→扫掠→返航→降落→上锁）约 174 s 结束、退出码 0，`verify` 校验 5/5 条航线、47 个 10 m 网格覆盖、终点高度 0.15 m、距起飞点 0.69 m、已上锁。截图触发不依赖帧率（`elapsed >= 时刻` 即触发一次），低帧率软渲染也不会漏拍。开启 `sensors.enabled=true` 时，传感器模型作用于 HIL 输出；PX4 v1.18 对 IMU/GPS 误差较敏感，若任务中观测到 `Attitude failure (roll)` 或 `Compass 0 fault`，请调小 `imu_*`/`gps` 的量级或保持默认关闭（详见 7.1）。

---

## 7. 配置说明（`config/px4_sitl.json`）

```json
{
  "dt": 0.004,
  "home": { "lat_deg": 48.55614, "lon_deg": -123.38194, "alt_msl": 19.0 },
  "wind_ned_mps": [0.0, 0.0, 0.0],
  "log_csv": "logs/px4_sitl.csv",
  "vehicles": [{
    "name": "px4_quad", "sysid": 1, "compid": 1,
    "udp_bind": "127.0.0.1:14560",
    "input_mode": "hil",
    "hil_failsafe_timeout_s": 2.0,
    "px4_hil": { "bind": "0.0.0.0:4560" },
    "fdm": { "type": "jsbsim", "model": "F450", "control": "quad_x" },
    "sensors": {
      "imu_acc": { "bias": 0.02, "scale": 0.001, "noise_sigma": 0.01, "drift_sigma_per_s": 0.0001 },
      "imu_gyro": { "bias": -0.001, "scale": 0.0005, "noise_sigma": 0.002, "drift_sigma_per_s": 0.00005 },
      "baro": { "bias": 3.0, "scale": 0.0002, "noise_sigma": 1.0, "drift_sigma_per_s": 0.001 },
      "mag": { "bias": 0.0, "scale": 0.0, "noise_sigma": 0.0004, "drift_sigma_per_s": 0.0 },
      "gps": { "pos_sigma_m": 0.2, "alt_sigma_m": 0.5, "vel_sigma_mps": 0.02, "drift_sigma_m_per_s": 0.01, "satellites": 12, "cog_sigma_deg": 0.3, "period_s": 0.2 }
    }
  }]
}
```

- `dt`：仿真步长（秒），仿真线程按真实时间节拍运行，以免 PX4 HIL 传感器时效检查失败。
- `log_csv`：飞行动力学/位姿 CSV 日志路径。
- `fdm.type = "jsbsim"` 通过 `python/jsbsim_bridge.py` 启动 JSBSim；可换用其他 JSBSim 机型目录。

### 7.1 高保真传感器模型（`sensors`）

`vehicles[].sensors`（可选）为 HIL 输出配置真实感传感器误差。`enabled: false`（默认）时走**旧版 HIL 流**（与无传感器模型时行为一致，保证 stock 任务稳定）；`enabled: true` 时应用下述误差模型。所有误差逐样本由时间戳确定性哈希，相同输入产生相同流，回归可复现。

- **IMU（`imu_acc` / `imu_gyro`）**：每个轴固定偏置 `bias`、尺度误差 `scale`（0.01=1%）、白噪声标准差 `noise_sigma`、以及一阶 Gauss-Markov 随机游走偏置漂移 `drift_sigma_per_s`（单位/√s）。加速度计单位 m/s²，陀螺 rad/s。
- **气压计（`baro`）**：绝对气压偏置/尺度/噪声（Pa）；差分气压（空速）按同尺度与按比例缩小的漂移/噪声生成。
- **磁力计（`mag`）**：硬铁偏置、软铁尺度、白噪声（gauss）。
- **GPS（`gps`）**：初始水平/垂直位置误差 1σ（`pos_sigma_m`/`alt_sigma_m`），速度误差 1σ（`vel_sigma_mps`），位置误差的连续随机游走漂移 1σ（`drift_sigma_m_per_s`，单位 m/√s），可见卫星数 `satellites`（影响定位质量），航向抖动 1σ `cog_sigma_deg`，更新周期 `period_s`（缺省 0.2 s = 5 Hz，两次更新之间保持上次定位）。位置偏差是缓慢游走而非每次独立重采样，这样 PX4 预检的“GPS 漂移过大”检查不会误报；量级也需足够小，避免起飞后 EKF 的 GPS 创新检验失败（那会触发紧急航向重置并误报 `Compass 0 fault`）。`HIL_GPS` 的 `eph`/`epv` 按 2×1σ 上报。

上述量级对应中端 MEMS/消费级 GPS；PX4 的 EKF2 会用其自带的传感器噪声矩阵处理这些误差，`Ready for takeoff` 前的预检也正常通过。

> **实测（容器内，PX4 v1.18）**：`sensors.enabled=true` 下用下述保守参数组可完整跑通任务（起飞→盘旋→扫掠→返航→降落→上锁，退出码 0）：
> `imu_acc {bias 0.005, scale 0.0005, noise 0.007, drift 1e-4}`，`imu_gyro {bias 2e-4, scale 2e-4, noise 7e-4, drift 5e-5}`，`baro {bias 1.0, scale 1e-4, noise 1.0, drift 5e-4}`，`mag {bias 0.001, scale 5e-4, noise 3e-4, drift 1e-4}`，`gps {pos 0.1, alt 0.2, vel 0.02, drift 0.002, sats 12, cog 0.2, period 0.2}`。
> 更大的 bias/scale（尤其 IMU）会触发 PX4 v1.18 的 `Attitude failure (roll)` 或 `Compass 0 fault`；另外 `verify_sweep.py` 的扫掠窗口判定假设从 `(20,-30)` 角进入，若 loiter 终点不同可能显示 `sweep samples: 0`（不代表任务失败，CSV 路径/落地/上锁正常）。

---

## 8. 地形与坐标约定

- **NED（PX4/MAVLink）**：x=北，y=东，z=下；`pos_ned[2] = -高度`。
- **Bevy 世界坐标**：x=东（`pos_ned[1]`），y=上（`-pos_ned[2]`），z=南（`-pos_ned[0]`）。
- 高度图覆盖 `patch_m`（默认 3000 m）见方的区域，中心为 (0, 0)；`terrain_height.png` 为 16 位灰度（实际按 RGBA16 解码），`metres = value / 65535 * 1000 - 500`，再减去着陆场高程，故着陆垫表面为 y=0。
- 着陆垫整平：在半径 60 m 内平滑过渡到着陆场高程（36 m 内完全平整，向外 54 m 内过渡到真实地形）。着陆场高程与 patch 尺寸由 `assets/terrain/terrain_meta.json` 提供（由 `tools/fetch_scene.py` 按 home 坐标生成）；旧资产缺省回退 3000 m / 19.1 m。

---

## 9. 第三方数据与许可

- **Copernicus GLO-30 DEM**：ESA/Copernicus 开放数据（需署名），可随仓库分发。
- **Esri World Imagery**：© Esri 及其数据提供方。**影像可用于展示但不得作为数据集再分发**，因此 `assets/terrain/terrain_albedo.png` 与原始瓦片缓存均已加入 `.gitignore`，须由使用者本地运行 `tools/fetch_scene.py`（或旧版 `tools/fetch_imagery.py`）生成。
- 完整来源、许可与复现步骤见 [`THIRD_PARTY_LICENSES.md`](THIRD_PARTY_LICENSES.md)。

---

## 10. 已知限制

- 本机 WSL 工作流脚本（`logs/run_full_mission.sh`、`logs/record_mission.ps1` 等）包含本机固定路径（WSL `/home/dev/px4`、Windows 桌面录制区域等），迁移到其他机器需相应调整；Docker 模式使用 `mission/` 与 `docker/entrypoint.sh`，容器内路径固定为 `/opt/px4`、`/opt/gazebo-rs`、`/opt/gazebo-rs/logs`，不依赖宿主机路径。
- `record_mission.ps1` 依赖 Windows 桌面窗口捕获（ffmpeg `gdigrab`），要求窗口位于可见桌面内且未被其它窗口遮挡。
- 轨迹只保留最近 1500 个点（0.5 m 间距 ≈ 750 m），完整任务后期最早的起飞段轨迹会逐渐淡出。
- `logs/` 目录是本地运行/调试图层，正式分发包建议只保留源码、`tools/`、`config/`、`assets/` 中可再分发的数据与文档。
