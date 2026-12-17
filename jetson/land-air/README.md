# land-air 地面联调

**[D435i 装车标定](D435I-CAL.txt)**　已有 CH11-USB5 可直接沿用。先执行 `bash camera_cal.sh check`，按说明测量一次相机安装位置。用 `sensors` 启动无地图感知，用 `status` 和 `hand` 只读检查。实车每趟确认后运行 3 秒，自动测直行和左右转角，停车余移分辨不足时留空。数据单独存到 `~/land-air-camera/`。

**[USB5 全套地面标定](CH11-USB5.txt)**　配套固件为 `land-air-CH11-USB5.px4`。先运行 `bash calibrate.sh check` 和 `bash calibrate.sh plan`，两条都不驱动履带。按说明架空核验。四档直行和左右转均由飞控计时 3 秒，现场每次只确认一趟。卷尺测偏航，录像估计停车余移。数据保存在 `~/land-air-cal/`，不会写入导航参数。

**[USB4 固定幅值测距](CH11-USB4.txt)**　配套固件为 `land-air-CH11-USB4.px4`。拆桨、隔离旋翼动力、准备独立急停，先架空验证。遥控保持地面档、摇杆回中。在 Jetson 执行 `bash speed.sh fixed 1000`，输入 `RUN3` 确认一趟，飞控连续给定幅值 1000，3 秒后发零速。停稳并隔离驱动动力后，用卷尺量起止位移，按提示输入厘米。普通点动仍为 1 秒。

**[USB3 卷尺测速](TRACK-SPEED.txt)**　遥控驾驶，Jetson 只读。整车启动后再接 USB，先执行 `bash ch11.sh stop`。核对地面状态后，运行 `bash speed.sh run 1000` 记录一趟并在停稳后输入厘米数。1000 是参考档位，此处的 run 命令不会驱动车辆或停车。

**[CH11-USB3 台架测试](CH11-USB3.txt)**　配套固件为 `land-air-CH11-USB3.px4`。先执行 `bash ch11.sh stop` 禁止 Jetson 动作，再通过 `bash ch11.sh meter` 观察原版地面档的两侧目标值。按目视起转时的实测值设置 `--speed`，限时 1 秒，省略仍为 200。仅在拆桨、隔离旋翼动力、固定机体、架空履带、有独立急停的台架测试。遥控器仍能驱动机构。

## 历史版本与其他模式

**保留原版 CH11 遥控和飞行功能，使用 [CH11-USB2](CH11-USB2.txt)**。配套固件为 `land-air-CH11-USB2.px4`。先看操作说明，运行 `bash ch11.sh check` 离线自检，再用 `board`、`rc`、`probe` 和 `tracks` 检查。单次点动 1 秒，`stop` 锁住后续 Jetson 动作，`enable` 恢复申请资格。未解锁时机构也能动作，请先拆桨、隔离旋翼动力、架空履带，准备独立断电。旧版 USB1 仅保留诊断和撤销兼容。

旧版 [JOG4 履带点动](JOG4.txt) 仅配 CH11-JOG4 固件和 `bash jog.sh`。不同版本的固件和控制命令不能混用。

**安装 D435i 后，使用 [GROUND4 纯地面免建图操作说明](GROUND4.txt)**。统一用 `bash ground.sh help`。G4 支持 SBUS 和 USB 同时连接，停车切换控制权，D435i 实时避障，RViz 选点。实机需配套独立地面固件。模拟和手推预览均不使用履带输出。

## 历史版本

[CH11 履带接管说明](TAKEOVER.txt) 仅用于 RC3 和 SOLO3 台架固件。请勿把旧命令与 G4 混用。

后续章节是历史版本和规划预览。旧 [FOLD2 流程](FOLD.txt) 用原遥控器变形，兼容 track 命令。RC3 与 SOLO3 都不接收连续规划速度。

旧的 [LAB1 台架版](BENCH.txt) 仅供旧固件使用。下文第 3、4 节的 LAG1 诊断、拨杆授权和 usb-probe 与 FOLD2 不兼容。FOLD2 的标定自主入口另见 [FOLD.txt 第五节](FOLD.txt)。

Jetson 通过 USB 数据线连接飞控的 Type-C 口。D435i 接 Jetson 的另一个 USB 3 口。飞特舵机板仍接飞控。先验证通信和免建图定位，前两步保留原 CH11 固件，断开旋翼、履带和机构动力。

## 1. 更新工程，检查飞控心跳

已有仓库的 Jetson 执行以下命令。首次下载时用 `git clone https://github.com/tyberrice-coder/lan-air.git ~/lan-air` 代替第一行。

```bash
git -C ~/lan-air pull --ff-only
cd ~/lan-air/jetson/land-air
sudo apt install python3-pip python3-serial python3-lxml
/usr/bin/python3 -m pip install --user pymavlink==2.4.50
bash land.sh usb
```

先关闭占用该串口的 QGroundControl、MAVROS 等程序。看到 `PX4 HEARTBEAT OK` 后记录 sysid 和 MAVLink 版本。此命令只发伴随计算机心跳，不解锁、不切模式。后续专用协议需要 MAVLink 2。

### 没有安装 QGC 时检查遥控器

原版 CH11 和 FOLD2 都可以用下列命令。先拆桨，物理隔离旋翼、履带和折叠机构动力，飞控保持锁定。只接一块飞控，保留接收机正常供电，打开已对频的遥控器。关闭其他 USB 控制程序和 MAVLink 控制台。接收机电源要按原机接线核实，不能从 USB 心跳判断。

```bash
bash land.sh rc
```

此命令只请求标准遥测、读取 SYS_AUTOSTART，并在专用 USB 连接上打开临时 PX4 控制台执行固定的状态查询。它会关闭该 USB 上遗留的控制台会话，不发送解锁、参数写入、启动模块、模拟遥控或舵机命令。无需 ROS 和相机。

- `RC state: searching for signal` 表示接收机输入还没有锁定。先核对接收机供电、对频和信号连接。
- `found` 后核对 `rc_lost`、`rc_failsafe` 和 `signal_lost` 是否为 False，时间戳是否新鲜。仅有 RC_CHANNELS 原始值不能确认实时链路。FOLD2 还要求至少 8 通道。
- `listener land_air_status` 显示未知主题时，当前固件没有这个接口。原版 CH11 因此无法回应 `track status`。若显示尚未发布，核对机构模块是否运行。原 CH11 的 status 在运行时也可能没有文字输出。
- 这份定制源码仅在 SYS_AUTOSTART 为 4001 时自动启动机构模块。不要仅为了启动模块修改机型。若只收到标准遥测而无控制台结果，先查串口是否独占、固件是否支持 MAVLink Shell。

若未自动找到设备，用 `ls -l /dev/serial/by-id/` 确认对应串口。仅当它确实是 ttyACM0 时，执行 `bash land.sh usb /dev/ttyACM0`。权限、系统号、相机文件及参数见[详细说明](README.txt)。

## 2. 自检，手推验证定位和停车

沿用已有 ROS 2 Humble、OpenVINS、RealSense 和 `~/d435i_vio_runs/run-axwlfc2n/review40.yaml`。保留实测的 `imu → camera_link` 变换。新终端均先进入 `~/lan-air/jetson/land-air`。若缺少测试依赖，先执行以下安装命令。

```bash
sudo apt install python3-numpy python3-scipy python3-yaml python3-pytest g++
bash land.sh build
bash land.sh check
```

终端 A 运行 `bash land.sh sensors`。对准有纹理的静止场景，放稳，等到“定位就绪”再移动。不要同时运行旧的相机或建图脚本。

终端 B 运行 `bash land.sh mapless`。看到 `mapless shadow: ORIGIN READY` 后，当前车体中心为固定起点，车头为正 X，左侧为正 Y。这个模式只预览速度，不向飞控发履带指令。

终端 C 输入目标和查询命令。

```bash
bash land.sh target 1 0 0
bash land.sh status
```

显示 `READY` 后 30 秒内执行 `bash land.sh start`，立即沿直线缓慢手推 1 米，观察 `ARRIVED`。下一轮先停稳，用 `bash land.sh origin` 重设起点，再重复目标和启动命令。跟踪中放入前方障碍，看到 `FAULT` 或 `STOP` 时立即停止手推，核对 `/land_air/track_preview` 左右速度清零。随时可用 `bash land.sh stop` 取消。结束后在 B 按 Ctrl+C，在 A 按 q。

免建图模式直达相对目标，前方遇障会中止，无法主动绕障。若静止时定位持续外漂，先停止测试并重做定位，勿进入动力测试。

## 3. 旧版 LAG1 专用地面协议

原 CH11 没有本工程的履带接收接口。只有在匹配的地面诊断固件上、地面模块已运行且动力仍隔离时，才执行 `bash land.sh usb-probe`。此命令仅发送禁用零速请求。诊断版应返回 `USB STATUS OK`，随后拒绝许可并以非零状态退出。没有任何专用状态回报时，先查模块和协议，不要接动力。

## 4. 旧版 LAG1 标定流程

本目录只提供 Jetson 端和离线模拟测试。飞控固件单独准备。实测机体尺寸、相机安装姿态、履带速度换算和遥控授权开关，用单独配置保留实测值。默认 `calibrated: false` 禁止硬件控制。

标定版需先通过 `USB ZERO ACK OK`。固定地面构型、隔离旋翼动力、架空履带，准备独立急停。逐项验证左右方向、停车、接管、断线停车和重连不自启。回执不能证明履带实际停转。全部通过后在有人监护的平整空地做低速 1 米直线，再测转向和遇障停车。详见[详细说明第七、八节](README.txt)。
