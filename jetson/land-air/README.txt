land-air  |  Jetson 纯地面自主规划与履带接口
原版地面档起转值观测与可调幅值点动请读 CH11-USB3.txt，配 CH11-USB3 固件，运行 bash ch11.sh help。
USB2 兼容原固定幅值 200，仅 USB3 提供 meter 和 --speed。先拆桨、隔离旋翼动力、固定机身、架空履带并准备独立急停。
保留原版遥控和飞行功能、履带读回、1 秒点动与交接请读 CH11-USB2.txt，配 CH11-USB2 固件，运行 bash ch11.sh help。
USB1 仅兼容诊断和撤销。新版 stop 禁止 Jetson 再申请，enable 恢复申请资格。
旧版独立点动请读 JOG4.txt，仅配 CH11-JOG4 固件，运行 bash jog.sh help。
安装相机后自主导航请读 GROUND4.txt，配 CH11-GROUND4 固件，运行 bash ground.sh help。
以下命令属于历史版本。TAKEOVER.txt 仅适用于 RC3、SOLO3 台架。
以下是旧版和规划预览说明。仅使用旧 FOLD2 固件时请读 FOLD.txt。
本文旧版 USB 协议、拨杆授权、usb-probe 和 LAB1 台架说明均不适用 FOLD2。
通信方式  Jetson USB 主机口 → 数据线 → 飞控 Type-C。USB CDC + MAVLink 2，原飞特串口保持独立。
适用环境  Ubuntu 22.04 / ROS 2 Humble / Jetson / D435i / OpenVINS / MT06-CH11 定制 PX4

一  这版可以运行到哪一步

首次地面测试可直接免建图。先按第三、四节构建并检查相机，再按第四节末尾“免建图手推测试”运行。第五、六节仅供需要按已知障碍绕行的地图模式使用。

Jetson 结合实时定位计算左右履带速度。默认 shadow 模式只在 Jetson 输出预览，连上飞控也不会创建履带命令发布器。可以手推底盘验证转向、停车指令和到点判断。现有飞控可以先做只读联通。地面首测不需要飞行 Offboard、飞行解锁或形态转换。

先检查 USB 通信，再接入地面控制。原 CH11 可用 usb 命令收发心跳。它没有履带速度的 USB 接收接口，收到心跳只表明通信链路建立。
这个目录提供 Jetson 工程。飞控端需单独构建仅适用于固定地面机构的 CH11 补丁，默认诊断版不写舵机。它在独立源码副本中替换 air_ground_vehicle 的执行循环。原来通过遥控切换飞行、变形、直立和顶面等动作的路径在该测试版中停用。不得用于飞行。保留原始固件和参数备份。
如果只想测试 USB，第三节拉取并装好依赖后直接执行 bash land.sh usb。无需开启相机或编译 ROS 工程。

二  运行逻辑和代码位置

D435i USB → Jetson 双目与 IMU → OpenVINS 位姿 → 按相机安装外参换算车体中心
免建图    首次定位建立起点 → 输入相对于固定起点的目标 → 直接线段 → 转向、前进、对准最终航向
有地图    对齐 .bt 地图 → 输入地图目标 → 地面 A* → 逐段检查并跟踪
两种模式  实时车体位置、车头朝向和本段目标 → 计算左右履带速度
D435i 深度 + 双目匹配 + IMU + VIO 时效、协方差和姿态 → 判断能否继续执行
Jetson → USB MAVLink 2 TUNNEL → PX4 地面授权和限时命令 → 飞特舵机控制板 → 两侧履带
MT-06 → 保留原有下视测距链路 → PX4。下视距离不能代替前方障碍观测。

jetson_ws/src/land_air_ground/land_air_ground/ 内的代码
  ground_map.py          从原规划器复用 OctoMap 二进制读取，投影到指定平面，检查地面支撑和整车高度范围内的空闲层。
                         以车体外接圆和余量膨胀障碍，未知区域禁止通过。只搜地面八邻域，禁止斜穿墙角。
  inspect_map.py         检查候选地面和最大连通区。只分配 XY 网格，避免按整个三维包围盒申请内存。
  control.py             起点和地图坐标变换、分段跟踪、最终航向、指令限速。
  sensors.py             在校正后的双目图上检查有纹理且分布足够的同名点。利用深度内参和 TF 在车体系检查前方停车区域。
  vio_interlock.py       定位超时、位移跳变、方差异常和双目匹配中断时锁定。
  node.py                20 Hz 管理状态和预览，目标仅触发规划。收到独立 start 后才跟踪。
  usb_mavlink.py         USB 心跳发现、状态回执、地面速度下发、拔线处理。
  bridge.py              两套传输共用会话、序号及回执检查。保留之前的 DDS 适配器供旧工程使用。
  operator_cli.py        发送原点重设、地图对齐、目标、启动、停止和状态查询。

只在有人监护、单层平整、无落差、清空旋转范围的场地测试。免建图模式无法判断整条路是否可通行，只检查当前前方停车区域。前向相机有近距离、侧后方和低矮障碍盲区。两种模式遇到前方障碍都会中止路线，均不会自动绕开临时障碍。无需启动旧的 saved_map.launch.py。两套程序共用部分话题，请单独运行。

三  从 GitHub 更新、构建和自检

已有 ~/lan-air 的 Jetson 执行
  git -C ~/lan-air pull --ff-only

若未下载过这个仓库，只需首次执行
  git clone https://github.com/tyberrice-coder/lan-air.git ~/lan-air

Jetson 终端逐行执行
  cd ~/lan-air/jetson/land-air
  sudo apt install python3-pip python3-serial python3-lxml
  /usr/bin/python3 -m pip install --user pymavlink==2.4.50
  bash land.sh usb

看到 PX4 HEARTBEAT OK 表示识别成功。若自动识别失败，见第七节。需要继续定位和规划时再构建。
  bash land.sh build
  bash land.sh check

前提是现有 Humble、colcon、tf2_ros、OpenVINS 和 RealSense 已安装。测试还使用 pytest。安装 g++ 可运行跨语言通信测试。未安装 USB 依赖时相应测试会跳过。若系统缺 Python 依赖，可执行
  sudo apt install python3-numpy python3-scipy python3-yaml python3-pytest

check 运行于本机测试域 87，包含模拟双目、深度、VIO、规划、启动、遇障停车及接口状态测试。选择空闲域运行，避免同域有其他实机节点。可以执行 LAND_TEST_DOMAIN=88 bash land.sh check 更换测试域。测试地图只用于离线自检。检查安装入口可执行
  bash land.sh inspect jetson_ws/src/land_air_ground/test/data/liboctomap_flat_room.bt 0

四  相机和地面参数

沿用原 Jetson 的驱动、USB 库和 OpenVINS 工作区。检查已验证的配置文件及其相对依赖
  cd ~/d435i_vio_runs/run-axwlfc2n
  ls -l review40.yaml cameras.yaml imu.yaml
  grep track_frequency review40.yaml

若只存在经过验证的 estimator.yaml，可在该目录用下列命令生成缺少的副本。只在 review40.yaml 尚不存在时运行，完成后再次检查输出。
  test -e review40.yaml || sed -E 's/^track_frequency:.*/track_frequency: 40.0/' estimator.yaml > review40.yaml
  grep track_frequency review40.yaml

40 Hz 是跟踪频率上限。本机历史双目约 30 帧/秒。相机启动沿用两路红外、深度、陀螺仪、加速度计和 unite_imu_method:=2，加载 ~/d435i_rusb/build-rsusb/Release。原静态 TF 为 imu → camera_link，平移 [-0.00552, 0.00510, 0.01174] m，四元数 xyzw [0.5, -0.5, 0.5, 0.5]。传感器脚本已经发布该 TF。

编辑 ~/lan-air/jetson/land-air/jetson_ws/src/land_air_ground/config/ground.yaml
  camera_xyz_m 和 camera_rpy_deg 表示 camera_link 在车体坐标中的位置和姿态。车体原点取两履带接地面中心，前 x、左 y、上 z。用安装实测值，勿把光学帧的 90 度旋转重复写入。 
  radius_m 取地面构型所有外缘到车体中心的最大平面距离，height_m 含所有突出部件。track_width_m 按转弯实测修正。margin_m 计入定位误差、地面打滑及余量。
  stop_clearance_m 按最差通信延迟、制动距离和余量设置；深度检查以半径加该距离作为前向门限。
  示例值供手推调试使用。calibrated 默认 false，硬件模式会拒绝此配置。可用 LAND_CONFIG 指向单独的实测 YAML。

四附  免建图手推测试（首选）

无需建图或加载 .bt，无需输入地面高度或 align。先隔离动力。让相机朝向有纹理的静止场景，车体放稳。只使用 sensors，不要同时运行 mapping、旧相机或另一套 OpenVINS。

终端 A  等“定位就绪”，保持本终端运行。启动脚本已包含初始化后约 15 秒的静置时间。
  bash ~/lan-air/jetson/land-air/land.sh sensors

终端 B  确认车头仍指向试验直线，启动免建图预览，等待 mapless shadow: ORIGIN READY。
  bash ~/lan-air/jetson/land-air/land.sh mapless

定位和传感器首次就绪时，车体中心为 (0,0)，当时车头为正 X，左方为正 Y，逆时针角度为正。这个坐标系叫 land_air_start。每个 target 的三个数字依次表示相对于该固定原点的 X 米、Y 米和终点航向度。重发 1 0 0 仍指向最初的同一点。目标没有绝对地理含义。RViz 的 0.5 米参考网格只表示尺度。

终端 C  先发正前方 1 米的目标。核对状态显示 READY，再在 30 秒内执行 start。
  cd ~/lan-air/jetson/land-air
  bash land.sh target 1 0 0
  bash land.sh status
  bash land.sh start

车不会自行转动。手推底盘缓慢靠近 1 米标记，观察终端 B 是否显示 ARRIVED。下一轮先停稳，执行 bash land.sh origin 重设起点，再重复 target、status、start。跟踪期间用泡沫板从前方进入检测区验证 STOP 或 FAULT。看到停止指令时手推人员也要停下。需要随时取消任务时，在终端 C 执行
  bash land.sh stop

可选终端 D  显示车体箭头和直线。也可用 2D Goal Pose 选择终点和方向，仍需单独 start。
  bash ~/lan-air/jetson/land-air/land.sh rviz-mapless

可选终端 E  查看两侧速度预览。x 为左侧，y 为右侧，单位 m/s。
  source /opt/ros/humble/setup.bash
  ros2 topic echo /land_air/track_preview

定位失效、障碍或深度缺失后，先停稳、移走遮挡、检查定位。若已漂移先重新初始化 OpenVINS。恢复后在终端 C 执行下列命令，以当前车体位置和朝向重设原点。确认 ORIGIN READY 后重新给 target 并 start。旧目标不会自动恢复。
  bash land.sh origin

正常到达或手动 stop 保留原点。若目标相对于新车头，先在停车状态执行 origin。结束时按 stop → 终端 B 按 Ctrl+C → 终端 A 按 q 的顺序退出。感知残留时可用 bash land.sh sensors-stop。

五  可选的地图模式，保存地图和检查地面

已有合格场地地图可跳过重新建图。若需要重新建图，停掉同域的旧感知和 OctoMap 后运行
  cd ~/lan-air/jetson/land-air
  bash land.sh mapping

用有纹理的静止场景初始化，等待脚本提示后再移动。缓慢扫到地面、障碍边缘以及车体高度内的空间。按 s 保存并继续，Ctrl+C 保存并结束，q 结束且不再保存。等待提示符返回。出现过明显漂移的长尾地图只适合复盘。

检查新的 .bt。输入上一步打印的绝对路径，例如 /home/admin/room-数字.bt
  ls -lh ~/room-*.bt
  read -r -p 'Map file: ' MAPFILE
  bash land.sh inspect "$MAPFILE"

inspect 默认按占用面面积检查最多十个高度。桌面、天花板也可能入选。结合手持建图原点、实测地面位置和地图形状，确认实际地面上表面的 Z 值。可直接检查指定高度，保留 MAPFILE 与 FLOOR_Z 供下一步同一终端使用。
  read -r -p 'Floor Z (m): ' FLOOR_Z
  bash land.sh inspect "$MAPFILE" "$FLOOR_Z"

若显示 No supported ground，先核对地面高度、车体尺寸和地图的空闲层，再补扫。参考点只表示在连通区内，实际车辆坐标需从实物和地图对应标记获得。地图 XY 与建图时的 global 数值一致，RViz 平面以所选地面为零高度。

六  可选的地图模式，先不接履带动力跑 shadow

终端 A 启动传感器。启动前保证同一 ROS 域没有另一套相机、OpenVINS 或实时 OctoMap。
  cd ~/lan-air/jetson/land-air
  bash land.sh sensors

初始化后继续静置约 15 秒，等“定位就绪”。若 IMU 无数据，先确认驱动终端是否还在运行并检查 ~/.ros/handheld/ 的本次日志。原先出现过 IMU 停发，结束驱动后重新插拔相机可再测。

终端 B 沿用第五节输入地图的终端
  cd ~/lan-air/jetson/land-air
  bash land.sh shadow "$MAPFILE" "$FLOOR_Z"

终端 C 可选打开 RViz，观察白色可行区、路径和车体箭头
  cd ~/lan-air/jetson/land-air
  bash land.sh rviz

终端 D 先检查状态。看到 sensors ready 后，将车放在已知地面标记。下例仅适用于起点是地图 (0,0)、车头朝地图正 X、目标是 (1,0) 的场地。三个数依次为地图 X、Y（米）和航向（度），逆时针为正。按实测替换。
  cd ~/lan-air/jetson/land-air
  bash land.sh status
  bash land.sh align 0 0 0
  bash land.sh goal 1 0 0
  bash land.sh status

也可在 RViz 通过 2D Goal Pose 选择终点与方向。确认终端 B 显示 READY，起点未移动，30 秒内执行
  bash land.sh start

在原地观察或手推底盘。预览 x 为左履带 m/s，y 为右履带 m/s，正值均表示向前。先检查直行同向，再检查向左转时右侧更快。按 Ctrl+C 结束预览命令。
  source /opt/ros/humble/setup.bash
  ros2 topic echo /land_air/track_preview

随时清空路线
  bash land.sh stop

stop 撤销跟踪并发出禁用请求。检查实物停止状态，切勿用服务返回值代替实测。到达或停止后再次给目标并 start。定位失效后先恢复传感器与原点对齐，再重新 align、goal、start。换目标会清除原路线并要求重新启动。结束时先 stop，再结束 B 和 A。感知残留时可以执行 bash land.sh sensors-stop。

七  USB 连接与飞控联调

1. 首次只验证 USB。运动部件断电。Jetson USB 主机口用支持数据的线接飞控 Type-C。D435i 用另外一个 USB 3 口。不要把飞控的 /dev/ttyS0 接到 Jetson，该口仍供飞特使用。退出占用同一 USB 口的 QGroundControl、MAVROS 和串口监视器。
  cd ~/lan-air/jetson/land-air
  bash land.sh usb

该命令每秒发一帧机载计算机心跳，最多等待约 9 秒，仅检查来自 PX4 自动驾驶仪的心跳。不会发解锁、改模式或履带消息。自动查找唯一 VID:PID 为 3162:0050 的设备。需要核实时执行
  lsusb
  ls -l /dev/serial/by-id/
  ls /dev/ttyACM*

若有多块板，确认设备后在当前终端指定实际路径，下例仅供参考
  export LAND_USB_DEV=/dev/ttyACM0
  bash land.sh usb

默认飞控系统号 1、组件号 1。若打印不同 sysid，先核对 MAV_SYS_ID，再用 export LAND_SYSID=实际编号。Jetson 使用系统号 42、组件号 191。设备权限不足时检查 groups 和设备属组。Ubuntu 通常可执行 sudo usermod -aG dialout "$USER" 后注销再登录。不要用 sudo 启动 ROS 工程。
USB 模式不需要 MicroXRCEAgent、px4_msgs 或更改 UXRCE_DDS_CFG，不占用 TELEM2。MAVLink 1 可检查心跳，履带协议要求 MAVLink 2。通信正常也不表示已接入履带。

2. 在 CH11 独立源码副本中编译匹配本协议的地面诊断版（飞控工程单独提供），确认测试台架、板型和已备份原固件。默认不写任何舵机。确认 PX4 控制台的 air_ground_vehicle status。原启动脚本只在 SYS_AUTOSTART=4001 时自动启动该模块。不要为了开模块直接更改机型。使用诊断版，在 Jetson 执行
  bash land.sh usb-probe

该命令只发禁用零速探测。看到 USB STATUS OK 表明专用接口已回报状态。诊断版会明确拒绝驱动许可并以非零状态结束。只有实测参数版获得全部许可后才可能返回 USB ZERO ACK OK。原固件只回应心跳。探测命令与运行中的控制器不能共用一个 USB 口。

3. 动力测试前须核实两侧舵机处在轮式模式，固定地面构型，物理隔离旋翼动力，准备独立硬件急停，履带架空。按飞控地面版本的配置确认实际授权开关、两侧速度换算和接管。用实际车辆参数副本设置 calibrated: true，保持默认文件为 false。终端 A 运行 sensors，结束旧的 shadow。终端 B 在已配置正确设备的环境中运行
  cd ~/lan-air/jetson/land-air
  export LAND_CONFIG="$HOME/ground-measured.yaml"
  bash land.sh mapless usb

免建图按第四节的 target、status、start、stop 操作。USB 模式下 start 可以驱动履带。直线首测先用 shadow 手推，架空时注意 2 秒无进展保护。测试时看实际停止动作与回执。若需要使用已有地图，按第五节定义 MAPFILE 和 FLOOR_Z，将启动命令换为
  bash land.sh usb-map "$MAPFILE" "$FLOOR_Z"

异常后立即人工停机。USB 拔出、飞控重启或时钟倒退后结束 B，检查硬件，必要时重新定位，重启 B 并重新发目标。不会自动恢复运动。保留的 mapless px4、px4 和 agent 入口属于旧 DDS 方案，不用于本 USB 飞控补丁。

八  现场验收记录

第一轮手推。检查车体箭头和实际前进、左右转一致，原地重启定位后能重新对齐。模拟遮挡、相机抬头或传感器停发，检查 FAULT 或 STOP 及预览清零。双目几何匹配只能反映画面是否有可匹配内容，不能证明 OpenVINS 已接受视觉更新。持续缓慢外漂仍可能通过检查。
第二轮架空。检查两侧单独方向、零速、遥控接管、断开 Jetson 后的本地停车。检查板上确实收到了新命令，分别记录请求、回执和实际动作。恢复连接后不得自动恢复旧轨迹。
第三轮落地。先跑 1 m 直线，测终点、偏航和停车距离，再试转弯和一块障碍。遮挡、失联先在架空测试通过后再在空旷区复测。每次记录地图名、标定文件、固件版本、路线、最大横向误差、最小净空、终点误差和停车原因。以地面标记或独立观察相机作对照。

回放或录制使用的主要话题
  /ov_msckf/poseimu              OpenVINS 的 global → imu 位姿
  /land_air/map                  仅地图模式发布，白色可通行
  /land_air/target               免建图目标，固定起点坐标系 land_air_start
  /land_air/base_pose            免建图用 land_air_start，地图模式用 map
  /planner/path                  本工程生成的地面路线
  /land_air/track_preview         左右履带计算值，不代表实测速率
  /land_air/status               当前运行状态和停止原因
  /land_air/usb_status           USB 控制模式的握手进度和故障原因
  USB 状态经 MAVLink 返回。速度预览不能证明驱动器已经执行命令。
  仅旧 DDS 模式使用 /fmu/in/track_setpoint、/fmu/out/mechanism_status。

工程入口
  bash land.sh help
  测试目录中的 usb_peer 只模拟协议，不能刷入飞控。
