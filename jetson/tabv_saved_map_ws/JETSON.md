# 在 Jetson 的手持 OctoMap 上做 TABV 路径规划

输入是一份用 OpenVINS 的 `global` 坐标系建成的二进制 OcTree 地图（`.bt`）。使用原来的相机、OpenVINS 和 `imu → camera_link` 三个终端建图，沿用已经验证的点云与 OctoMap 保存命令。完成保存后，可以关闭建图终端。离线规划只需要地图文件。

## 建图时要扫哪些区域

选一个平整、单层的区域。先扫清起点、终点以及两者之间的地面，再从几个角度观察障碍两侧的通道。如果要验证飞越，同时扫到障碍上方、起降区域和落地后的地面。地图里的深度射线提供已知自由空间，地面回波提供支撑证据。只扫墙面或桌面可能拍出很清楚的障碍轮廓，却缺少能供履带通行的地面。

## 在 Jetson 上安装一次

拉取仓库后，在 Jetson 终端逐行执行

```bash
cd ~/lan-air/jetson/tabv_saved_map_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select tabv_rviz
source install/setup.bash
```

已有完整源码工作区时，也可以直接在含 `src/tabv_rviz` 的工作区中执行后三行。若缺少 Python 依赖，安装 `sudo apt install python3-numpy python3-scipy python3-nlopt`。Jetson 端沿用建图时的 ROS 2 Humble、RViz 和 `octomap_server`。

## 规划

新地图保存完成后，在设置过 `mapfile` 的那个保存终端执行：

```bash
source ~/lan-air/jetson/tabv_saved_map_ws/install/setup.bash
ls -lh "$mapfile"
ros2 launch tabv_rviz saved_map.launch.py map_file:="$mapfile"
```

在另开的终端里，需要重新加载上述工作区环境，并把地图的完整路径传给启动命令。用已保存的第一张地图举例：

```bash
ros2 launch tabv_rviz saved_map.launch.py map_file:="$HOME/room-1796746839.bt"
```

1. 在打开的 RViz 中保持固定坐标系 `global` 和俯视视角。选 **Publish Point**，点一块实际地面体素的顶面。手持建图的世界原点通常在初始 IMU 附近，地面高度可以是负值。若上方有遮挡物，请选同层的另一块可见地面。
2. 用 **2D Pose Estimate** 在地面上按下并拖动，指定起点和车头朝向。再用 **2D Goal Pose** 指定终点和最终朝向。尽量把点设在已扫描通道的中间。
3. 紫线是原始搜索结果，青线是带时间的优化轨迹，路径旁的文字标出规划的模式。换起点或目标会清除旧路线并重新计算。重新选另一层地面会重置两个端点。

已知实测地面高度时，可在启动命令末尾加 `floor_z:=-0.80`（请填本次地图的实际米数）。俯视工具取全局 XY，规划器把地面设为内部零高度，再把路径中的机体参考点转换回 `global`。同一图上的规划无需重新启动 VIO。另一轮 OpenVINS 初始化后的 `global` 与旧地图对齐，是实机实时跟踪时的单独步骤。

规划使用的栅格覆盖地图包围盒，包括其中的未知区域。默认最多分配 400 万个体素，给 Jetson 的碰撞查询和距离场预留工作内存。超过上限时会显示所需的格数。可使用更粗的建图分辨率；在有足够内存的机器上也可用启动参数 `max_map_cells` 调高上限。

查看最近一次规划结果，在另一个已加载 ROS 环境的终端运行：

```bash
ros2 topic echo /planner/tabv_stats --field data --once --qos-durability transient_local
```

`ready` 表示路径已到达所选目标及朝向。结果包括搜索段数、总时长和每段模式对应的轨迹采样下标、时间与构型角（弧度）。`no route` 会给出原因。起点或终点被拒绝时，先看地面高度、履带下方的支撑证据和机体周围的自由空间。扫描不足时补扫并保存，再用新文件启动。搜索有预算限制，一次失败也可能是未在预算内找到整条路。

## 与原工程的关系

使用现有的差速运动原语、面向运动方向的机头约束、陆空搜索、构型转换与 B 样条优化。对较远的目标按预测距离分段计算，拼成一条完整路线。对保存的地图，未知体素和边界外空间阻止通行，地面行驶及起降需有支撑。适用范围为单一水平地面上的三维避障，台阶、坡道和多层地面需要单独的地形模型。

规划输出沿用 `/planner/global_path`（原始搜索）与 `/planner/path`（带时间的机体参考点）。`/planner/tabv_stats` 记录阶段和构型计划。原工程在需要飞越时先以折叠构型起飞至默认相对高度 0.30 m，再展开，返程在交接高度折叠后着陆。这是当前模型的运动顺序。此入口用于路线预览；实机飞控跟踪、舵机指令和到位反馈属于后续执行接口。
