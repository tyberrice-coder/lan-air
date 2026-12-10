# Jetson 手持建图与 TABV 路径规划

适用于已跑通 D435i、ROS 2 Humble、OpenVINS 和 OctoMap 的 Jetson。脚本沿用 RSUSB 库、`run-axwlfc2n` 配置和这台相机实测的 `imu → camera_link` 静态变换。规划器的源码、URDF、碰撞模型和 RViz 配置在 [tabv_saved_map_ws](tabv_saved_map_ws) 中。

## 获取代码

第一次在 Jetson 终端运行

```bash
git clone --depth 1 https://github.com/tyberrice-coder/lan-air.git ~/lan-air
```

如果已经克隆过这个仓库，在现有目录拉取更新

```bash
git -C ~/lan-air pull --ff-only
```

## 编译规划器

首次使用或更新规划器源码后执行

```bash
source /opt/ros/humble/setup.bash
cd ~/lan-air/jetson/tabv_saved_map_ws
colcon build --symlink-install --packages-select tabv_rviz
```

规划器使用 NumPy、SciPy 和 NLopt。缺少这些依赖时运行 `sudo apt install python3-numpy python3-scipy python3-nlopt`。

## 在一个终端建图、保存和停止

从相机驱动和建图节点都已退出的状态启动。把相机放在平稳处，正对带纹理的静止物体，运行

```bash
bash ~/lan-air/jetson/handheld.sh start
```

从 OpenVINS 显示 `successful initialization` 开始，按本机实测再静置约 15 秒。保持终端运行，等待脚本提示可以扫描。在原 RViz 使用固定坐标系 `global`，用 **Add → By topic → /occupied_cells_vis_array → MarkerArray** 显示体素。扫描起终点、通道和需要规划的障碍物，注意扫到地面及障碍物两侧。

需要操作时先点击运行脚本的终端。看到可以扫描的提示后，使用以下按键，不用按回车。

| 按键 | 作用 |
| --- | --- |
| `s` | 保存一份地图，打印完整路径和大小，然后继续建图。 |
| `Ctrl+C` | 先保存当前地图，成功后关闭本次建图的全部节点，返回命令提示符。 |
| `q` | 直接结束本次建图。发生漂移时可用，之前按 `s` 保存的文件仍可使用。 |

OctoMap 启动前，按 `Ctrl+C` 或 `q` 会直接结束。在交互终端保存失败（例如还没有占用体素）时，脚本会提示继续扫描后按 `s` 重试，或按 `q` 退出。地图保存在 `~/room-时间戳.bt`。

若原终端已退出但建图节点还有残留，可在命令提示符运行以下命令。它停止当前 ROS 域内可确认属于该脚本的进程。手动启动或另一台机器上的节点需要在各自的启动终端结束。

```bash
bash ~/lan-air/jetson/handheld.sh stop
```

## 用保存的地图规划

建图结束后，同一终端输入以下命令。第二行会提示输入地图路径，把刚才保存时打印的完整路径填进去。

```bash
source ~/lan-air/jetson/tabv_saved_map_ws/install/setup.bash
read -r -p '地图完整路径：' mapfile
ros2 launch tabv_rviz saved_map.launch.py map_file:="$mapfile"
```

在新 RViz 依次使用 **Publish Point** 点地面顶面、**2D Pose Estimate** 设置起点和朝向、**2D Goal Pose** 设置终点和朝向。紫线为原始搜索路径，青线为优化轨迹。地面支撑和机体周围的空间都需要被相机观测到。[规划器操作与结果说明](tabv_saved_map_ws/JETSON.md)

以后重新打开某张地图时，直接把 `map_file` 指向该文件的完整路径。单独用 OctoVis 查看文件可执行 `bash ~/lan-air/jetson/handheld.sh view "$mapfile"`。
