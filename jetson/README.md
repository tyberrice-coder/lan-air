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

## 终端一　启动建图

从相机驱动和建图节点都已退出的状态启动。把相机放在平稳处，正对带纹理的静止物体，运行

```bash
bash ~/lan-air/jetson/handheld.sh start
```

从 OpenVINS 显示 `successful initialization` 开始，按本机实测再静置约 15 秒。保持终端运行，等待脚本提示可以扫描。在原 RViz 使用固定坐标系 `global`，用 **Add → By topic → /occupied_cells_vis_array → MarkerArray** 显示体素。扫描起终点、通道和需要规划的障碍物，注意扫到地面及障碍物两侧。

## 终端二　保存地图并启动规划器

建图进程保持运行，在第二个终端保存。第一条命令将刚保存的地图绝对路径放到当前终端的 `mapfile` 变量。

```bash
mapfile=$(bash ~/lan-air/jetson/handheld.sh save)
ls -lh "$mapfile"
```

确认保存成功后可回到终端一按 Ctrl+C 结束建图。在终端二继续

```bash
source ~/lan-air/jetson/tabv_saved_map_ws/install/setup.bash
ros2 launch tabv_rviz saved_map.launch.py map_file:="$mapfile"
```

在新 RViz 依次使用 **Publish Point** 点地面顶面、**2D Pose Estimate** 设置起点和朝向、**2D Goal Pose** 设置终点和朝向。紫线为原始搜索路径，青线为优化轨迹。地面支撑和机体周围的空间都需要被相机观测到。[规划器操作与结果说明](tabv_saved_map_ws/JETSON.md)

以后重新打开某张地图时，直接把 `map_file` 指向该文件的完整路径。单独用 OctoVis 查看文件可执行 `bash ~/lan-air/jetson/handheld.sh view "$mapfile"`。
