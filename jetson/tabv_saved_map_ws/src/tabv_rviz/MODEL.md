# 机体模型与碰撞几何

本包使用 `robot_urdf.zip` 中的 `robot.urdf` 和十个二进制 STL。URDF 只调整了网格 URI，使 ROS 2 能从已安装的 `tabv_rviz` 包找到资源。质量和惯量保留 CAD 导出的值，十个刚体质量合计 **0.68166484 kg**。RViz 动画采用运动学积分；载荷、电池、Jetson、D435i 等是否已计入 CAD 质量仍应按实物核对。

| 部件与关节 | 演示采用的运动 |
|---|---|
| `base` | 自由移动的基座。ROS 的 `base_link` 与模型根 `base` 对齐。 |
| `joint1→link1`、`joint2→link2` | 两个 link 分别代表一整侧的机臂、履带和轮组，折叠轴为 +x 和 −x。定义展开 α=0、下折 α=−π/2，两个 URDF 关节的命令均为 −α。地面左右履带线速度用于计算纵向位移和偏航，网格无内部滚动自由度。 |
| `joint3→link3→link4/5` | 第三个可动关节绕 +y；本演示固定在 URDF 下限附近的 5°。link4/5 和 link3 的连接为固定关节。 |
| `joint6/7/8/9→link6/7/8/9` | 前两桨挂在 base，后两桨分别挂在 link5、link4，随 joint3。joint1/2 转动只改变侧臂位置。碰撞计算始终包含四个桨盘的旋转扫掠，无须逐叶片渲染。 |

以上是模型内的关节语义。机上舵机零点、机械展开端点以及实际旋翼是否随折叠侧臂移动，均以实物为准。

**资源来源核对。** 本版本源包 SHA-256 为 `81bb3e63faf50b13902986ae855f990e7e1258d04d3a249046933afef3e724cf`，原始 `robot.urdf` 的 SHA-256 为 `2ac455011e2eb5fc03a5f01876e09b4f6a29cccc79bdf7e1ee0de2dd597ed982`。包内的十组 visual 和 collision 分别引用同一份对应的 STL，颜色来自 URDF 的逐 link RGBA。工程保留这些材质和每个原始 STL 的三角面。

## 尺寸和高度

按 `robot.urdf` 的米制坐标计算，五度的 joint3 和零偏航下，**整机碰撞包络长约 0.354 m，折叠宽约 0.310 m，展开宽约 0.385 m**。这解释了默认 0.340 m 净宽门口为何可以区分形态。桨盘也占横向净空，仅按履带宽度判断会高估通行能力。

`base_height(alpha)` 返回当前构型的最低包络点贴平地时的基座原点高度。折叠约 0.12358 m，展开约 0.04948 m。轨迹沿地移动时记录 `z=0`。地面原地变形时 `base_world_z` 按 α 更新显示高度；空中原地变形时保持基座高度不变，飞行和起降的基座高度统一为折叠贴地基准加轨迹 z。0.3 m 触发高度指自折叠贴地姿态起的升高量。各角度下的几何贴地只描述平面显示，不模拟地面反力、滑移、脱带或倾覆。MT-06、EKF 和舵机串口属于实机链路，本包只发布 ROS 演示数据。

## 碰撞计算

启动时在 ROS 的模型描述中加一个无惯量的固定父坐标系 `base_link`，与 CAD 根 `base` 重合。这样 robot_state_publisher 可以保留 CAD 基体的惯量并发布该固定变换；原 URDF 文件本身保留 CAD 根。

1. 基体、推力架及两个固定连接件按 joint3 的 FK 变换并包进一个盒。两侧分别从碰撞 STL 的 y–z 投影取凸包，按铰链旋转，每侧单独形成保守盒。
2. 四个桨叶以各自实际 URDF 轴扫过一周，根据顶点计算全周的 z 极值及水平半径。把圆盘投影包入矩形，再与基体和两侧的盒共同检查；模型在斜向穿窄缝时可能因此拒绝一条实际可行的路径。
3. 对每个轨迹采样，先试整车外包盒，再试各部件与三维轴对齐障碍盒。地图边界限制完整足迹。碰撞评估范围是已给定地图障碍和几何模型，不含机体自碰、感知误差、飞行滚转俯仰以及接触力。靠近极限净空的实机轨迹仍需验证。
4. 地面原地变形使用 `ground_morph_clear` 检查完整角区间。每个子区间的中点包络按“臂上最大半径 × 半步角”留出运动范围，竖向再覆盖贴地基准的变化。普通行驶和飞行路径按规划器的时空间隔离散检查。

## 更换模型及重建

以下命令从工作区的 `src/tabv_rviz` 目录运行，使用 Python 3.10 或更新版本。工具只需 Python 标准库。

1. 将新描述放入 `urdf/robot.urdf`，二进制 STL 放入 `meshes/`，将 URI 写成 `package://tabv_rviz/meshes/名称.stl`。检查网格单位、collision 局部原点和 joint 轴。生成器读取 collision 和 mesh scale。
2. 保留原拓扑时，执行以下命令生成并校验 `tabv_rviz/model_geometry.py`。

```bash
python3 tools/build_envelopes.py
python3 tools/build_envelopes.py --check --validate
```

第二条命令重新计算并比对系数，然后在 3 种折叠角、2 种航向和 3 种桨角下，按 URDF 变换实际 STL 顶点，逐一检验 180 个刚体姿态是否落入运行时包络。下面这段回归会逐个检查三个演示场景的轨迹采样。

```bash
python3 - <<'PY'
from tabv_rviz.model import Config, collision_free, load_world
from tabv_rviz.planner import plan
for scene in ('open', 'detour', 'gate_wall'):
    world, start, goal = load_world(scene)
    samples = plan(world, start, goal, Config())
    print(scene, len(samples), all(collision_free(world, s, Config()) for s in samples))
PY
```

3. 若 link 被重命名、臂轴发生变化或第三关节需要随时间运动，先适配 `tools/build_envelopes.py` 的关节树和 `tabv_rviz/model.py` 的 FK/包络，再同步 `demo_node.py` 的 JointState 名称。更换网格后重新核对门宽与折叠端点对当前机器人是否还有区分作用。
4. 回到工作区根目录执行 `colcon build --symlink-install --packages-select tabv_rviz`，再执行 `source install/setup.bash` 并重新启动 RViz。保留原 ZIP 可对照惯量和网格。

