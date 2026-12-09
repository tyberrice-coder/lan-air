#!/usr/bin/env bash
# Jetson / ROS 2 Humble. Command lines from D435i手持建图命令.txt.
set -e

usage() {
    echo '用法：bash handheld.sh start | save | view 地图.bt'
}

fail() { echo "错误：$*" >&2; exit 1; }

start_camera() {
    export LD_LIBRARY_PATH="$HOME/d435i_rusb/build-rsusb/Release:$LD_LIBRARY_PATH"
    exec ros2 launch realsense2_camera rs_launch.py enable_color:=false enable_depth:=true enable_infra1:=true enable_infra2:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2
}

start_vio() {
    source ~/openvins_ws/install/setup.bash
    cd ~/d435i_vio_runs/run-axwlfc2n
    exec ros2 launch ov_msckf subscribe.launch.py config_path:="$PWD/estimator.yaml" rviz_enable:=true
}

# Bash job control gives each background command its own process group, including
# any nodes started by ros2 launch. Close the lock descriptor in every child.
start_node() {
    local name=$1
    shift
    "$@" 9>&- </dev/null >"$log_dir/$name.log" 2>&1 &
    node_pids+=("$!")
    node_names+=("$name")
}

check_nodes() {
    local i
    for i in "${!node_pids[@]}"; do
        if ! kill -0 "${node_pids[i]}" 2>/dev/null; then
            tail -n 10 "$log_dir/${node_names[i]}.log" >&2
            fail "${node_names[i]} 已退出。完整日志：$log_dir/${node_names[i]}.log"
        fi
    done
}

cleanup() {
    local groups=("${node_pids[@]}") pid running attempt signal
    trap - EXIT
    trap '' INT TERM HUP
    if [[ -n $probe_pid ]]; then groups+=("$probe_pid"); fi
    echo '正在关闭本次建图，请等终端返回命令提示符。' >&2
    # Humble's ros2 launch runs its normal shutdown handlers on SIGINT.
    for signal in INT TERM; do
        for pid in "${groups[@]}"; do kill -s "$signal" -- "-$pid" 2>/dev/null || true; done
        for ((attempt=0; attempt<50; attempt++)); do
            running=no
            for pid in "${groups[@]}"; do
                if kill -0 -- "-$pid" 2>/dev/null; then running=yes; break; fi
            done
            [[ $running == yes ]] || break 2
            sleep .2
        done
    done
    for pid in "${groups[@]}"; do
        kill -KILL -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
}

wait_header() {
    local name=$1 topic=$2 deadline=$((SECONDS+$3)) expect_frame=${4:-}
    local file="$log_dir/$name-header.log"
    while (( SECONDS < deadline )); do
        check_nodes
        if [[ $name == pose && -z $initialized_at ]] && grep -qi 'successful initialization' "$log_dir/vio.log"; then
            initialized_at=$SECONDS
            echo 'OpenVINS 初始化成功，继续静置约 15 秒。'
        fi
        if [[ -z $probe_pid ]]; then
            ros2 topic echo "$topic" --field header --once --qos-profile sensor_data 9>&- >"$file" 2>&1 &
            probe_pid=$!
        elif ! kill -0 "$probe_pid" 2>/dev/null; then
            if wait "$probe_pid" && grep -q 'frame_id:' "$file"; then
                probe_pid=''
                if [[ -n $expect_frame ]] && ! grep -Eq "frame_id: *${expect_frame}[[:space:]]*$" "$file"; then
                    cat "$file" >&2
                    fail "点云坐标系与已验证的 $expect_frame 不一致。"
                fi
                return
            fi
            # Discovery can briefly return no topic type before the driver starts.
            probe_pid=''
        fi
        sleep 1
    done
    fail "等待 $topic 超时。请检查 $log_dir 的日志；如果 IMU 没有数据，可在脚本退出后重新插拔相机再启动。"
}

start_mapping() {
    source /opt/ros/humble/setup.bash
    [[ -r "$HOME/openvins_ws/install/setup.bash" ]] || fail '找不到 OpenVINS 工作区。'
    [[ -r "$HOME/d435i_vio_runs/run-axwlfc2n/estimator.yaml" ]] || fail '找不到之前实测的 estimator.yaml。'
    local state="${XDG_RUNTIME_DIR:-/tmp}/d435i-handheld-$UID"
    mkdir -p -m 700 "$state"
    exec 9>"$state/${ROS_DOMAIN_ID:-0}.lock"
    flock -n 9 || fail '这个 ROS 域已经有 handheld.sh 在建图。'
    local nodes conflicts attempt
    for attempt in 1 2; do
        nodes=$(ros2 node list --no-daemon --spin-time 2 9>&-)
        conflicts=$(grep -E '^/(camera/camera|ov_msckf/[^/]+|octomap_server)$' <<<"$nodes" || true)
        [[ -n $conflicts ]] || break
        if [[ $attempt == 2 ]]; then
            printf '当前 ROS 域仍能发现以下节点：\n%s\n' "$conflicts" >&2
            fail '请在对应的旧启动终端按 Ctrl+C，等返回命令提示符再执行 start。要保留仍在运行的地图，可先执行 save。'
        fi
        sleep 2
    done
    mkdir -p "$HOME/.ros/handheld"
    log_dir=$(mktemp -d "$HOME/.ros/handheld/run-XXXXXXXX")
    echo "本次日志：$log_dir"
    echo '把相机放稳并对准约 1 米外有纹理的静止场景。'
    node_pids=() node_names=() probe_pid='' initialized_at=''
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM HUP
    set -m
    start_node camera start_camera
    wait_header imu /camera/camera/imu 90
    start_node vio start_vio
    wait_header pose /ov_msckf/poseimu 180
    if [[ -z $initialized_at ]]; then
        initialized_at=$SECONDS
        echo '已收到初始化后的 VIO 位姿，继续静置 15 秒。'
    fi
    while (( SECONDS - initialized_at < 15 )); do check_nodes; sleep 1; done

    start_node tf ros2 run tf2_ros static_transform_publisher -0.00552 0.00510 0.01174 0.5 -0.5 0.5 0.5 imu camera_link
    start_node points ros2 run depth_image_proc point_cloud_xyz_node --ros-args -r __ns:=/camera/camera/depth -r image_rect:=image_rect_raw
    wait_header points /camera/camera/depth/points 60 camera_depth_optical_frame
    start_node octomap ros2 run octomap_server octomap_server_node --ros-args -p frame_id:=global -p base_frame_id:=camera_link -p resolution:=0.10 -p sensor_model.max_range:=3.0 -r cloud_in:=/camera/camera/depth/points
    echo '现在可以缓慢手持扫描。RViz 的 Fixed Frame 设为 global，添加 /occupied_cells_vis_array 的 MarkerArray。'
    echo '保持本终端运行，看到体素后在另一个终端执行 bash handheld.sh save。确认文件保存成功后，在这里按 Ctrl+C 结束。'
    while true; do check_nodes; sleep 1; done
}

save_map() (
    source /opt/ros/humble/setup.bash >&2
    local stamp mapfile temp_dir staged suffix=0
    stamp=$(date +%s)
    mapfile="$HOME/room-$stamp.bt"
    temp_dir=$(mktemp -d "$HOME/.handheld-save-XXXXXXXX")
    staged="$temp_dir/room.bt"
    trap 'rm -f -- "$staged"; rmdir -- "$temp_dir"' EXIT
    echo '正在请求当前 OctoMap 地图……' >&2
    timeout -k 5s 90s ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:="$staged" >&2 || fail '未能在 90 秒内保存。请保持 start 终端运行，确认已有体素后重试。'
    /usr/bin/python3 - "$staged" <<'PY'
import sys
from pathlib import Path

path = Path(sys.argv[1])
if not path.is_file():
    sys.exit("保存器没有写出地图，请检查建图终端和 RViz 中的体素。")
with path.open("rb") as stream:
    if stream.readline() != b"# Octomap OcTree binary file\n":
        sys.exit("保存器返回的文件缺少 .bt 文件头。")
    for line in stream:
        if line == b"data\n":
            break
    # A binary node uses two bits per child; 10 marks an occupied leaf.
    occupied = {v for v in range(256) if any(((v >> s) & 3) == 2 for s in (0, 2, 4, 6))}
    if not any(not occupied.isdisjoint(block) for block in iter(lambda: stream.read(16384), b"")):
        sys.exit("地图中尚无占用体素。继续扫描后重新执行 save。")
PY
    # Link the finished snapshot atomically without overwriting another save.
    while ! ln -T -- "$staged" "$mapfile" 2>/dev/null; do
        [[ -e "$mapfile" || -L "$mapfile" ]] || fail "无法在 $HOME 发布地图。"
        suffix=$((suffix+1))
        mapfile="$HOME/room-$stamp-$suffix.bt"
    done
    ls -lh "$mapfile" >&2
    printf '%s\n' "$mapfile"
)

case ${1:-} in
    start) [[ $# == 1 ]] || fail 'start 没有额外参数。'; start_mapping ;;
    save)  [[ $# == 1 ]] || fail 'save 没有额外参数。'; save_map ;;
    view)
        [[ $# == 2 && -s $2 ]] || fail '请提供已保存的 .bt 文件路径。'
        command -v octovis >/dev/null || fail '查看器未安装，可运行 sudo apt install octovis。'
        exec octovis "$2"
        ;;
    -h|--help|help) usage ;;
    *) usage >&2; exit 2 ;;
esac
