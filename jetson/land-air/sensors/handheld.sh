#!/usr/bin/env bash
# Jetson / ROS 2 Humble. Command lines from D435i手持建图命令.txt.
set -e
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
session_tool="$script_dir/handheld_session.py"

usage() {
    echo '用法：bash handheld.sh start | stop | save | view 地图.bt'
    echo '扫描时在本终端按 s 保存并继续，Ctrl+C 保存并结束，q 直接结束。'
}

fail() { echo "错误：$*" >&2; exit 1; }

start_camera() {
    export LD_LIBRARY_PATH="$HOME/d435i_rusb/build-rsusb/Release:$LD_LIBRARY_PATH"
    exec ros2 launch realsense2_camera rs_launch.py enable_color:=false enable_depth:=true enable_infra1:=true enable_infra2:=true enable_gyro:=true enable_accel:=true unite_imu_method:=2
}

start_vio() {
    source ~/openvins_ws/install/setup.bash
    cd ~/d435i_vio_runs/run-axwlfc2n
    exec ros2 launch ov_msckf subscribe.launch.py config_path:="$PWD/review40.yaml" rviz_enable:="$show_vio"
}

# The tag is inherited by ROS launch descendants, even in another process group.
start_node() {
    local name=$1
    shift
    HANDHELD_RUN_TOKEN="$run_token" "$@" 9>&- </dev/null >"$log_dir/$name.log" 2>&1 &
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
    local rc=$?
    trap - EXIT
    trap '' INT TERM HUP USR1
    if [[ -z $run_token ]]; then exit "$rc"; fi
    echo '正在关闭本次会话，请等终端返回命令提示符。' >&2
    if /usr/bin/python3 "$session_tool" finish "$session_file" "$run_token" 9>&-; then
        echo '本次会话已停止。' >&2
    else
        echo '清理没有完成，可运行 bash land.sh sensors-stop 重试。' >&2
        rc=1
    fi
    exit "$rc"
}

read_control() {
    local key=''
    if [[ -t 0 ]]; then
        IFS= read -r -s -n 1 -t 1 key || true
        case "$key" in
            q|Q) request=stop ;;
            s|S) if [[ $1 == idle && -z $request && ${LAND_SENSORS_ONLY:-0} != 1 ]]; then request=save; fi ;;
        esac
    else
        sleep 1 || true
    fi
}

# Keep the terminal with the supervisor while the saver writes its snapshot.
snapshot() {
    local saver
    HANDHELD_RUN_TOKEN="$run_token" bash "$script_dir/handheld.sh" save 9>&- </dev/null &
    saver=$!
    while kill -0 "$saver" 2>/dev/null; do
        if [[ $request == stop ]]; then exit 0; fi
        read_control saving
    done
    wait "$saver"
}

poll_control() {
    local action
    if [[ -z $request ]]; then read_control idle; fi
    action=$request
    case "$action" in
        stop) exit 0 ;;
        save|finish)
            if [[ $action == save ]]; then request=''; fi
            if (( ! map_started )); then
                if [[ $action == finish ]]; then exit 0; fi
                echo 'OctoMap 尚未启动；请等到可以扫描后再保存。'
            elif snapshot; then
                echo '地图已保存，完整路径见上方。'
                if [[ $request == finish || $request == stop ]]; then exit 0; fi
            else
                if [[ $request == stop ]]; then exit 0; fi
                if [[ ! -t 0 ]]; then fail '本次保存失败。'; fi
                request=''
                echo '本次保存失败，建图仍在运行。按 s 重试保存，或按 q 直接停止。' >&2
            fi
            ;;
    esac
    return 0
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
            HANDHELD_RUN_TOKEN="$run_token" ros2 topic echo "$topic" --field header --once --qos-profile sensor_data 9>&- >"$file" 2>&1 &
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
        poll_control
    done
    fail "等待 $topic 超时。请检查 $log_dir 的日志；如果 IMU 没有数据，可在脚本退出后重新插拔相机再启动。"
}

list_conflicts() {
    local nodes
    nodes=$(ros2 node list --no-daemon --spin-time 2 9>&-) || return $?
    grep -E '^/(camera/camera|ov_msckf/[^/]+|octomap_server)$' <<<"$nodes" || true
}

stop_mapping() {
    /usr/bin/python3 "$session_tool" stop "$session_file" || return $?
    local conflicts
    conflicts=$(list_conflicts) || return $?
    if [[ -n $conflicts ]]; then
        printf '此 ROS 域仍能发现以下节点：\n%s\n' "$conflicts" >&2
        fail '请核对是否由另一个终端或设备启动，并回到它的启动终端按 Ctrl+C。'
    fi
    echo '本次停止处理已完成；ROS 域内未发现实时相机、OpenVINS 或 OctoMap 节点。'
}

start_mapping() {
    [[ -r "$HOME/openvins_ws/install/setup.bash" ]] || fail '找不到 OpenVINS 工作区。'
    local config_dir="$HOME/d435i_vio_runs/run-axwlfc2n"
    show_vio=true
    if [[ ${LAND_SENSORS_ONLY:-0} == 1 ]]; then show_vio=false; fi
    for f in review40.yaml imu.yaml cameras.yaml; do
        [[ -r "$config_dir/$f" ]] || fail "找不到 $config_dir/$f，请检查 OpenVINS 标定目录。"
    done
    grep -Eq '^[[:space:]]*track_frequency:[[:space:]]+40([.]0+)?[[:space:]]*(#.*)?$' "$config_dir/review40.yaml" || fail 'review40.yaml 需要设置 track_frequency: 40.0'
    echo "加载 OpenVINS 配置 $config_dir/review40.yaml"
    [[ -r $session_tool ]] || fail '缺少 sensors/handheld_session.py，请检查解包目录。'
    local state="${session_file%/*}"
    mkdir -p -m 700 "$state"
    exec 9>"${session_file%.session}.lock"
    flock -n 9 || fail '这个 ROS 域已经有 handheld.sh 在建图。'
    node_pids=() node_names=() probe_pid='' initialized_at='' request='' map_started=0 run_token=''
    trap cleanup EXIT
    trap '[[ $request == stop ]] || request=finish' INT
    trap 'request=stop' USR1
    trap 'exit 143' TERM HUP
    run_token=$(/usr/bin/python3 "$session_tool" begin "$session_file" "$$" 9>&-)
    local conflicts attempt
    for attempt in 1 2; do
        conflicts=$(list_conflicts)
        if [[ -n $request ]]; then exit 0; fi
        [[ -n $conflicts ]] || break
        if [[ $attempt == 2 ]]; then
            printf '当前 ROS 域仍能发现以下节点：\n%s\n' "$conflicts" >&2
            fail '要保留现有地图可先执行 save；用 handheld.sh stop 清理旧脚本的节点，手动启动的节点请回其终端结束。'
        fi
        sleep 2
    done
    mkdir -p "$HOME/.ros/handheld"
    log_dir=$(mktemp -d "$HOME/.ros/handheld/run-XXXXXXXX")
    echo "本次日志：$log_dir"
    echo '把相机放稳并对准约 1 米外有纹理的静止场景。'
    echo '初始化期间按 q 或 Ctrl+C 可结束本次启动。'
    set -m
    start_node camera start_camera
    wait_header imu /camera/camera/imu 90
    start_node vio start_vio
    wait_header pose /ov_msckf/poseimu 180
    if [[ -z $initialized_at ]]; then
        initialized_at=$SECONDS
        echo '已收到初始化后的 VIO 位姿，继续静置 15 秒。'
    fi
    while (( SECONDS - initialized_at < 15 )); do check_nodes; poll_control; done

    start_node tf ros2 run tf2_ros static_transform_publisher -0.00552 0.00510 0.01174 0.5 -0.5 0.5 0.5 imu camera_link
    if [[ ${LAND_SENSORS_ONLY:-0} == 1 ]]; then
        echo '定位就绪。请保持本终端运行，另开终端启动地面规划。q 或 Ctrl+C 停止感知。'
        while true; do check_nodes; poll_control; done
    fi
    start_node points ros2 run depth_image_proc point_cloud_xyz_node --ros-args -r __ns:=/camera/camera/depth -r image_rect:=image_rect_raw
    wait_header points /camera/camera/depth/points 60 camera_depth_optical_frame
    start_node octomap ros2 run octomap_server octomap_server_node --ros-args -p frame_id:=global -p base_frame_id:=camera_link -p resolution:=0.10 -p sensor_model.max_range:=3.0 -r cloud_in:=/camera/camera/depth/points
    map_started=1
    echo '现在可以缓慢手持扫描。RViz 的 Fixed Frame 设为 global，添加 /occupied_cells_vis_array 的 MarkerArray。'
    echo '本终端操作（不用回车）：s 保存并继续；Ctrl+C 保存并结束；q 直接停止，不再保存。'
    while true; do check_nodes; poll_control; done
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

if [[ ${1:-} == start || ${1:-} == stop ]]; then
    source /opt/ros/humble/setup.bash
    session_file="${XDG_RUNTIME_DIR:-/tmp}/d435i-handheld-$UID/${ROS_DOMAIN_ID:-0}.session"
fi
case ${1:-} in
    start) [[ $# == 1 ]] || fail 'start 没有额外参数。'; start_mapping ;;
    stop)  [[ $# == 1 ]] || fail 'stop 没有额外参数。'; stop_mapping ;;
    save)  [[ $# == 1 ]] || fail 'save 没有额外参数。'; save_map ;;
    view)
        [[ $# == 2 && -s $2 ]] || fail '请提供已保存的 .bt 文件路径。'
        command -v octovis >/dev/null || fail '查看器未安装，可运行 sudo apt install octovis。'
        exec octovis "$2"
        ;;
    -h|--help|help) usage ;;
    *) usage >&2; exit 2 ;;
esac
