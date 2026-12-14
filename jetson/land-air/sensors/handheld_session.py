#!/usr/bin/env python3
"""Manage the Linux processes belonging to one handheld mapping run."""
import contextlib
import fcntl
import json
import os
from pathlib import Path
import secrets
import signal
import sys
import tempfile
import time


PROC = Path("/proc")
BOOT = PROC.joinpath("sys/kernel/random/boot_id").read_text().strip()
UID = os.getuid()
LOG_ROOT = Path.home() / ".ros/handheld"
LOG_NAMES = {"camera.log", "vio.log", "tf.log", "points.log", "octomap.log",
             "imu-header.log", "pose-header.log", "points-header.log"}
ROS_PROGRAMS = {"ros2", "realsense2_camera_node", "run_subscribe_msckf", "rviz2",
                "component_container", "component_container_mt", "static_transform_publisher",
                "point_cloud_xyz_node", "octomap_server_node"}


def proc_state(pid):
    # comm can contain spaces and parentheses; state is field 3 and starttime 22.
    fields = (PROC / str(pid) / "stat").read_bytes().rsplit(b")", 1)[1].split()
    return (fields[19].decode("ascii") if fields[0] != b"Z" else None), int(fields[1])


def identity(pid):
    return proc_state(pid)[0]


def processes():
    for proc in PROC.iterdir():
        if proc.name.isdecimal() and int(proc.name) != os.getpid():
            with contextlib.suppress(FileNotFoundError, ProcessLookupError, PermissionError):
                if proc.stat().st_uid == UID:
                    yield proc


def arguments(proc):
    return [os.path.basename(os.fsdecode(arg)) for arg in
            (proc / "cmdline").read_bytes().split(b"\0") if arg]


def daemon(args):
    return any("_ros2_daemon" in a or "ros2cli.daemon" in a for a in args)


def matches(proc, token, domain):
    # A legacy run had no token. In that case require BOTH script-owned writable
    # log output descriptors, the expected ROS executable and the same ROS domain.
    if token is None:
        out = proc / "fd/1"
        path = Path(os.readlink(out))
        if (path.name not in LOG_NAMES or not path.parent.name.startswith("run-") or
                path.parent.parent != LOG_ROOT or not out.samefile(path) or
                not out.samefile(proc / "fd/2") or path.stat().st_uid != UID):
            return False
        flags = (proc / "fdinfo/1").read_text().split("flags:", 1)[1].split()[0]
        if int(flags, 8) & os.O_ACCMODE == os.O_RDONLY:
            return False
    env = (proc / "environ").read_bytes().split(b"\0")
    if token is not None and b"HANDHELD_RUN_TOKEN=" + token.encode() not in env:
        return False
    args = arguments(proc)
    if daemon(args):
        return False
    if token is not None:
        return True
    return (any(a in ROS_PROGRAMS for a in args[:2])
            and next((v[14:] for v in env if v.startswith(b"ROS_DOMAIN_ID=")), b"0")
            == domain.encode())


def owned(token, domain):
    result = {}
    for proc in processes():
        with contextlib.suppress(FileNotFoundError, ProcessLookupError, PermissionError):
            pid = int(proc.name)
            born = identity(pid)
            if born and matches(proc, token, domain):
                result[pid] = born
    return result


def send(pid, born, sig):
    # A pidfd pins the recipient even if the PID is reused following our check.
    with contextlib.suppress(FileNotFoundError, ProcessLookupError):
        fd = os.pidfd_open(pid)
        try:
            if identity(pid) == born:
                signal.pidfd_send_signal(fd, sig)
        finally:
            os.close(fd)


def with_descendants(roots, supervisor=None):
    """Capture children while a proven parent is present, even across setsid().

    Some Bash startup children are still between fork and exec; a launch
    worker's stdout may also be a pipe. Neither is reliably found by an
    environment/log-only scan. Retain start ticks across reparenting.
    """
    pending = list(roots.items())
    if supervisor:
        pending.append(supervisor)
    children = {}
    for proc in processes():
        with contextlib.suppress(FileNotFoundError, ProcessLookupError, PermissionError):
            pid = int(proc.name)
            born, parent = proc_state(pid)
            if born:
                children.setdefault(parent, []).append((pid, born))
    while pending:
        parent, expected = pending.pop()
        with contextlib.suppress(FileNotFoundError, ProcessLookupError, PermissionError):
            if identity(parent) != expected:
                continue
            for pid, born in children.get(parent, ()):
                with contextlib.suppress(FileNotFoundError, ProcessLookupError, PermissionError):
                    if pid not in roots and not daemon(arguments(PROC / str(pid))):
                        roots[pid] = born
                        pending.append((pid, born))
    return roots


def reap(token, domain, supervisor=None, remembered=None):
    known = dict(remembered or {})
    found = bool(known)
    for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        sent = set()
        deadline = time.monotonic() + grace
        while True:
            live = {}
            for pid, born in known.items():
                with contextlib.suppress(FileNotFoundError, ProcessLookupError, PermissionError):
                    if identity(pid) == born and not daemon(arguments(PROC / str(pid))):
                        live[pid] = born
            live.update(owned(token, domain))
            current = with_descendants(live, supervisor)
            if not current:
                return found
            known, found = current, True
            for pid, born in set(current.items()) - sent:
                send(pid, born, sig)
                sent.add((pid, born))
            if time.monotonic() >= deadline:
                break
            time.sleep(.2)
    raise RuntimeError("仍有本次建图进程未退出，PID：" + ", ".join(map(str, current)))


def read_record(path):
    try:
        item = json.loads(path.read_text())
    except FileNotFoundError:
        return None
    if item["boot"] != BOOT:
        return None
    return item


def begin(path, pid):
    # The Bash caller already holds the per-domain flock through FD 9.
    if not (PROC / str(pid) / "fd/9").samefile(path.with_suffix(".lock")):
        raise RuntimeError("无法确认建图启动进程持有本域的锁。")
    old = read_record(path)
    if old and owned(old["token"], path.stem):
        raise RuntimeError("上次建图还有进程，请先运行 handheld.sh stop。")
    token = secrets.token_hex(16)
    item = dict(pid=pid, born=identity(pid), boot=BOOT, token=token)
    with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as tmp:
        json.dump(item, tmp)
    os.replace(tmp.name, path)
    print(token)


def finish(path, token):
    item = read_record(path)
    if not item or item["token"] != token:
        raise RuntimeError("本次建图的进程记录不匹配。")
    reap(token, path.stem, (item["pid"], item["born"]))
    path.unlink()


def try_lock(stream):
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except BlockingIOError:
        return False


def legacy_manager(lock):
    for proc in processes():
        with contextlib.suppress(FileNotFoundError, ProcessLookupError, PermissionError):
            pid = int(proc.name)
            born = identity(pid)
            if (born and (proc / "fd/9").samefile(lock) and
                    arguments(proc)[-2:] == ["handheld.sh", "start"]):
                return pid, born
    return None


def stop(path):
    lock = path.with_suffix(".lock")
    with lock.open("a") as stream:
        # Do not mistake the window before begin() publishes its record for an
        # abandoned run. Stop concurrent with another stop is idempotent.
        item = None
        for _ in range(15):
            if try_lock(stream):
                item = read_record(path)
                if item:
                    finish(path, item["token"])
                else:
                    if not reap(None, path.stem):
                        print("未找到可确认归属于本域建图脚本的进程。")
                        return
                print("已停止本域脚本启动的建图进程。")
                return
            item = read_record(path)
            if item:
                break
            time.sleep(.2)
        legacy = {}
        if item:
            pid, born = item["pid"], item["born"]
            send(pid, born, signal.SIGUSR1)
        else:
            owner = legacy_manager(lock)
            if not owner:
                raise RuntimeError("建图锁正在使用，请回到原建图终端按 Ctrl+C。")
            legacy = with_descendants(owned(None, path.stem), owner)
            send(*owner, signal.SIGINT)
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            if try_lock(stream):
                latest = read_record(path)
                if item and latest and latest["token"] == item["token"]:
                    finish(path, item["token"])
                elif not item and not latest:
                    reap(None, path.stem, remembered=legacy)
                print("本次建图已停止。")
                return
            latest = read_record(path)
            if latest and (not item or item["token"] != latest["token"]):
                return  # A later run already holds the lock.
            time.sleep(.2)
        raise RuntimeError("原建图终端仍在退出，请查看该终端的提示。")


def main():
    action = sys.argv[1]
    path = Path(sys.argv[2])
    path.parent.mkdir(mode=0o700, exist_ok=True)
    st = path.parent.lstat()
    if path.parent.is_symlink() or st.st_uid != UID or st.st_mode & 0o022:
        raise RuntimeError("本域建图状态目录的所有者或权限不正确。")
    if action == "begin":
        begin(path, int(sys.argv[3]))
    elif action == "finish":
        finish(path, sys.argv[3])
    elif action == "stop":
        stop(path)
    else:
        raise RuntimeError("无法识别的建图会话操作。")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        sys.exit(f"错误：{exc}")
