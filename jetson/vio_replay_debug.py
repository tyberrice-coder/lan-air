"""Replay a finished D435i bag with OpenVINS DEBUG and collect a small review archive."""
import argparse
import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import tarfile
import tempfile
import time
from contextlib import contextmanager


INPUTS = ["/camera/camera/imu", "/camera/camera/infra1/image_rect_raw",
          "/camera/camera/infra2/image_rect_raw"]
POSE = "/ov_msckf/poseimu"


@contextmanager
def child(args, log):
    with log.open("w") as stream:
        proc = subprocess.Popen(args, stdout=stream, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True)
        try:
            yield proc
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                if proc.poll() is not None:
                    break
                try:
                    os.killpg(proc.pid, sig)
                    proc.wait(timeout=7)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue


def replay(bag, config, folder):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("vio_offline_review")
    count = 0
    try:
        with (folder / "pose.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["header_ns", "x", "y", "z", "qx", "qy", "qz", "qw", "var_x", "var_y", "var_z"])

            def record(msg):
                nonlocal count
                t = msg.header.stamp
                p, q, cov = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
                writer.writerow([t.sec * 10**9 + t.nanosec, p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                 cov[0], cov[7], cov[14]])
                count += 1

            node.create_subscription(PoseWithCovarianceStamped, POSE, record, qos_profile_sensor_data)
            launch = ["ros2", "launch", "ov_msckf", "subscribe.launch.py", f"config_path:={config}",
                      "rviz_enable:=false", "verbosity:=DEBUG"]
            with child(launch, folder / "vio-debug.log") as solver:
                deadline = time.monotonic() + 40
                while not (all(node.count_subscribers(t) for t in INPUTS) and node.count_publishers(POSE)):
                    if solver.poll() is not None or time.monotonic() > deadline:
                        raise RuntimeError("OpenVINS did not start. See vio-debug.log.")
                    rclpy.spin_once(node, timeout_sec=0.1)
                if any(node.count_publishers(t) for t in INPUTS) or node.count_publishers(POSE) != 1:
                    raise RuntimeError("Other sensor/pose publishers found in the replay domain.")
                print("Replaying stereo and IMU at 0.5x (about 7 minutes for this bag).", flush=True)
                play = ["ros2", "bag", "play", str(bag), "--rate", "0.5", "--delay", "2",
                        "--read-ahead-queue-size", "80", "--topics", *INPUTS]
                with child(play, folder / "player.log") as player:
                    while player.poll() is None:
                        if solver.poll() is not None:
                            raise RuntimeError("OpenVINS exited early. See vio-debug.log.")
                        rclpy.spin_once(node, timeout_sec=0.1)
                    if player.returncode:
                        raise RuntimeError("Bag playback failed. See player.log.")
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if count < 2:
        raise RuntimeError("OpenVINS did not produce a trajectory. See vio-debug.log.")
    print(f"Recorded {count} new poses.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", nargs="?", type=Path, default=Path.home() / "vio-dfrit-1796886749")
    parser.add_argument("--config", type=Path, default=Path.home() / "d435i_vio_runs/run-axwlfc2n/estimator.yaml")
    parser.add_argument("--domain", type=int, default=82)
    args = parser.parse_args()
    bag, config = args.bag.expanduser().resolve(), args.config.expanduser().resolve()
    if not (bag / "metadata.yaml").is_file() or not config.is_file():
        parser.error(f"Check bag directory {bag} and estimator file {config}.")
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1", PYTHONUNBUFFERED="1")
    log_root = Path.home() / ".ros"
    log_root.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix="vio-offline-", dir=log_root))
    print(f"Replay logs: {folder}", flush=True)
    replay(bag, config, folder)
    with (folder / "vio-debug.log").open(errors="replace") as stream:
        n = sum("for MSCKF update" in line for line in stream)
    if not n:
        print("This build did not print MSCKF per-update counts; the log and poses are included.")
    dest = Path.cwd() / (bag.name + "-debug.tgz")
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        archive = Path(tmp) / dest.name
        with tarfile.open(archive, "w:gz") as out:
            for name in ["vio-debug.log", "player.log", "pose.csv"]:
                out.add(folder / name, arcname=name)
        archive.replace(dest)
    print(f"{n} MSCKF debug lines. Saved: {dest}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("Replay interrupted.")
    except (ImportError, OSError, RuntimeError) as error:
        sys.exit(f"Replay failed: {error}")
