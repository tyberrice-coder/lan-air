"""Extract timing, motion and infrared previews from a finished D435i Humble sqlite3 bag."""
import argparse
import csv
import math
import sqlite3
import struct
import tempfile
import zipfile
from contextlib import ExitStack, closing
from pathlib import Path


NS = 1_000_000_000
STREAMS = {
    "/camera/camera/infra1/image_rect_raw": "left",
    "/camera/camera/infra2/image_rect_raw": "right",
    "/camera/camera/imu": "imu",
    "/ov_msckf/poseimu": "pose",
}
TYPES = {"left": "sensor_msgs/msg/Image", "right": "sensor_msgs/msg/Image",
         "imu": "sensor_msgs/msg/Imu", "pose": "geometry_msgs/msg/PoseWithCovarianceStamped"}


def byte_order(data):
    if data[:2] == b"\x00\x01":
        return "<"
    if data[:2] == b"\x00\x00":
        return ">"
    raise ValueError("This extractor expects standard ROS 2 CDR1 messages.")


def stamp(data):
    seconds, nanos = struct.unpack_from(byte_order(data) + "iI", data, 4)
    return seconds * NS + nanos


def align(offset, size):
    # DDS starts counting alignment after the four-byte encapsulation header.
    return offset + (4 - offset) % size


def string_at(data, offset, order):
    size, = struct.unpack_from(order + "I", data, offset)
    end = offset + 4 + size
    if not size or end > len(data) or data[end - 1] != 0:
        raise ValueError("Invalid CDR string.")
    return data[offset + 4:end - 1].decode(), end


def mono_preview(data):
    order = byte_order(data)
    _, offset = string_at(data, 12, order)
    offset = align(offset, 4)
    height, width = struct.unpack_from(order + "II", data, offset)
    encoding, offset = string_at(data, offset + 8, order)
    if encoding.lower() not in ("mono8", "8uc1"):
        return None
    offset = align(offset + 1, 4)  # skip is_bigendian before the row stride
    stride, length = struct.unpack_from(order + "II", data, offset)
    pixels = memoryview(data)[offset + 8:offset + 8 + length]
    if not width or not height or stride < width or len(pixels) < stride * height:
        raise ValueError("Incomplete infrared image.")
    rows = [bytes(pixels[i:i + width:2]) for i in range(0, stride * height, 2 * stride)]
    header = f"P5\n{(width + 1) // 2} {(height + 1) // 2}\n255\n".encode()
    return header + b"".join(rows)


def main(bag, map_path):
    files = sorted(bag.glob("*.db3"))
    if len(files) != 1:
        raise ValueError(f"Expected the single .db3 for this recording in {bag}, found {len(files)}.")
    if map_path and not map_path.is_file():
        raise ValueError(f"Map file is missing: {map_path}")
    dest = bag.parent / (bag.name + "-review.zip")
    with tempfile.TemporaryDirectory(dir=bag.parent) as temp, ExitStack() as stack:
        temp = Path(temp)
        db = stack.enter_context(closing(sqlite3.connect(files[0].as_uri() + "?mode=ro", uri=True)))
        topics = {}
        for tid, name, kind, fmt in db.execute("select id,name,type,serialization_format from topics"):
            if name in STREAMS:
                stream = STREAMS[name]
                if kind != TYPES[stream] or fmt != "cdr":
                    raise ValueError(f"Unexpected type or format for {name}: {kind}, {fmt}")
                topics[tid] = stream
        missing = set(TYPES) - set(topics.values())
        if missing:
            raise ValueError(f"Missing recorded streams: {', '.join(sorted(missing))}")
        end, = db.execute("select max(timestamp) from messages").fetchone()
        if end is None:
            raise ValueError("The recording contains zero messages.")
        tail = end - 60 * NS
        image_ids = [tid for tid, stream in topics.items() if stream in ("left", "right")]
        query = """select id, topic_id, timestamp,
                   case when topic_id in (?, ?) then substr(data, 1, 12) else data end
                   from messages where topic_id in (?, ?, ?, ?) order by timestamp, id"""
        counts = dict.fromkeys(TYPES, 0)
        last_preview = {}
        last_pose_positions = []
        archive = temp / "review.zip"
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED, compresslevel=3) as review:
            with ExitStack() as tables:
                writers = {}
                for name, fields in {
                    "timing": ["stream", "bag_ns", "header_ns"],
                    "imu": ["bag_ns", "header_ns", "frame", "wx", "wy", "wz", "ax", "ay", "az"],
                    "pose": ["bag_ns", "header_ns", "frame", "x", "y", "z", "qx", "qy", "qz", "qw",
                             "var_x", "var_y", "var_z", "var_roll", "var_pitch", "var_yaw"],
                    "previews": ["stream", "bag_ns", "header_ns", "file"],
                }.items():
                    handle = tables.enter_context((temp / (name + ".csv")).open("w", newline="", encoding="utf8"))
                    writers[name] = csv.writer(handle)
                    writers[name].writerow(fields)
                for mid, tid, received, data in db.execute(query, (*image_ids, *topics)):
                    stream, sensor_ns = topics[tid], stamp(data)
                    counts[stream] += 1
                    writers["timing"].writerow((stream, received, sensor_ns))
                    if stream in ("left", "right"):
                        second = (received - tail) // NS
                        if second < 0 or last_preview.get(stream) == second:
                            continue
                        last_preview[stream] = second
                        full, = db.execute("select data from messages where id=?", (mid,)).fetchone()
                        preview = mono_preview(full)
                        if preview:
                            path = f"infra/{stream}-{mid}.pgm"
                            review.writestr(path, preview)
                            writers["previews"].writerow((stream, received, sensor_ns, path))
                        continue
                    order = byte_order(data)
                    frame, offset = string_at(data, 12, order)
                    offset = align(offset, 8)
                    if stream == "imu":
                        values = struct.unpack_from(order + "37d", data, offset)
                        fields = values[13:16] + values[25:28]
                    else:
                        values = struct.unpack_from(order + "43d", data, offset)
                        fields = values[:7] + values[7::7]
                        if received >= end - 10 * NS:
                            last_pose_positions.append((received, values[:3]))
                    writers[stream].writerow((received, sensor_ns, frame, *fields))
            for path in temp.glob("*.csv"):
                review.write(path, path.name)
            if map_path:
                review.write(map_path, map_path.name)
            metadata = bag / "metadata.yaml"
            if metadata.is_file():
                review.write(metadata, metadata.name)
        archive.replace(dest)
    if len(last_pose_positions) >= 2:
        first, last = last_pose_positions[0], last_pose_positions[-1]
        print(f"VIO net displacement: {math.dist(first[1], last[1]):.3f} m over "
              f"{(last[0] - first[0]) / NS:.2f} s in the final 10 s of the bag.")
    print(f"left={counts['left']}, right={counts['right']}, imu={counts['imu']}, pose={counts['pose']}")
    print(dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="Folder containing the single .db3")
    parser.add_argument("map", type=Path, nargs="?", help="Optional saved .bt to include")
    args = parser.parse_args()
    try:
        main(args.bag.expanduser().resolve(), args.map.expanduser().resolve() if args.map else None)
    except (ValueError, OSError, sqlite3.Error, struct.error) as error:
        parser.exit(1, f"Error: {error}\n")
