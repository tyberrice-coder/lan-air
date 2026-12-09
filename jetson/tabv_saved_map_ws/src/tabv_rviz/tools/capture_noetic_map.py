"""Save the actual, unmodified ROS 1 TABV global cloud. Run under Noetic."""
import argparse
from pathlib import Path

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rospy.init_node('capture_tabv_scene', anonymous=True)
    msg = rospy.wait_for_message('/map_generator/global_cloud', PointCloud2, timeout=40)
    if msg.is_bigendian or msg.height != 1 or msg.row_step != msg.point_step * msg.width:
        raise ValueError('Expected the unorganized little-endian PCL PointXYZ cloud')
    xyz = {f.name: (f.offset, f.datatype, f.count) for f in msg.fields}
    if xyz != {'x': (0, 7, 1), 'y': (4, 7, 1), 'z': (8, 7, 1)}:
        raise ValueError('Unexpected PointXYZ layout')
    np.savez_compressed(args.output, raw=np.frombuffer(msg.data, dtype='u1'),
                        point_step=np.int32(msg.point_step), frame=msg.header.frame_id)
    print('Captured', msg.width, 'points, stride', msg.point_step, 'frame', msg.header.frame_id)

if __name__ == '__main__':
    main()
