"""Record rectified ROS 2 depth frames with metric calibration. No robot control."""
import argparse
from pathlib import Path
import numpy as np


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from cv_bridge import CvBridge

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out", type=Path)
    p.add_argument("--depth", required=True)
    p.add_argument("--info", required=True)
    p.add_argument("--frames", type=int, default=300)
    p.add_argument("--unit", type=float, default=0.001, help="metres per 16UC1 count")
    args = p.parse_args()
    if args.frames < 1 or args.unit <= 0:
        p.error("Expected positive frames and unit")
    args.out.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node("autourdf_depth")
    bridge = CvBridge()
    info = None
    count = 0

    def calibration(msg):
        nonlocal info
        info = msg

    def receive(msg):
        nonlocal count
        if info is None:
            return
        if (msg.width, msg.height, msg.header.frame_id) != (
                info.width, info.height, info.header.frame_id):
            raise ValueError("Depth image and CameraInfo must share resolution and optical frame")
        if msg.encoding not in ("16UC1", "32FC1"):
            raise ValueError("Use rectified 16UC1 or 32FC1 depth")
        depth = bridge.imgmsg_to_cv2(msg, "passthrough").astype(np.float32)
        if msg.encoding == "16UC1":
            depth *= args.unit
        stamp = msg.header.stamp
        K = np.asarray(info.p).reshape(3, 4)[:, :3]
        np.savez(args.out / f"{count:06}.npz", depth=depth, K=K,
                 stamp_ns=stamp.sec * 10**9 + stamp.nanosec, frame=msg.header.frame_id)
        count += 1
        if count % 30 == 0:
            print("Saved", count, flush=True)

    node.create_subscription(CameraInfo, args.info, calibration, qos_profile_sensor_data)
    node.create_subscription(Image, args.depth, receive, qos_profile_sensor_data)
    print("Waiting for calibrated depth...", flush=True)
    try:
        while count < args.frames and rclpy.ok():
            rclpy.spin_once(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
