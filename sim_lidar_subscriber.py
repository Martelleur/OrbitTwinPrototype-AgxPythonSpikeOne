#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

# Optional deps (used if present for faster image saving)
try:
    import numpy as np
except ImportError:
    np = None

class CloudListener(Node):
    def __init__(self, topic='/lidar/points', reliable=True, out='lidar_topdown'):
        super().__init__('cloud_listener_to_image')

        qos = QoSProfile(
            depth=10,
            reliability=(ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT),
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.sub = self.create_subscription(PointCloud2, topic, self.on_cloud, qos)

        # Top-down image params
        self.m_per_px = 0.05                # 5 cm / pixel
        self.xmin, self.xmax = -12.0, 12.0  # meters (x axis spans 24 m)
        self.ymin, self.ymax = -12.0, 12.0  # meters (y axis spans 24 m)
        self.W = int((self.xmax - self.xmin) / self.m_per_px)
        self.H = int((self.ymax - self.ymin) / self.m_per_px)

        self.out_prefix = out
        self.frame_warned = False
        self.save_idx = 0

        self.get_logger().info(
            f"Listening on {topic} (QoS={'RELIABLE' if reliable else 'BEST_EFFORT'}). "
            f"Saving {self.W}x{self.H} top-down images to '{out}_####.png/ppm'."
        )

    def on_cloud(self, msg: PointCloud2):
        if not self.frame_warned and msg.header.frame_id:
            self.get_logger().info(f"First cloud frame_id='{msg.header.frame_id}'")
            self.frame_warned = True

        # Determine available fields
        fset = {f.name for f in msg.fields}
        has_intensity = 'intensity' in fset
        fields = ('x', 'y', 'z', 'intensity') if has_intensity else ('x', 'y', 'z')

        # Allocate a grayscale image buffer
        if np is not None:
            img = np.zeros((self.H, self.W), dtype=np.uint8)
        else:
            img = bytearray(self.W * self.H)  # row-major

        # Stats
        n = 0
        xmin = ymin = zmin = math.inf
        xmax = ymax = zmax = -math.inf

        # Fill image + stats
        for p in point_cloud2.read_points(msg, field_names=fields, skip_nans=True):
            x, y, z = float(p[0]), float(p[1]), float(p[2])
            n += 1
            xmin = min(xmin, x); xmax = max(xmax, x)
            ymin = min(ymin, y); ymax = max(ymax, y)
            zmin = min(zmin, z); zmax = max(zmax, z)

            # intensity (0..1 assumed; clamp otherwise)
            val = 255
            if has_intensity:
                I = float(p[3])
                val = max(0, min(255, int(round(255.0 * I))))

            # map (x,y) to pixel in top-down view
            col = int((x - self.xmin) / self.m_per_px)
            row = int((self.ymax - y) / self.m_per_px)  # flip Y for image coords
            if 0 <= col < self.W and 0 <= row < self.H:
                if np is not None:
                    img[row, col] = max(img[row, col], val)
                else:
                    idx = row * self.W + col
                    if val > img[idx]:
                        img[idx] = val

        self.get_logger().info(
            f"Received {n} points | "
            f"x:[{xmin:.2f},{xmax:.2f}] y:[{ymin:.2f},{ymax:.2f}] z:[{zmin:.2f},{zmax:.2f}] (m)"
        )

        # Save image (PNG if matplotlib is available, else PPM)
        self.save_idx += 1
        png_path = f"images/{self.out_prefix}_{self.save_idx:04d}.png"

        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt

            if np is None:
                # build 2D list from bytearray for imshow
                arr2d = [list(img[r*self.W:(r+1)*self.W]) for r in range(self.H)]
            else:
                arr2d = img

            plt.figure(figsize=(6, 6), dpi=150)
            plt.imshow(arr2d, origin='upper', extent=[self.xmin, self.xmax, self.ymin, self.ymax],
                       cmap='gray', vmin=0, vmax=255)
            plt.xlabel('x [m]')
            plt.ylabel('y [m]')
            plt.title('Top-down LiDAR intensity')
            plt.tight_layout()
            plt.savefig(png_path)
            plt.close()
            self.get_logger().info(f"Saved image: {png_path}")
        except Exception as e:
            ppm_path = f"{self.out_prefix}_{self.save_idx:04d}.ppm"
            with open(ppm_path, 'wb') as f:
                f.write(f"P6\n{self.W} {self.H}\n255\n".encode())
                if np is not None:
                    data = img.tobytes()
                else:
                    data = bytes(img)
                # grayscale → RGB
                rgb = bytearray(3 * len(data))
                rgb[0::3] = data; rgb[1::3] = data; rgb[2::3] = data
                f.write(rgb)
            self.get_logger().info(f"Saved image (PPM): {ppm_path} (open with any image viewer)")

def main():
    rclpy.init()
    node = CloudListener(topic='/lidar/points', reliable=True, out='lidar_topdown')
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
