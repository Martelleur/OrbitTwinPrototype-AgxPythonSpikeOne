# file: agx_lidar_ros2_safe.py
import sys, argparse, faulthandler, traceback
faulthandler.enable()

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import TransformStamped
import tf2_ros
from math import isfinite

# Try AGX imports lazily to allow --force-fallback without AGX in path
def _try_import_agx():
    import agx, agxSDK, agxCollide, agxSensor
    return agx, agxSDK, agxCollide, agxSensor

class LidarSim:
    def __init__(self, agx, agxSDK, agxCollide, agxSensor, logger):
        self.log = logger
        self.sim = agxSDK.Simulation()
        self.env = agxSensor.Environment.getOrCreate(self.sim)
        self.sim.setPreIntegratePositions(True)

        radius = 8.0
        def kin(shape):
            g = agxCollide.Geometry(shape)
            b = agx.RigidBody(g); b.setMotionControl(agx.RigidBody.KINEMATICS)
            return b
        shapes=[agxCollide.Box(0.5,0.5,0.5), agxCollide.Sphere(0.4), agxCollide.Cylinder(0.2,0.8)]
        T=agx.AffineMatrix4x4(agx.Quat(), radius*agx.Vec3.X_AXIS())
        for s in shapes:
            b=kin(s); b.setTransform(T); b.setAngularVelocity(0.2,0.15,0.1)
            self.sim.add(b); self.env.add(b)
            T=T*agx.AffineMatrix4x4.rotate(0.25, agx.Vec3.Z_AXIS())

        gpu_ok = agxSensor.RtConfig.verifyRaytraceSupported()
        logger.info(f"AGX LiDAR GPU raytracing supported = {gpu_ok}")
        if not gpu_ok:
            raise RuntimeError("AGX Sensor LiDAR requires GPU raytracing (verifyRaytraceSupported==False).")

        self.rb = agx.RigidBody()
        self.rb.setMotionControl(agx.RigidBody.KINEMATICS)
        self.sim.add(self.rb)

        model = agxSensor.LidarModelGeneric360HorizontalSweep(20.0)
        self.lidar = agxSensor.Lidar(self.rb.getFrame(), model)
        self.env.add(self.lidar)

        self.output = agxSensor.RtOutputVec4f()
        self.output.add(agxSensor.RtOutput.XYZ_VEC3_F32)
        self.output.add(agxSensor.RtOutput.INTENSITY_F32)
        self.lidar.getOutputHandler().add(1, self.output)

        self.set_pose((0,0,0),(0,0,0))
        self.agx = agx

    def set_pose(self, pos, ypr):
        x,y,z = pos; yaw,pitch,roll = ypr
        agx = self.agx
        q = agx.Quat.rotate(roll, agx.Vec3.X_AXIS()) * agx.Quat.rotate(pitch, agx.Vec3.Y_AXIS()) * agx.Quat.rotate(yaw, agx.Vec3.Z_AXIS())
        self.rb.setTransform(agx.AffineMatrix4x4(q, agx.Vec3(x,y,z)))

    def step(self, dt=1/60.0):
        self.sim.stepForward(dt)

    def read_points(self):
        view = self.output.view()
        pts=[]
        for i in range(view.size()):
            v = view.value(i)
            x,y,z,I = float(v.x()), float(v.y()), float(v.z()), float(v.w())
            if isfinite(x) and isfinite(y) and isfinite(z) and isfinite(I):
                pts.append((x,y,z,I))
        return pts

class NodePub(Node):
    def __init__(self, use_agx: bool, dt=1/60.0, pub_hz=10.0):
        super().__init__('agx_lidar_pub')
        # TF: map -> agx_lidar identity
        self.tf = tf2_ros.StaticTransformBroadcaster(self)
        t=TransformStamped(); t.header.frame_id='map'; t.child_frame_id='agx_lidar'; t.transform.rotation.w=1.0
        self.tf.sendTransform(t)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, durability=DurabilityPolicy.VOLATILE)
        self.pub = self.create_publisher(PointCloud2, 'lidar/points', qos)
        self.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        self.sim = None
        if use_agx:
            try:
                agx, agxSDK, agxCollide, agxSensor = _try_import_agx()
                self.sim = LidarSim(agx, agxSDK, agxCollide, agxSensor, self.get_logger())
                self.get_logger().info("AGX LiDAR initialized OK.")
            except Exception as e:
                self.get_logger().error(f"AGX LiDAR init FAILED: {e}")
                self.get_logger().error(traceback.format_exc())
                self.get_logger().warning("Falling back to synthetic cloud.")
                self.sim = None
        else:
            self.get_logger().warning("AGX disabled by flag; publishing synthetic cloud.")

        self.dt = dt
        self.steps = max(1, int((1.0/pub_hz)/dt))
        self.timer = self.create_timer(1.0/pub_hz, self.on_timer)

    def _synthetic_pts(self):
        pts=[]; N=12; span=0.6
        for i in range(N):
            x=(i/(N-1)-0.5)*span
            for j in range(N):
                y=(j/(N-1)-0.5)*span
                for k in range(N):
                    z=(k/(N-1)-0.5)*span
                    pts.append((x,y,z,1.0))
        return pts

    def on_timer(self):
        try:
            if self.sim:
                for _ in range(self.steps):
                    self.sim.step(self.dt)
                pts = self.sim.read_points()
            else:
                pts = self._synthetic_pts()

            hdr = Header(); hdr.stamp=self.get_clock().now().to_msg(); hdr.frame_id='agx_lidar'
            msg = point_cloud2.create_cloud(hdr, self.fields, pts)
            self.pub.publish(msg)
            self.get_logger().info(f"Published {len(pts)} points")
        except Exception as e:
            self.get_logger().error(f"Timer exception: {e}")
            self.get_logger().error(traceback.format_exc())

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--enable-agx', action='store_true', help='Enable AGX LiDAR (GPU raytracing).')
    ap.add_argument('--force-fallback', action='store_true', help='Force synthetic cloud.')
    ap.add_argument('--hz', type=float, default=10.0)
    args = ap.parse_args()

    use_agx = args.enable_agx and not args.force_fallback
    rclpy.init()
    n = NodePub(use_agx=use_agx, pub_hz=args.hz)
    try:
        rclpy.spin(n)
    finally:
        n.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
