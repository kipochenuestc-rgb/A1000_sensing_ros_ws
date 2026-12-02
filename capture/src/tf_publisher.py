"""Static calibrated rig TF plus /odom TF when no other broadcaster owns that edge.
Does not change, re-publish or filter odometry. Does not produce sensor data.
"""
import json, time, math
from topic_names import SENSING_NAMESPACE, topic
from collections import deque
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

class RigTF(Node):
    def __init__(self):
        super().__init__('hasco_native_tf', namespace=SENSING_NAMESPACE)
        self.dynamic = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.external_seen = -float('inf')
        self.sent_keys = deque(maxlen=256)
        self.create_subscription(TFMessage, '/tf', self.see_tf, qos_profile_sensor_data)
        self.create_subscription(Odometry, topic('/odom'), self.odom, qos_profile_sensor_data)
        rows = json.loads((Path(__file__).resolve().parents[2]/'calibration/static_tf.json').read_text())
        rows.append(dict(parent='perception_ground', child='hasco_lidar', translation=[0,0,0], quaternion=[0,0,0,1]))
        transforms = []
        for row in rows:
            t=TransformStamped(); t.header.stamp=self.get_clock().now().to_msg()
            t.header.frame_id=row['parent']; t.child_frame_id=row['child']
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z=map(float,row['translation'])
            t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,row['quaternion'])
            transforms.append(t)
        self.static.sendTransform(transforms)
        self.get_logger().info('已发布 13 条静态 TF；厂家拼接 hasco_lidar 与 perception_ground 重合。')
    @staticmethod
    def key(t):
        return (t.header.frame_id,t.child_frame_id,t.header.stamp.sec,t.header.stamp.nanosec)
    def see_tf(self,msg):
        # This board's Humble rclpy only passes the message (no MessageInfo).
        # Ignore our own sent stamps; any other odom edge is an external owner.
        if any(t.header.frame_id=='odom' and t.child_frame_id=='rear_axle' and self.key(t) not in self.sent_keys for t in msg.transforms):
            self.external_seen=time.monotonic()
    def odom(self,msg):
        if time.monotonic()-self.external_seen<1.0 or any(p.node_name=='chassis_node' for p in self.get_publishers_info_by_topic('/tf')):
            return
        if msg.header.frame_id!='odom' or msg.child_frame_id!='rear_axle':
            self.get_logger().warning('未广播里程 TF：/odom frame 应为 odom -> rear_axle', throttle_duration_sec=10)
            return
        p=msg.pose.pose
        vals=[p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]
        norm=sum(v*v for v in vals[3:])
        if not all(math.isfinite(v) for v in vals) or abs(norm-1)>0.05:
            return
        t=TransformStamped();t.header=msg.header;t.child_frame_id=msg.child_frame_id
        t.transform.translation.x=p.position.x;t.transform.translation.y=p.position.y;t.transform.translation.z=p.position.z
        t.transform.rotation=p.orientation
        self.sent_keys.append(self.key(t))
        self.dynamic.sendTransform(t)

def main():
    rclpy.init(); node=RigTF()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
