import os
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import rclpy
import xacro
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker


def find_root_link(urdf_str: str) -> str:
    """Return the URDF link that is not a child of any joint."""
    robot = ET.fromstring(urdf_str)
    links = {link.get("name") for link in robot.findall("link")}
    children = {joint.find("child").get("link") for joint in robot.findall("joint")}
    roots = links - children
    if len(roots) != 1:
        raise RuntimeError(f"Expected exactly one root link, found: {roots}")
    return roots.pop()


class ElkapodMetrics(Node):
    def __init__(self):
        super().__init__("elkapod_metrics")

        # --- parameters -------------------------------------------------------
        self.declare_parameter("description_package", "elkapod_description")
        self.declare_parameter("xacro_file", "urdf/elkapod.urdf.xacro")
        # Same args as in your launch file, as "name:=value" strings
        self.declare_parameter("xacro_args", ["sim_mode:=true", "fcp_joint_type:=fixed"])
        self.declare_parameter("marker_size", 0.03)

        pkg = self.get_parameter("description_package").value
        rel_path = self.get_parameter("xacro_file").value
        xacro_args = self.get_parameter("xacro_args").value
        self.marker_size = float(self.get_parameter("marker_size").value)

        # --- model ------------------------------------------------------------
        xacro_path = os.path.join(get_package_share_directory(pkg), rel_path)
        mappings = dict(arg.split(":=", 1) for arg in xacro_args)
        urdf_str = xacro.process_file(xacro_path, mappings=mappings).toxml()

        self.model = pin.buildModelFromXML(urdf_str, pin.JointModelFreeFlyer())
        self.data = self.model.createData()
        self.total_mass = pin.computeTotalMass(self.model)

        # Base stays at identity pose -> CoM is expressed in the URDF root link frame,
        # and RViz places it in the world via TF published by robot_state_publisher.
        self.root_frame = find_root_link(urdf_str)
        self.q = pin.neutral(self.model)

        # joint name -> (index in q, nq). Joint 0 = universe, 1 = free-flyer.
        self.joint_idx = {}
        for jid in range(2, self.model.njoints):
            joint = self.model.joints[jid]
            self.joint_idx[self.model.names[jid]] = (joint.idx_q, joint.nq)
        self._checked_names = False

        self.get_logger().info(
            f"Model loaded: mass={self.total_mass:.3f} kg, nq={self.model.nq}, "
            f"nv={self.model.nv}, {len(self.joint_idx)} joints, root frame '{self.root_frame}'"
        )

        # --- ROS interfaces ---------------------------------------------------
        self.com_pub = self.create_publisher(PointStamped, "~/com", 10)
        self.marker_pub = self.create_publisher(Marker, "~/com_marker", 10)
        self.create_subscription(
            JointState, "/joint_states", self.on_joint_states, qos_profile_sensor_data
        )

    def on_joint_states(self, msg: JointState):
        if len(msg.position) != len(msg.name):
            return

        if not self._checked_names:
            missing = set(self.joint_idx) - set(msg.name)
            if missing:
                self.get_logger().warn(
                    f"Joints not present in /joint_states (kept at 0): {sorted(missing)}"
                )
            self._checked_names = True

        for name, pos in zip(msg.name, msg.position):
            entry = self.joint_idx.get(name)
            if entry is None:
                continue
            idx, nq = entry
            if nq == 1:
                self.q[idx] = pos
            else:  # continuous joint stored as (cos, sin)
                self.q[idx] = np.cos(pos)
                self.q[idx + 1] = np.sin(pos)

        com = pin.centerOfMass(self.model, self.data, self.q).copy()

        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        self.publish(com, stamp)

    def publish(self, com: np.ndarray, stamp):
        point = PointStamped()
        point.header.frame_id = self.root_frame
        point.header.stamp = stamp
        point.point.x, point.point.y, point.point.z = map(float, com)
        self.com_pub.publish(point)

        marker = Marker()
        marker.header = point.header
        marker.ns = "center_of_mass"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position = point.point
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = self.marker_size
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.1, 0.1, 0.9
        self.marker_pub.publish(marker)


def main():
    rclpy.init()
    node = ElkapodMetrics()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()