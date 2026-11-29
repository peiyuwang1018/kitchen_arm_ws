#!/usr/bin/env python3
"""
Kitchen scene for MoveIt2
坐标转换：MATLAB → ROS → 绕Z旋转180°
  ROS_x = -MATLAB_y / 1000
  ROS_y =  MATLAB_x / 1000
  ROS_z =  MATLAB_z / 1000
"""
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject, PlanningScene, ObjectColor
from shape_msgs.msg import SolidPrimitive, Mesh, MeshTriangle
from geometry_msgs.msg import Pose, Point
import shape_msgs.msg
import math
import time
import struct
import os


# Physical installation correction: the kitchen assembly is 90 mm farther
# toward the wall than in the original CAD-derived scene coordinates.
KITCHEN_X_OFFSET = -0.090


class KitchenScene(Node):
    def __init__(self):
        super().__init__('kitchen_scene')
        self.scene_pub = self.create_publisher(
            PlanningScene, '/planning_scene', 10)

        self.mesh_dir = os.path.expanduser(
            '~/kitchen_arm_ws/src/kitchen_arm.SLDASM/meshes/scene')

        time.sleep(2.0)

        self.add_stove()
        self.add_wall()
        self.add_frying_pan()
        self.add_cooking_pot()
        self.add_pepper_bottle()
        self.add_tool_rack()

        self.get_logger().info(
            f'Kitchen scene loaded with X offset {KITCHEN_X_OFFSET:+.3f} m!')

    # ── 工具函数 ──────────────────────────────────────────────────────

    def make_object(self, id):
        obj = CollisionObject()
        obj.header.frame_id = "base_link"
        obj.id = id
        obj.operation = CollisionObject.ADD
        return obj

    def make_color(self, id, r, g, b, a=1.0):
        color = ObjectColor()
        color.id = id
        color.color.r = float(r)
        color.color.g = float(g)
        color.color.b = float(b)
        color.color.a = float(a)
        return color

    def make_pose(self, x, y, z, yaw=0.0):
        pose = Pose()
        pose.position.x = float(x) + KITCHEN_X_OFFSET
        pose.position.y = float(y)
        pose.position.z = float(z)
        pose.orientation.w = math.cos(yaw * 0.5)
        pose.orientation.z = math.sin(yaw * 0.5)
        pose.orientation.x = 0.0
        pose.orientation.y = 0.0
        return pose

    def conv(self, mx, my):
        """MATLAB坐标 → ROS坐标（绕Z旋转180°）单位mm→m"""
        return -my / 1000.0, mx / 1000.0

    def add_box(self, obj, sx, sy, sz, x, y, z, yaw=0.0):
        p = SolidPrimitive()
        p.type = SolidPrimitive.BOX
        p.dimensions = [float(sx), float(sy), float(sz)]
        obj.primitives.append(p)
        obj.primitive_poses.append(self.make_pose(x, y, z, yaw))

    def add_cylinder(self, obj, height, radius, x, y, z):
        p = SolidPrimitive()
        p.type = SolidPrimitive.CYLINDER
        p.dimensions = [float(height), float(radius)]
        obj.primitives.append(p)
        obj.primitive_poses.append(self.make_pose(x, y, z))

    def load_stl_binary(self, filepath):
        """读取 binary STL，返回 Mesh 消息，单位 mm→m (scale=0.001)"""
        mesh = Mesh()
        with open(filepath, 'rb') as f:
            f.read(80)  # header
            num_triangles = struct.unpack('<I', f.read(4))[0]
            for _ in range(num_triangles):
                f.read(12)  # normal
                verts = []
                for _ in range(3):
                    x, y, z = struct.unpack('<fff', f.read(12))
                    verts.append((x * 0.001, y * 0.001, z * 0.001))
                f.read(2)  # attribute

                tri = MeshTriangle()
                base = len(mesh.vertices)
                tri.vertex_indices = [base, base+1, base+2]
                mesh.triangles.append(tri)
                for vx, vy, vz in verts:
                    pt = Point()
                    pt.x = vx; pt.y = vy; pt.z = vz
                    mesh.vertices.append(pt)
        return mesh

    def add_mesh_object(self, id, filename, x, y, z, yaw=0.0, color=None):
        """从STL文件加载mesh并添加到场景"""
        filepath = os.path.join(self.mesh_dir, filename)
        if not os.path.exists(filepath):
            self.get_logger().error(f'STL not found: {filepath}')
            return

        mesh = self.load_stl_binary(filepath)
        obj = self.make_object(id)
        obj.meshes.append(mesh)
        obj.mesh_poses.append(self.make_pose(x, y, z, yaw))

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(obj)
        if color:
            scene.object_colors.append(color)
        self.scene_pub.publish(scene)
        self.get_logger().info(f'Added {id} from {filename}')

    def publish_object(self, obj, color=None):
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(obj)
        if color:
            scene.object_colors.append(color)
        self.scene_pub.publish(scene)

    # ── 场景物体 ──────────────────────────────────────────────────────

    def add_stove(self):
        obj = self.make_object("stove")
        self.add_box(obj, 0.340, 0.640, 0.036, 0.0, 0.0, -0.018)
        color = self.make_color("stove", 0.12, 0.12, 0.12)
        self.publish_object(obj, color)
        self.get_logger().info('Added stove')

    def add_wall(self):
        obj = self.make_object("wall")
        self.add_box(obj, 0.020, 0.660, 0.330, -0.345, 0.0, 0.165)
        color = self.make_color("wall", 0.87, 0.90, 0.95, 0.8)
        self.publish_object(obj, color)
        self.get_logger().info('Added wall')

    def add_frying_pan(self):
        # MATLAB: center=[240, 88, 0] → base ROS x=-0.088, y=0.240.
        # The installation correction is applied centrally by make_pose().
        rx, ry = self.conv(240, 88)
        color = self.make_color("frying_pan", 0.2, 0.4, 0.8)
        # STL以锅底圆心为原点，Z朝上，直接放置
        self.add_mesh_object("frying_pan", "Frypan_285mm.stl",
            rx, ry, 0.0,
            yaw=0.0,
            color=color
        )

    def add_cooking_pot(self):
        # MATLAB: center=[-240, 88, 0] → base ROS x=-0.088, y=-0.240.
        # The installation correction is applied centrally by make_pose().
        rx, ry = self.conv(-240, 88)
        color = self.make_color("cooking_pot", 0.9, 0.5, 0.1)
        self.add_mesh_object("cooking_pot", "Pot_Body_220mm.stl",
            rx, ry, 0.0,
            yaw=0.0,
            color=color
        )

    def add_pepper_bottle(self):
        rx, ry = self.conv(50, 310)
        obj = self.make_object("pepper_bottle")
        self.add_cylinder(obj, 0.120, 0.020, rx, ry, 0.060)
        color = self.make_color("pepper_bottle", 0.9, 0.85, 0.1)
        self.publish_object(obj, color)
        self.get_logger().info('Added pepper bottle')

    def add_tool_rack(self):
        rx1, ry1 = self.conv(0, 328)
        rx2, ry2 = self.conv(0, 300)
        obj = self.make_object("tool_rack")
        self.add_box(obj, 0.020, 0.350, 0.020, rx1, ry1, 0.230)
        self.add_box(obj, 0.020, 0.350, 0.020, rx2, ry2, 0.110)
        color = self.make_color("tool_rack", 0.5, 0.5, 0.5)
        self.publish_object(obj, color)
        self.get_logger().info('Added tool rack')


def main():
    rclpy.init()
    node = KitchenScene()
    rclpy.spin_once(node, timeout_sec=1.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
