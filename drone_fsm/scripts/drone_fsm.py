#!/usr/bin/env python3
# coding=utf-8

# 添加避障功能
# 添加仿地飞行功能
# 修改实现航向功能

import rospy
from mavros_msgs.msg import State
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Path
import math
import tf.transformations as tft
import open3d as o3d
import numpy as np
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2
from collections import deque


class DroneFSM:
    def __init__(self):
        rospy.init_node("drone_fsm_node", anonymous=True)

        # ======== MAVROS 状态与位姿 ========
        self.current_state = State()
        self.pose = PoseStamped()

        rospy.Subscriber("/mavros/state", State, self.state_cb)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self.pose_cb)
        rospy.Subscriber("/lidar_world_merged", PointCloud2, self.cloud_cb, queue_size=1)

        # ======== 发布器 ========
        self.setpoint_pub = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.path_pub = rospy.Publisher("/drone_path", Path, queue_size=10)

        # ======== 服务客户端 ========
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        self.rate = rospy.Rate(50)
        self.state = "WAIT"

        # ======== ROS 参数 ========
        self.takeoff_height = rospy.get_param("~takeoff_height", 5.0)
        self.stop_duration = rospy.get_param("~stop_duration", 1.0)
        self.takeoff_yaw_param = rospy.get_param("~takeoff_yaw", None)
        self.land_yaw_param = rospy.get_param("~land_yaw", None)
        self.tolerance = rospy.get_param("~tolerance", 1.0)
        self.land_height = rospy.get_param("~land_height", 1.0)

        # 仿地飞行参数
        self.follow_height = rospy.get_param("~follow_height", 2.5)
        self.search_radius = rospy.get_param("~search_radius", 2.5)
        self.max_climb_rate = rospy.get_param("~max_climb_rate", 0.8)
        self.max_descend_rate = rospy.get_param("~max_descend_rate", 0.2)

        # ===== 点云缓存 =====
        self.cloud_buffer = deque(maxlen=10)
        self.latest_cloud_time = None
        self.smooth_z = None

        # ======== 状态变量 ========
        self.wp_index = 0
        self.stop_start_time = None
        self.init_yaw_received = False
        self.takeoff_yaw_set = False
        self.land_cmd_sent = False

        # ======== 目标位姿 ========
        self.target = PoseStamped()
        self.set_target_position(0, 0, self.takeoff_height)

        # ======== 航点 ========
        self.path = self.load_waypoints_from_rosparam()

        # ======== 定时发布 setpoint ========
        rospy.Timer(rospy.Duration(0.02), self.publish_setpoint)

    # ================= 回调函数 =================
    def state_cb(self, msg):
        self.current_state = msg

    def pose_cb(self, msg):
        self.pose = msg
        if not self.init_yaw_received:
            q = msg.pose.orientation
            (_, _, self.init_yaw) = tft.euler_from_quaternion([q.x, q.y, q.z, q.w])
            self.init_yaw_received = True
            rospy.loginfo("✅ 初始航向记录: %.2f rad", self.init_yaw)

    def cloud_cb(self, msg):
        gen = pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        pts = np.array(list(gen))
        if pts.shape[0] < 50:
            return

        # 取无人机周围区域
        px = self.pose.pose.position.x
        py = self.pose.pose.position.y

        xmin = px - self.search_radius
        xmax = px + self.search_radius
        ymin = py - self.search_radius
        ymax = py + self.search_radius

        mask = (
            (pts[:, 0] > xmin) & (pts[:, 0] < xmax) &
            (pts[:, 1] > ymin) & (pts[:, 1] < ymax)
        )
        local_pts = pts[mask]

        if local_pts.shape[0] < 10:
            return

        self.cloud_buffer.append(local_pts)
        self.latest_cloud_time = rospy.Time.now()

    # ================= 基础工具函数 =================
    def set_target_position(self, x, y, z):
        self.target.pose.position.x = x
        self.target.pose.position.y = y
        self.target.pose.position.z = z

    def set_target_yaw(self, yaw):
        q = tft.quaternion_from_euler(0, 0, yaw)
        self.target.pose.orientation.x = q[0]
        self.target.pose.orientation.y = q[1]
        self.target.pose.orientation.z = q[2]
        self.target.pose.orientation.w = q[3]

    def compute_yaw(self, p1, p2):
        return math.atan2(p2[1] - p1[1], p2[0] - p1[0])

    def reached(self, target):
        dx = self.pose.pose.position.x - target.pose.position.x
        dy = self.pose.pose.position.y - target.pose.position.y
        dz = self.pose.pose.position.z - target.pose.position.z
        return math.sqrt(dx * dx + dy * dy + dz * dz) < self.tolerance

    # ================= 航点加载 =================
    def load_waypoints_from_rosparam(self):
        if not rospy.has_param("~waypoints"):
            rospy.logwarn("未找到 ~waypoints 参数")
            return []

        wps = rospy.get_param("~waypoints")
        path = []

        for p in wps:
            if len(p) >= 3:
                path.append((float(p[0]), float(p[1]), float(p[2])))

        rospy.loginfo("✅ 加载航点数: %d", len(path))
        self.publish_path(path)
        return path

    def publish_path(self, waypoints):
        path_msg = Path()
        path_msg.header.stamp = rospy.Time.now()
        path_msg.header.frame_id = "map"

        for wp in waypoints:
            pose = PoseStamped()
            pose.header.stamp = path_msg.header.stamp
            pose.header.frame_id = "map"
            pose.pose.position.x = wp[0]
            pose.pose.position.y = wp[1]
            pose.pose.position.z = wp[2]
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        for _ in range(10):
            self.path_pub.publish(path_msg)
            rospy.sleep(0.1)

    # ================= 定时发布 =================
    def publish_setpoint(self, event):
        self.setpoint_pub.publish(self.target)

    # ================= 主状态机 =================
    def run(self):
        rospy.loginfo("Waiting for FCU connection...")
        while not rospy.is_shutdown() and not self.current_state.connected:
            self.rate.sleep()
        rospy.loginfo("✅ FCU connected!")

        last_req = rospy.Time.now()

        while not rospy.is_shutdown():

            # ===== WAIT =====
            if self.state == "WAIT":
                rospy.loginfo_throttle(1, "[FSM] Waiting for OFFBOARD...")

                if rospy.Time.now() - last_req > rospy.Duration(0.5):
                    self.set_mode_client(custom_mode="OFFBOARD")
                    self.arming_client(True)
                    last_req = rospy.Time.now()

                if self.current_state.mode == "OFFBOARD" and self.current_state.armed:
                    self.state = "TAKEOFF"
                    rospy.loginfo("[FSM] → TAKEOFF")

            # ===== TAKEOFF =====
            elif self.state == "TAKEOFF":
                self.set_target_position(0, 0, self.takeoff_height)

                if self.init_yaw_received and not self.takeoff_yaw_set:
                    if self.takeoff_yaw_param is not None:
                        yaw = float(self.takeoff_yaw_param)
                        src = "参数"
                    elif len(self.path) >= 2:
                        yaw = self.compute_yaw(self.path[0], self.path[1])
                        src = "航点"
                    else:
                        yaw = self.init_yaw
                        src = "初始航向"

                    rospy.loginfo("✅ 起飞航向来源: %s (%.2f rad)", src, yaw)
                    self.set_target_yaw(yaw)
                    self.takeoff_yaw_set = True

                if self.reached(self.target):
                    rospy.loginfo("[FSM] Takeoff complete → MOVE")
                    self.state = "MOVE"
                    self.wp_index = 0
                    self.stop_start_time = None

            # ===== MOVE =====
            elif self.state == "MOVE":
                if self.wp_index < len(self.path):
                    x, y, z = self.path[self.wp_index]
                    target_z = z  # 默认航点高度

                    # ===== 仿地飞行逻辑 =====
                    if len(self.cloud_buffer) >= 3 and self.latest_cloud_time is not None:
                        age = (rospy.Time.now() - self.latest_cloud_time).to_sec()
                        if age < 0.5:
                            merged = np.vstack(self.cloud_buffer)
                            zs = merged[:, 2]
                            if len(zs) > 20:
                                z_th = np.percentile(zs, 90)
                                high_pts = zs[zs >= z_th]
                                obstacle_z = np.mean(high_pts)

                                desired_z = obstacle_z + self.follow_height

                                if self.smooth_z is None:
                                    self.smooth_z = desired_z
                                else:
                                    dt = 1.0 / 50.0

                                    if desired_z > self.smooth_z:
                                        max_step = self.max_climb_rate * dt
                                    else:
                                        max_step = self.max_descend_rate * dt

                                    diff = desired_z - self.smooth_z
                                    diff = max(min(diff, max_step), -max_step)
                                    self.smooth_z += diff

                                target_z = max(self.smooth_z, z)

                    self.set_target_position(x, y, target_z)

                    # ===== 原航点逻辑 =====
                    if self.reached(self.target):
                        if self.stop_start_time is None:
                            self.stop_start_time = rospy.Time.now()
                            x, y, z = self.path[self.wp_index]
                            rospy.loginfo(f"[FSM] Reached WP {self.wp_index}: ({x:.1f},{y:.1f},{z:.1f}) ✅ Start stop timer")

                            if self.wp_index + 1 < len(self.path):
                                nx, ny, _ = self.path[self.wp_index + 1]
                                yaw = self.compute_yaw((x, y), (nx, ny))
                                self.set_target_yaw(yaw)

                        elif (rospy.Time.now() - self.stop_start_time).to_sec() >= self.stop_duration:
                            rospy.loginfo("[FSM] Stop complete → Next WP")
                            self.wp_index += 1
                            self.stop_start_time = None
                else:
                    self.state = "LAND"

            # ===== LAND =====
            elif self.state == "LAND":

                # 阶段 1：飞到预降高度
                if not self.land_cmd_sent:

                    if self.path:
                        lx, ly, _ = self.path[-1]
                    else:
                        lx = self.pose.pose.position.x
                        ly = self.pose.pose.position.y

                    self.set_target_position(lx, ly, self.land_height)

                    if self.land_yaw_param is not None:
                        yaw = self.land_yaw_param
                    elif len(self.path) >= 2:
                        yaw = self.compute_yaw(self.path[-2], self.path[-1])
                    else:
                        yaw = self.init_yaw

                    self.set_target_yaw(yaw)

                    if abs(self.pose.pose.position.z - self.land_height) < 0.2:
                        self.set_mode_client(custom_mode="AUTO.LAND")
                        self.land_cmd_sent = True
                        rospy.loginfo("[FSM] Switch to AUTO.LAND")

                # 阶段 2：等待触地
                else:
                    if self.pose.pose.position.z < 0.15:
                        rospy.loginfo_throttle(1, "[FSM] Landing...")

            self.rate.sleep()


if __name__ == "__main__":
    try:
        DroneFSM().run()
    except rospy.ROSInterruptException:
        pass

