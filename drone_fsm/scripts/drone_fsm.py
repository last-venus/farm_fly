#!/usr/bin/env python3
# coding=utf-8 

import rospy
from mavros_msgs.msg import State
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Path
import math
import time

class DroneFSM:
    def __init__(self):
        rospy.init_node("drone_fsm_node", anonymous=True)

        # MAVROS 状态与位姿
        self.current_state = State()
        self.pose = PoseStamped()
        rospy.Subscriber("/mavros/state", State, self.state_cb)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self.pose_cb)

        # 发布控制位置
        self.setpoint_pub = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped, queue_size=10)

        # 发布轨迹
        self.path_pub = rospy.Publisher("/drone_path", Path, queue_size=10)

        # 服务客户端
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        self.rate = rospy.Rate(50)  # 提高发布频率，加快进入 OFFBOARD
        self.state = "WAIT"
        self.tolerance = 0.5  # 位置误差容忍度

        # 起飞高度
        self.takeoff_height = 5.0

        # 当前航点索引
        self.wp_index = 0

        # 初始目标
        self.target = PoseStamped()
        self.target.pose.position.x = 0
        self.target.pose.position.y = 0
        self.target.pose.position.z = self.takeoff_height

        # 航点
        self.path = self.load_waypoints_from_rosparam()

        # 启动时持续发布初始 setpoint
        rospy.Timer(rospy.Duration(0.02), self.publish_setpoint)  # 50 Hz

    def load_waypoints_from_rosparam(self):
        if not rospy.has_param("~waypoints"):
            rospy.logerr("参数 ~waypoints 未找到")
            return []

        wps = rospy.get_param("~waypoints")
        path = []
        for p in wps:
            if len(p) >= 3:
                path.append((float(p[0]), float(p[1]), float(p[2])))
        rospy.loginfo(f"✅ 从 ROS 参数加载 {len(path)} 个航点")
        
        # 发布轨迹
        self.publish_path(path)
        
        return path

    def publish_path(self, waypoints):
        path_msg = Path()
        path_msg.header.stamp = rospy.Time.now()
        path_msg.header.frame_id = "map"
        
        for wp in waypoints:
            pose = PoseStamped()
            pose.header.stamp = path_msg.header.stamp
            pose.header.frame_id = path_msg.header.frame_id
            pose.pose.position.x = wp[0]
            pose.pose.position.y = wp[1]
            pose.pose.position.z = wp[2]
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
            
        # 持续发布几次确保接收方收到
        for i in range(10):
            self.path_pub.publish(path_msg)
            rospy.sleep(0.1)

    def state_cb(self, msg):
        self.current_state = msg

    def pose_cb(self, msg):
        self.pose = msg

    def reached(self, target):
        dx = self.pose.pose.position.x - target.pose.position.x
        dy = self.pose.pose.position.y - target.pose.position.y
        dz = self.pose.pose.position.z - target.pose.position.z
        dist = math.sqrt(dx*dx + dy*dy + dz*dz)
        return dist < self.tolerance

    def publish_setpoint(self, event):
        # 持续发布当前目标点
        self.setpoint_pub.publish(self.target)

    def run(self):
        rospy.loginfo("Waiting for FCU connection...")
        while not rospy.is_shutdown() and not self.current_state.connected:
            self.rate.sleep()
        rospy.loginfo("✅ FCU connected!")

        last_req = rospy.Time.now()

        while not rospy.is_shutdown():
            # === WAIT 状态 ===
            if self.state == "WAIT":
                rospy.loginfo_throttle(1, "[FSM] Waiting for OFFBOARD mode...")
                # 同时尝试进入 OFFBOARD 和解锁
                if (rospy.Time.now() - last_req > rospy.Duration(0.5)):
                    self.set_mode_client(custom_mode="OFFBOARD")
                    self.arming_client(True)
                    last_req = rospy.Time.now()
                if self.current_state.mode == "OFFBOARD" and self.current_state.armed:
                    self.state = "TAKEOFF"
                    rospy.loginfo("[FSM] → TAKEOFF")

            # === TAKEOFF ===
            elif self.state == "TAKEOFF":
                self.target.pose.position.x = 0
                self.target.pose.position.y = 0
                self.target.pose.position.z = self.takeoff_height
                if self.reached(self.target):
                    rospy.loginfo("[FSM] Takeoff complete → MOVE")
                    self.state = "MOVE"
                    self.wp_index = 0

            # === MOVE ===
            elif self.state == "MOVE":
                if self.wp_index < len(self.path):
                    x, y, z = self.path[self.wp_index]
                    self.target.pose.position.x = x
                    self.target.pose.position.y = y
                    self.target.pose.position.z = z

                    if self.reached(self.target):
                        rospy.loginfo(f"[FSM] Reached waypoint {self.wp_index}: ({x:.1f},{y:.1f},{z:.1f}) ✅")
                        self.wp_index += 1
                        time.sleep(0.5)
                else:
                    rospy.loginfo("[FSM] All waypoints complete → LAND")
                    self.state = "LAND"

            # === LAND ===
            elif self.state == "LAND":
                self.set_mode_client(custom_mode="AUTO.LAND")
                rospy.loginfo("[FSM] Landing...")
                break

            self.rate.sleep()


if __name__ == "__main__":
    try:
        fsm = DroneFSM()
        fsm.run()
    except rospy.ROSInterruptException:
        pass

