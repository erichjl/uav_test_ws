#!/usr/bin/env python3
import rospy
import csv
import math
import numpy as np
from geometry_msgs.msg import PoseStamped
from tf.transformations import quaternion_from_euler
from mavros_msgs.srv import CommandBool, SetMode
from mavros_msgs.msg import State

class TrajectoryFollower:
    def __init__(self, csv_path):
        rospy.init_node("trajectory_follower", anonymous=True)
        self.pub = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.state_sub = rospy.Subscriber("/mavros/state", State, self.state_cb)
        self.current_state = State()

        self.rate_hz = 50.0
        self.rate = rospy.Rate(self.rate_hz)

        # MAVROS 服务
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        # 轨迹数据
        self.traj = self.load_csv(csv_path)
        self.total_time = sum([seg[0] for seg in self.traj])
        self.segment_start_times = self.compute_segment_start_times()
        self.traj_points = self.sample_trajectory(dt=1.0 / self.rate_hz)

    def state_cb(self, msg):
        self.current_state = msg

    def load_csv(self, file_name):
        traj_segments = []
        with open(file_name, "r") as file:
            reader = csv.reader(file)
            next(reader)  # 跳过表头
            for row in reader:
                if not row:
                    continue
                row = list(map(float, row))
                duration = row[0]
                coeffs = row[1:]
                if len(coeffs) != 24:
                    rospy.logwarn(f"轨迹系数数量不正确，期望24，实际{len(coeffs)}")
                    continue
                x_coef = coeffs[0:8]
                y_coef = coeffs[8:16]
                z_coef = coeffs[16:24]
                traj_segments.append((duration, x_coef, y_coef, z_coef))
        return traj_segments

    def compute_segment_start_times(self):
        start_times = []
        t_cum = 0.0
        for seg in self.traj:
            start_times.append(t_cum)
            t_cum += seg[0]
        return start_times

    def find_segment_index(self, t):
        for i in range(len(self.segment_start_times)):
            if i == len(self.segment_start_times) - 1:
                return i
            if self.segment_start_times[i] <= t < self.segment_start_times[i + 1]:
                return i
        return len(self.segment_start_times) - 1

    def poly_eval(self, coeffs, t):
        return sum(c * (t ** i) for i, c in enumerate(coeffs))

    def poly_derivative_eval(self, coeffs, t):
        return sum(i * c * (t ** (i - 1)) for i, c in enumerate(coeffs) if i > 0)

    def sample_trajectory(self, dt=0.02):
        points = []
        t = 0.0
        self.last_psi = -np.pi / 2  # 初始化上一个psi
        while t <= self.total_time + 1e-5:
            i = self.find_segment_index(t)
            seg_start = self.segment_start_times[i]
            duration, x_coef, y_coef, z_coef = self.traj[i]

            x = self.poly_eval(x_coef, t)
            y = self.poly_eval(y_coef, t)
            z = self.poly_eval(z_coef, t)

            vx = self.poly_derivative_eval(x_coef, t)
            vy = self.poly_derivative_eval(y_coef, t)

            raw_psi = np.arctan2(vy, vx) - np.pi / 2

            # ---- 限制角度跳变，保持平滑 ----
            if self.last_psi is not None:
                diff = raw_psi - self.last_psi
                # 将diff限制在[-pi, pi]范围
                diff = (diff + np.pi) % (2 * np.pi) - np.pi
                smoothed_psi = self.last_psi + diff
            else:
                smoothed_psi = raw_psi

            self.last_psi = smoothed_psi

            quat = quaternion_from_euler(0, 0, smoothed_psi)
            points.append((x, y, z, quat))
            t += dt

        return points

    def send_initial_setpoints(self):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.z = 1.0
        pose.pose.orientation.w = 1.0
        for _ in range(100):  # 2秒 @ 50Hz
            self.pub.publish(pose)
            self.rate.sleep()

    def arm_and_offboard(self):
        while not rospy.is_shutdown():
            if self.current_state.mode != "OFFBOARD":
                self.set_mode_client(base_mode=0, custom_mode="OFFBOARD")
            elif not self.current_state.armed:
                self.arming_client(True)

            pose = PoseStamped()
            pose.header.stamp = rospy.Time.now()
            pose.header.frame_id = "map"
            pose.pose.position.z = 1.0
            pose.pose.orientation.w = 1.0
            self.pub.publish(pose)

            if self.current_state.mode == "OFFBOARD" and self.current_state.armed:
                rospy.loginfo("Vehicle armed and in OFFBOARD mode.")
                break

            self.rate.sleep()

    def follow_trajectory_loop(self):
        rospy.loginfo("Trajectory follower starting.")
        
        # Step 1: 提前发布一些 setpoints 以激活 OFFBOARD 模式
        self.send_initial_setpoints()
        
        # Step 2: Arm + OFFBOARD 模式
        # self.arm_and_offboard()

        # Step 3: 在初始位置悬停一段时间（3 秒）
        hover_duration = 10.0  # 秒
        start_hover = rospy.Time.now()
        first_point = self.traj_points[0]
        rospy.loginfo("Hovering at initial position for %.1f seconds..." % hover_duration)

        while (rospy.Time.now() - start_hover).to_sec() < hover_duration and not rospy.is_shutdown():
            x, y, z, quat = first_point
            pose_msg = PoseStamped()
            pose_msg.header.stamp = rospy.Time.now()
            pose_msg.header.frame_id = "map"
            pose_msg.pose.position.x = x
            pose_msg.pose.position.y = y
            pose_msg.pose.position.z = z
            pose_msg.pose.orientation.x = quat[0]
            pose_msg.pose.orientation.y = quat[1]
            pose_msg.pose.orientation.z = quat[2]
            pose_msg.pose.orientation.w = quat[3]
            self.pub.publish(pose_msg)
            self.rate.sleep()

        # Step 4: 开始轨迹追踪
        rospy.loginfo("Starting trajectory tracking.")
        start_time = rospy.Time.now()
        n_points = len(self.traj_points)

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start_time).to_sec()
            index = min(int(elapsed * self.rate_hz), n_points - 1)
            x, y, z, quat = self.traj_points[index]

            pose_msg = PoseStamped()
            pose_msg.header.stamp = rospy.Time.now()
            pose_msg.header.frame_id = "map"
            pose_msg.pose.position.x = x
            pose_msg.pose.position.y = y
            pose_msg.pose.position.z = z
            pose_msg.pose.orientation.x = quat[0]
            pose_msg.pose.orientation.y = quat[1]
            pose_msg.pose.orientation.z = quat[2]
            pose_msg.pose.orientation.w = quat[3]

            self.pub.publish(pose_msg)
            self.rate.sleep()

if __name__ == "__main__":
    try:
        csv_path = "/home/hjl/uav_test_ws/src/offboard/scripts/csv_folder/weighted_bicopter_traj_3.csv"
        follower = TrajectoryFollower(csv_path)
        follower.follow_trajectory_loop()
    except rospy.ROSInterruptException:
        pass
