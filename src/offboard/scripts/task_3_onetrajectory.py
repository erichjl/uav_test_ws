#!/usr/bin/env python3
import rospy
import csv
import math
import numpy as np
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, SetMode

class TrajectoryFollower:
    def __init__(self, csv_path):
        rospy.init_node("trajectory_follower", anonymous=True)
        self.pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
        self.state_sub = rospy.Subscriber("/mavros/state", State, self.state_cb)
        self.current_state = State()

        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        self.rate_hz = 50.0
        self.rate = rospy.Rate(self.rate_hz)
        self.psi_expect, self.traj = self.load_csv(csv_path)
        self.total_time = sum([seg[0] for seg in self.traj])
        self.segment_start_times = self.compute_segment_start_times()
        self.traj_points = self.sample_trajectory(dt=1.0 / self.rate_hz)

    def state_cb(self, msg):
        self.current_state = msg

    def load_csv(self, file_name):
        psi = []
        traj_segments = []
        with open(file_name, "r") as file:
            reader = csv.reader(file)
            next(reader)  # header
            psi_row = next(reader)
            psi = list(map(float, psi_row))
            next(reader)  # duration + coef header
            for row in reader:
                if not row:
                    continue
                row = list(map(float, row))
                duration = row[0]
                coeffs = row[1:]
                x_coef = coeffs[0:8]
                y_coef = coeffs[8:16]
                z_coef = coeffs[16:24]
                traj_segments.append((duration, x_coef, y_coef, z_coef))
        return psi, traj_segments

    def compute_segment_start_times(self):
        times = []
        t = 0.0
        for seg in self.traj:
            times.append(t)
            t += seg[0]
        return times

    def find_segment_index(self, t):
        for i in range(len(self.segment_start_times) - 1):
            if self.segment_start_times[i] <= t < self.segment_start_times[i + 1]:
                return i
        return len(self.segment_start_times) - 1

    def sample_trajectory(self, dt):
        points = []
        t = 0.0
        psi_last = 0.0
        while t <= self.total_time + 1e-5:
            i = self.find_segment_index(t)
            seg_start = self.segment_start_times[i]
            duration, x_coef, y_coef, z_coef = self.traj[i]

            def poly_eval(c, t): return sum(c[k] * t ** k for k in range(len(c)))
            def poly_deriv(c, t): return sum(k * c[k] * t ** (k - 1) for k in range(1, len(c)))
            def poly_2deriv(c, t): return sum(k * (k - 1) * c[k] * t ** (k - 2) for k in range(2, len(c)))

            x = poly_eval(x_coef, t)
            y = poly_eval(y_coef, t)
            z = poly_eval(z_coef, t)
            vx = poly_deriv(x_coef, t)
            vy = poly_deriv(y_coef, t)
            vz = poly_deriv(z_coef, t)
            ax = poly_2deriv(x_coef, t)
            ay = poly_2deriv(y_coef, t)
            az = poly_2deriv(z_coef, t)

            raw_psi = math.atan2(vy, vx)
            psi = raw_psi + 2 * np.pi * round((self.psi_expect[i] + np.pi / 2 - raw_psi) / (2 * np.pi)) - np.pi / 2

            # 对齐候选 yaw 值，使其与期望角度一致
            candidate = raw_psi + 2 * np.pi * round((self.psi_expect[i] + np.pi / 2 - raw_psi) / (2 * np.pi)) - np.pi / 2
            max_yaw_rate = 80.0  # 最大允许的 yaw 变化率 (rad/s)
            if i == 0:
                psi = candidate
                psi_last = psi
            else:
                yaw_prev = psi_last
                # 计算差值并 wrap 到 [-π, π]
                yaw_diff = candidate - yaw_prev
                yaw_rate = abs(yaw_diff / dt) if dt > 1e-6 else float('inf')

                # 必须满足两个条件：
                # 1. 候选值不能大于上一值（保持递减）
                # 2. yaw 变化率不能太大
                if candidate <= yaw_prev and yaw_rate <= max_yaw_rate:
                    psi = candidate
                    psi_last = psi
                else:
                    psi = psi_last
                    psi_last = psi


            points.append((x, y, z, vx, vy, vz, ax, ay, az, psi))
            t += dt
        return points

    def send_initial_setpoints(self):
        msg = PositionTarget()
        msg.coordinate_frame = msg.FRAME_LOCAL_NED
        msg.type_mask = msg.IGNORE_YAW_RATE | msg.IGNORE_VX | msg.IGNORE_VY | msg.IGNORE_VZ | msg.IGNORE_YAW
        msg.position.z = 1.0
        for _ in range(100):
            msg.header.stamp = rospy.Time.now()
            self.pub.publish(msg)
            self.rate.sleep()

    def arm_and_offboard(self):
        while not rospy.is_shutdown():
            if self.current_state.mode != "OFFBOARD":
                self.set_mode_client(base_mode=0, custom_mode="OFFBOARD")
            elif not self.current_state.armed:
                self.arming_client(True)

            self.send_initial_setpoints()
            if self.current_state.mode == "OFFBOARD" and self.current_state.armed:
                rospy.loginfo("Vehicle armed and in OFFBOARD mode")
                break
            self.rate.sleep()

    def follow_trajectory_loop(self):
        rospy.loginfo("Starting trajectory...")
        self.send_initial_setpoints()
        # self.arm_and_offboard()

        hover_start_duration = 10.0  # 起飞后先悬停几秒
        hover_start_time = rospy.Time.now()
        last_msg = self.traj_points[0]
        x, y, z, _, _, _, _, _, _, psi = last_msg

        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - hover_start_time).to_sec()
            if elapsed < hover_start_duration:
                msg = PositionTarget()
                msg.header.stamp = rospy.Time.now()
                msg.header.frame_id = "map"
                msg.coordinate_frame = msg.FRAME_LOCAL_NED
                msg.type_mask = msg.IGNORE_YAW_RATE
                msg.position.x = x
                msg.position.y = y
                msg.position.z = z
                msg.yaw = psi
                self.pub.publish(msg)
                self.rate.sleep()
                continue
            else:
                break  # 开始轨迹

        index = 0
        n_points = len(self.traj_points)

        while not rospy.is_shutdown():
            if index >= n_points:
                # 保持最后一个点悬停
                x, y, z, _, _, _, _, _, _, psi = self.traj_points[-1]
                msg = PositionTarget()
                msg.header.stamp = rospy.Time.now()
                msg.header.frame_id = "map"
                msg.coordinate_frame = msg.FRAME_LOCAL_NED
                msg.type_mask = msg.IGNORE_YAW_RATE
                msg.position.x = x
                msg.position.y = y
                msg.position.z = z
                msg.yaw = psi
                self.pub.publish(msg)
                self.rate.sleep()
                continue

            x, y, z, vx, vy, vz, ax, ay, az, psi = self.traj_points[index]

            msg = PositionTarget()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "map"
            msg.coordinate_frame = msg.FRAME_LOCAL_NED
            msg.type_mask = msg.IGNORE_YAW_RATE
            msg.position.x = x
            msg.position.y = y
            msg.position.z = z
            msg.velocity.x = vx
            msg.velocity.y = vy
            msg.velocity.z = vz
            msg.acceleration_or_force.x = ax
            msg.acceleration_or_force.y = ay
            msg.acceleration_or_force.z = az
            msg.yaw = psi
            self.pub.publish(msg)
            index += 1
            self.rate.sleep()

if __name__ == '__main__':
    try:
        csv_path = "/home/hjl/uav_test_ws/src/offboard/scripts/csv_folder/yaw_constrained_square_1.csv"
        follower = TrajectoryFollower(csv_path)
        follower.follow_trajectory_loop()
    except rospy.ROSInterruptException:
        pass
