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

        self.t_all, self.traj_segments, self.smoothed_psi, self.n_coef = self.load_csv(csv_path)

    def state_cb(self, msg):
        self.current_state = msg

    def load_csv(self, file_name):
        t_all = []
        smoothed_psi = []
        traj_segments = []
        n_coef = 0

        with open(file_name, "r") as file:
            reader = csv.reader(file)
            lines = list(reader)

            psi_list = list(map(float, lines[1]))
            coef_header = lines[2]
            n_coef = len([col for col in coef_header if "^" in col]) // 3

            i = 3
            while i < len(lines):
                row = lines[i]
                if not row:
                    i += 1
                    continue
                if row[0] == 't_all_unique':
                    t_all = list(map(float, row[1:]))
                    i += 1
                elif row[0] == 'smoothed_psi':
                    smoothed_psi = list(map(float, row[1:]))
                    i += 1
                else:
                    row = list(map(float, row))
                    duration = row[0]
                    x_coef = row[1:1 + n_coef]
                    y_coef = row[1 + n_coef:1 + 2 * n_coef]
                    z_coef = row[1 + 2 * n_coef:1 + 3 * n_coef]
                    traj_segments.append((duration, x_coef, y_coef, z_coef))
                    i += 1

        return np.array(t_all), traj_segments, np.array(smoothed_psi), n_coef

    def find_segment_index_and_local_t(self, t):
        t_accum = 0.0
        for i, seg in enumerate(self.traj_segments):
            duration = seg[0]
            if t < t_accum + duration:
                return i
            t_accum += duration
        return len(self.traj_segments) - 1

    def eval_poly(self, coefs, t):
        return sum(c * t ** i for i, c in enumerate(coefs))

    def eval_poly_deriv(self, coefs, t):
        return sum(i * c * t ** (i - 1) for i, c in enumerate(coefs) if i > 0)

    def eval_poly_2deriv(self, coefs, t):
        return sum(i * (i - 1) * c * t ** (i - 2) for i, c in enumerate(coefs) if i > 1)

    def send_initial_setpoints(self):
        msg = PositionTarget()
        msg.coordinate_frame = msg.FRAME_LOCAL_NED
        msg.type_mask = msg.IGNORE_YAW_RATE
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
        rospy.loginfo("Trajectory follower starting.")
        self.send_initial_setpoints()
        # self.arm_and_offboard()

        # 初始悬停10秒
        init_seg = self.traj_segments[0]
        init_x = self.eval_poly(init_seg[1], 0)
        init_y = self.eval_poly(init_seg[2], 0)
        init_z = self.eval_poly(init_seg[3], 0)
        init_psi = self.smoothed_psi[0]

        hover_msg = PositionTarget()
        hover_msg.header.frame_id = "map"
        hover_msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        hover_msg.type_mask = PositionTarget.IGNORE_YAW_RATE
        hover_msg.position.x = init_x
        hover_msg.position.y = init_y
        hover_msg.position.z = init_z
        hover_msg.yaw = init_psi

        for _ in range(int(self.rate_hz * 10)):
            hover_msg.header.stamp = rospy.Time.now()
            self.pub.publish(hover_msg)
            self.rate.sleep()

        # 轨迹执行阶段（按时间）
        start_time = rospy.Time.now()
        total_time = self.t_all[-1]

        while not rospy.is_shutdown():
            t = (rospy.Time.now() - start_time).to_sec()
            if t > total_time:
                break

            seg_idx = self.find_segment_index_and_local_t(t)
            duration, x_coef, y_coef, z_coef = self.traj_segments[seg_idx]

            x = self.eval_poly(x_coef, t)
            y = self.eval_poly(y_coef, t)
            z = self.eval_poly(z_coef, t)

            vx = self.eval_poly_deriv(x_coef, t)
            vy = self.eval_poly_deriv(y_coef, t)
            vz = self.eval_poly_deriv(z_coef, t)

            ax = self.eval_poly_2deriv(x_coef, t)
            ay = self.eval_poly_2deriv(y_coef, t)
            az = self.eval_poly_2deriv(z_coef, t)

            idx = np.searchsorted(self.t_all, t, side='left')
            psi = self.smoothed_psi[min(idx, len(self.smoothed_psi) - 1)]

            msg = PositionTarget()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = "map"
            msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            msg.type_mask = PositionTarget.IGNORE_YAW_RATE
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
            self.rate.sleep()

        # 最后一个点悬停
        last_seg = self.traj_segments[-1]
        last_x = self.eval_poly(last_seg[1], total_time)
        last_y = self.eval_poly(last_seg[2], total_time)
        last_z = self.eval_poly(last_seg[3], total_time)
        last_psi = self.smoothed_psi[-1]

        # print(f"Last position: x={last_x}, y={last_y}, z={last_z}, psi={last_psi}")

        hover_msg.position.x = last_x
        hover_msg.position.y = last_y
        hover_msg.position.z = last_z
        hover_msg.yaw = last_psi

        while not rospy.is_shutdown():
            hover_msg.header.stamp = rospy.Time.now()
            self.pub.publish(hover_msg)
            self.rate.sleep()


if __name__ == '__main__':
    try:
        csv_path = "/home/hjl/uav_test_ws/src/offboard/scripts/csv_folder/smooth_s_1.csv"
        follower = TrajectoryFollower(csv_path)
        follower.follow_trajectory_loop()
    except rospy.ROSInterruptException:
        pass
