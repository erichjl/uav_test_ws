#!/usr/bin/env python3
import rospy
import csv
from geometry_msgs.msg import PoseStamped
from tf.transformations import quaternion_from_euler
from mavros_msgs.srv import CommandBool, SetMode
from mavros_msgs.msg import State

class TrajectoryFollower:
    def __init__(self, csv_path):
        rospy.init_node("trajectory_follower", anonymous=True)
        self.pub = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped, queue_size=10)
        self.state_sub = rospy.Subscriber("/mavros/state", State, self.state_cb)
        rate = 50.0
        self.rate = rospy.Rate(rate)  # 50Hz
        self.current_state = State()

        # 等待服务端可用
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        # 加载轨迹并预采样点
        self.traj = self.load_csv(csv_path)
        self.total_time = sum([seg[0] for seg in self.traj])
        self.segment_start_times = self.compute_segment_start_times()
        self.traj_points = self.sample_trajectory(dt = 1.0 / rate)

    def state_cb(self, msg):
        self.current_state = msg

    def load_csv(self, file_name):
        traj_segments = []
        with open(file_name, "r") as file:
            reader = csv.reader(file)
            for row in reader:
                try:
                    row = list(map(float, row))
                except ValueError:
                    continue
                duration = float(row[0])
                coeffs = row[1:]
                x_coef = coeffs[0:8]
                y_coef = coeffs[8:16]
                z_coef = coeffs[16:24]
                yaw_coef = coeffs[24:32]
                traj_segments.append((duration, x_coef, y_coef, z_coef, yaw_coef))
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

    def sample_trajectory(self, dt=0.02):
        points = []
        t = 0.0
        while t <= self.total_time:
            i = self.find_segment_index(t)
            seg_start = self.segment_start_times[i]
            duration, x_coef, y_coef, z_coef, yaw_coef = self.traj[i]

            x = self.poly_eval(x_coef, t)
            y = self.poly_eval(y_coef, t)
            z = self.poly_eval(z_coef, t)
            yaw = self.poly_eval(yaw_coef, t)

            quat = quaternion_from_euler(0, 0, yaw)
            points.append((x, y, z, quat))
            t += dt
        return points

    def send_initial_setpoints(self):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.z = 1
        pose.pose.orientation.w = 1.0
        for _ in range(100):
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
            pose.pose.position.z = 1
            pose.pose.orientation.w = 1.0
            self.pub.publish(pose)

            if self.current_state.mode == "OFFBOARD" and self.current_state.armed:
                rospy.loginfo("Vehicle armed and in OFFBOARD mode")
                break

            self.rate.sleep()

    def follow_trajectory_loop(self):
        rospy.loginfo("Trajectory follower starting.")
        self.send_initial_setpoints()
        
        # self.arm_and_offboard()

        index = 0
        while not rospy.is_shutdown():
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

            index += 1
            if index >= len(self.traj_points):
                index = 0  # 循环轨迹

if __name__ == "__main__":
    try:
        csv_path = "/home/hjl/uav_test_ws/src/offboard/scripts/csv_folder/circle.csv"
        follower = TrajectoryFollower(csv_path)
        follower.follow_trajectory_loop()
    except rospy.ROSInterruptException:
        pass
