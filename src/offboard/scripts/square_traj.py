#!/usr/bin/env python
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandBoolRequest, SetMode, SetModeRequest
from tf.transformations import quaternion_from_euler

current_state = State()

def state_cb(msg):
    global current_state
    current_state = msg

def set_pose(x, y, z, yaw_deg):
    pose = PoseStamped()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    q = quaternion_from_euler(0, 0, yaw_deg * 3.14159265 / 180.0)
    pose.pose.orientation.x = q[0]
    pose.pose.orientation.y = q[1]
    pose.pose.orientation.z = q[2]
    pose.pose.orientation.w = q[3]
    return pose

if __name__ == "__main__":
    rospy.init_node("offb_square_node")

    state_sub = rospy.Subscriber("mavros/state", State, callback=state_cb)
    local_pos_pub = rospy.Publisher("mavros/setpoint_position/local", PoseStamped, queue_size=10)

    rospy.wait_for_service("/mavros/cmd/arming")
    arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)

    rospy.wait_for_service("/mavros/set_mode")
    set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    rate = rospy.Rate(20)

    while not rospy.is_shutdown() and not current_state.connected:
        rospy.loginfo_throttle(2, "Waiting for FCU connection...")
        rate.sleep()

    # 初始位置
    pose = set_pose(0, 0, 1, 0)

    # 先发送100个初始setpoint
    for _ in range(100):
        local_pos_pub.publish(pose)
        rate.sleep()

    offb_set_mode = SetModeRequest()
    offb_set_mode.custom_mode = "OFFBOARD"

    arm_cmd = CommandBoolRequest()
    arm_cmd.value = True

    last_req = rospy.Time.now()

    # 目标轨迹点（位置 + yaw角度）
    waypoints = [
        set_pose(0, 0, 1, 0),
        set_pose(1, 0, 1, 0),
        set_pose(1, 1, 1, 0),
        set_pose(0, 1, 1, 0)
    ]

    # waypoints = [
    #     set_pose(0, 0, 0.5, 0),
    #     set_pose(0, 0, 0.5, 90),
    #     set_pose(0, 0, 0.5, 180),
    #     set_pose(0, 0, 0.5, 270)
    # ]

    wp_index = 0
    stay_time = rospy.Duration(5.0)
    arrived_time = rospy.Time.now()

    while not rospy.is_shutdown():
        # if current_state.mode != "OFFBOARD" and (rospy.Time.now() - last_req) > rospy.Duration(5.0):
        #     if set_mode_client.call(offb_set_mode).mode_sent:
        #         rospy.loginfo("OFFBOARD mode enabled")
        #     last_req = rospy.Time.now()

        # elif not current_state.armed and (rospy.Time.now() - last_req) > rospy.Duration(5.0):
        #     if arming_client.call(arm_cmd).success:
        #         rospy.loginfo("Vehicle armed")
        #     last_req = rospy.Time.now()

        # 发布当前位置
        local_pos_pub.publish(waypoints[wp_index])

        # 每个点停留5秒后切换到下一个
        if (rospy.Time.now() - arrived_time) > stay_time:
            wp_index = (wp_index + 1) % len(waypoints)
            arrived_time = rospy.Time.now()
            rospy.loginfo(f"Moving to waypoint {wp_index + 1}")

        rate.sleep()
