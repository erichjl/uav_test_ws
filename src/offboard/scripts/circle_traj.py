#!/usr/bin/env python

"""
 * File: offb_node_raw.py
 * Stack and tested in Gazebo Classic 9 SITL
 * Circular trajectory using PositionTarget
"""

import rospy
import math
from mavros_msgs.msg import State, PositionTarget
from mavros_msgs.srv import CommandBool, CommandBoolRequest, SetMode, SetModeRequest

current_state = State()

def state_cb(msg):
    global current_state
    current_state = msg

if __name__ == "__main__":
    rospy.init_node("offb_node_raw_py")

    state_sub = rospy.Subscriber("/mavros/state", State, callback=state_cb)
    raw_setpoint_pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)

    rospy.wait_for_service("/mavros/cmd/arming")
    arming_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)

    rospy.wait_for_service("/mavros/set_mode")
    set_mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

    rate = rospy.Rate(50)

    # 等待连接 FCU
    while not rospy.is_shutdown() and not current_state.connected:
        rate.sleep()

    # 起始圆轨迹参数
    radius = 0.5      # m
    speed = 0.2       # m/s
    yaw_fixed = 0.0   # 固定 yaw，单位弧度，可改为 angle 实时朝向

    # 预发 setpoint 确保进入 OFFBOARD
    initial_msg = PositionTarget()
    initial_msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
    initial_msg.type_mask = PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ | \
                            PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ | \
                            PositionTarget.IGNORE_YAW | PositionTarget.IGNORE_YAW_RATE
    initial_msg.position.z = 0.5

    for _ in range(100):
        initial_msg.header.stamp = rospy.Time.now()
        raw_setpoint_pub.publish(initial_msg)
        rate.sleep()

    # 模式切换和解锁
    offb_set_mode = SetModeRequest()
    offb_set_mode.custom_mode = 'OFFBOARD'
    arm_cmd = CommandBoolRequest()
    arm_cmd.value = True
    last_req = rospy.Time.now()

    t0 = rospy.Time.now().to_sec()

    while not rospy.is_shutdown():
        now = rospy.Time.now()

        # # 切换模式与解锁
        # if current_state.mode != "OFFBOARD" and (now - last_req > rospy.Duration(5.0)):
        #     if set_mode_client.call(offb_set_mode).mode_sent:
        #         rospy.loginfo("OFFBOARD mode enabled")
        #     last_req = now
        # elif not current_state.armed and (now - last_req > rospy.Duration(5.0)):
        #     if arming_client.call(arm_cmd).success:
        #         rospy.loginfo("Vehicle armed")
        #     last_req = now

        # 时间参数
        t = rospy.Time.now().to_sec() - t0
        angle = speed * t / radius  # θ = ωt = vt / r
        omega = speed / radius

        # 构造 PositionTarget 消息
        raw_msg = PositionTarget()
        raw_msg.header.stamp = rospy.Time.now()
        raw_msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        raw_msg.type_mask = (
            PositionTarget.IGNORE_YAW_RATE  # 使用 position + velocity + acceleration + yaw
        )

        # 位置
        raw_msg.position.x = radius * math.cos(angle)
        raw_msg.position.y = radius * math.sin(angle)
        raw_msg.position.z = 0.5

        # 速度
        raw_msg.velocity.x = -speed * math.sin(angle)
        raw_msg.velocity.y = speed * math.cos(angle)
        raw_msg.velocity.z = 0.0

        # 加速度（向心加速度）
        raw_msg.acceleration_or_force.x = -omega**2 * radius * math.cos(angle)
        raw_msg.acceleration_or_force.y = -omega**2 * radius * math.sin(angle)
        raw_msg.acceleration_or_force.z = 0.0

        # yaw 可选设置为固定值，也可以设置为 angle 实时朝向
        # raw_msg.yaw = angle  # 或 yaw_fixed
        raw_msg.yaw = yaw_fixed

        raw_setpoint_pub.publish(raw_msg)
        rate.sleep()
