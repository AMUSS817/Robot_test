#!/usr/bin/env python3
import threading
import time

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from move_lite3 import ControlRobot, HeartBeat


class Lite3Bridge:
    def __init__(self):
        self.loop_hz = float(rospy.get_param("~loop_hz", 50.0))
        self.cmd_timeout = float(rospy.get_param("~cmd_timeout", 0.2))
        self.max_vx = float(rospy.get_param("~max_vx", 0.35))
        self.max_vy = float(rospy.get_param("~max_vy", 0.20))
        self.max_wz = float(rospy.get_param("~max_wz", 0.50))
        self.scale_vx = int(rospy.get_param("~scale_vx", 13000))
        self.scale_vy = int(rospy.get_param("~scale_vy", 20000))
        self.scale_wz = int(rospy.get_param("~scale_wz", 13000))
        self.send_stop_repeats = int(rospy.get_param("~send_stop_repeats", 5))
        self.auto_mode_on_start = bool(rospy.get_param("~auto_mode_on_start", True))
        self.stand_up_on_start = bool(rospy.get_param("~stand_up_on_start", True))

        self._robot = ControlRobot()
        self._hb = HeartBeat()
        self._lock = threading.Lock()
        self._last_cmd_time = 0.0
        self._latest_cmd = Twist()
        self._estop = False
        self._timed_out_once = False
        self._target_host, self._target_port = self._robot.send_addr

        self.cmd_sub = rospy.Subscriber("/cmd_vel", Twist, self._on_cmd_vel, queue_size=20)
        self.estop_sub = rospy.Subscriber("/estop", Bool, self._on_estop, queue_size=5)
        self.estop_state_pub = rospy.Publisher("/bridge/estop_state", Bool, queue_size=5, latch=True)

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def _on_cmd_vel(self, msg):
        with self._lock:
            self._latest_cmd = msg
            self._last_cmd_time = time.time()
            self._timed_out_once = False

    def _on_estop(self, msg):
        with self._lock:
            self._estop = bool(msg.data)
        self.estop_state_pub.publish(Bool(data=self._estop))
        if self._estop:
            self._hard_stop("ESTOP asserted")
        else:
            rospy.logwarn("ESTOP released")

    def _hard_stop(self, reason):
        rospy.logwarn("Hard stop: %s", reason)
        for _ in range(self.send_stop_repeats):
            self._robot.send_data(0x21010130, 0, 0)
            self._robot.send_data(0x21010131, 0, 0)
            self._robot.send_data(0x21010135, 0, 0)
            self._robot.stop()
            time.sleep(0.02)

    def _send_velocity(self, vx, vy, wz):
        self._robot.send_data(0x21010130, int(vx * self.scale_vx), 0)
        self._robot.send_data(0x21010131, int(vy * self.scale_vy), 0)
        self._robot.send_data(0x21010135, int(wz * self.scale_wz), 0)

    def run(self):
        rospy.loginfo(
            "Lite3 bridge target=%s:%s loop_hz=%.1f timeout=%.2f",
            self._target_host,
            self._target_port,
            self.loop_hz,
            self.cmd_timeout,
        )
        time.sleep(1.0)
        if self.auto_mode_on_start:
            self._robot.turn_to_auto()
        if self.stand_up_on_start:
            self._robot.stand_up()
        self.estop_state_pub.publish(Bool(data=False))
        rate = rospy.Rate(self.loop_hz)

        while not rospy.is_shutdown():
            with self._lock:
                estop = self._estop
                last = self._last_cmd_time
                cmd = self._latest_cmd

            if estop:
                self._hard_stop("ESTOP latched")
                rate.sleep()
                continue

            now = time.time()
            if last <= 0.0 or now - last > self.cmd_timeout:
                if not self._timed_out_once:
                    rospy.logwarn(
                        "cmd_vel timeout (%.3fs > %.3fs), forcing stop",
                        now - last if last > 0.0 else -1.0,
                        self.cmd_timeout,
                    )
                    self._timed_out_once = True
                self._hard_stop("cmd timeout")
                rate.sleep()
                continue

            vx = self._clamp(cmd.linear.x, self.max_vx)
            vy = self._clamp(cmd.linear.y, self.max_vy)
            wz = self._clamp(cmd.angular.z, self.max_wz)
            self._send_velocity(vx, vy, wz)
            rate.sleep()


def main():
    rospy.init_node("lite3_bridge", anonymous=False)
    bridge = Lite3Bridge()
    try:
        bridge.run()
    except rospy.ROSInterruptException:
        pass
    finally:
        bridge._hard_stop("shutdown")


if __name__ == "__main__":
    main()
