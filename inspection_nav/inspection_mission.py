#!/usr/bin/env python3
import math
import time

import rospy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class InspectionMission:
    def __init__(self):
        self.cmd_topic = rospy.get_param("~cmd_topic", "/cmd_vel")
        self.estop_topic = rospy.get_param("~estop_topic", "/estop")
        self.odom_topic = rospy.get_param("~odom_topic", "/inspection/odom")
        self.use_odom = bool(rospy.get_param("~use_odom", False))
        self.control_hz = float(rospy.get_param("~control_hz", 10.0))
        self.config_path = rospy.get_param(
            "~config_path",
            "/home/aby/nlict/yahboom/inspection_nav/inspection_waypoints.yaml",
        )
        self.start_delay = float(rospy.get_param("~start_delay", 1.0))
        self.max_vx = float(rospy.get_param("~max_vx", 0.18))
        self.max_vy = float(rospy.get_param("~max_vy", 0.12))
        self.max_wz = float(rospy.get_param("~max_wz", 0.35))
        self.xy_kp = float(rospy.get_param("~xy_kp", 0.8))
        self.yaw_kp = float(rospy.get_param("~yaw_kp", 1.2))
        self.xy_tolerance = float(rospy.get_param("~xy_tolerance", 0.08))
        self.yaw_tolerance_deg = float(rospy.get_param("~yaw_tolerance_deg", 6.0))
        self.settle_time = float(rospy.get_param("~settle_time", 0.8))
        self.inspect_timeout = float(rospy.get_param("~inspect_timeout", 6.0))
        self.inspect_retry_limit = int(rospy.get_param("~inspect_retry_limit", 2))
        self.scan_wz = float(rospy.get_param("~scan_wz", 0.18))
        self.scan_duration = float(rospy.get_param("~scan_duration", 1.5))

        self.current_pose = None
        self.mission_started = False
        self.active_index = 0
        self.active_retry = 0
        self.state = "BOOT"
        self.state_since = time.time()
        self.waiting_result_deadline = None
        self.scan_end_time = None
        self.settle_deadline = None
        self.pending_result = None
        self.last_status = ""

        self.waypoints = self._load_waypoints(self.config_path)
        self.cmd_pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=10)
        self.estop_pub = rospy.Publisher(self.estop_topic, Bool, queue_size=5)
        self.state_pub = rospy.Publisher("~state", String, queue_size=10, latch=True)
        self.status_pub = rospy.Publisher("~status", String, queue_size=20)
        self.arrival_pub = rospy.Publisher("~arrived_waypoint", String, queue_size=10)
        self.request_pub = rospy.Publisher("~inspection_request", String, queue_size=10)
        self.result_sub = rospy.Subscriber("~inspection_result", String, self._on_result, queue_size=10)
        self.start_sub = rospy.Subscriber("~start", Bool, self._on_start, queue_size=5)
        self.odom_sub = None
        if self.use_odom:
            self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self._on_odom, queue_size=10)

    def _load_waypoints(self, path):
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        mission = data.get("mission", {})
        waypoints = mission.get("waypoints", [])
        if not waypoints:
            raise ValueError("no waypoints configured in %s" % path)
        return waypoints

    def _on_start(self, msg):
        if msg.data and not self.mission_started:
            rospy.loginfo("inspection mission start received")
            self.mission_started = True
            self._set_state("MOVE_TO_WAYPOINT")

    def _on_result(self, msg):
        self.pending_result = msg.data.strip()

    def _on_odom(self, msg):
        pos = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.current_pose = {"x": pos.x, "y": pos.y, "yaw": yaw}

    def _set_state(self, state):
        if self.state != state:
            rospy.loginfo("inspection state: %s -> %s", self.state, state)
        self.state = state
        self.state_since = time.time()
        self.state_pub.publish(String(data=state))

    def _publish_status(self, text):
        if text != self.last_status:
            rospy.loginfo(text)
            self.last_status = text
        self.status_pub.publish(String(data=text))

    def _publish_cmd(self, vx=0.0, vy=0.0, wz=0.0):
        msg = Twist()
        msg.linear.x = clamp(vx, self.max_vx)
        msg.linear.y = clamp(vy, self.max_vy)
        msg.angular.z = clamp(wz, self.max_wz)
        self.cmd_pub.publish(msg)

    def _current_waypoint(self):
        if self.active_index >= len(self.waypoints):
            return None
        return self.waypoints[self.active_index]

    def _start_current_waypoint(self):
        wp = self._current_waypoint()
        if wp is None:
            self._set_state("MISSION_DONE")
            return
        self.pending_result = None
        self.arrival_pub.publish(String(data=wp["name"]))
        self._publish_status("heading to %s" % wp["name"])
        self._set_state("MOVE_TO_WAYPOINT")

    def _finish_waypoint_and_advance(self):
        wp = self._current_waypoint()
        if wp is not None:
            self._publish_status("completed %s" % wp["name"])
        self.active_index += 1
        self.active_retry = 0
        self._start_current_waypoint()

    def _handle_retry_or_skip(self):
        wp = self._current_waypoint()
        if wp is None:
            self._set_state("MISSION_DONE")
            return
        self.active_retry += 1
        if self.active_retry > self.inspect_retry_limit:
            self._publish_status("skip %s after retries" % wp["name"])
            self._finish_waypoint_and_advance()
            return
        self._publish_status("retry %s (%d/%d)" % (wp["name"], self.active_retry, self.inspect_retry_limit))
        self._set_state("LOCAL_SCAN")
        self.scan_end_time = time.time() + self.scan_duration

    def _run_open_loop_waypoint(self, wp):
        steps = wp.get("open_loop", [])
        elapsed = time.time() - self.state_since
        cursor = 0.0
        for step in steps:
            duration = float(step.get("duration", 0.0))
            cursor += duration
            if elapsed <= cursor:
                self._publish_cmd(
                    step.get("vx", 0.0),
                    step.get("vy", 0.0),
                    step.get("wz", 0.0),
                )
                return False
        self._publish_cmd(0.0, 0.0, 0.0)
        return True

    def _run_odom_waypoint(self, wp):
        if self.current_pose is None:
            self._publish_status("waiting for odom")
            self._publish_cmd(0.0, 0.0, 0.0)
            return False

        target_x = float(wp.get("x", 0.0))
        target_y = float(wp.get("y", 0.0))
        target_yaw = math.radians(float(wp.get("yaw_deg", 0.0)))

        dx = target_x - self.current_pose["x"]
        dy = target_y - self.current_pose["y"]
        distance = math.hypot(dx, dy)
        yaw_error = normalize_angle(target_yaw - self.current_pose["yaw"])

        if distance <= self.xy_tolerance and abs(yaw_error) <= math.radians(self.yaw_tolerance_deg):
            self._publish_cmd(0.0, 0.0, 0.0)
            return True

        heading = self.current_pose["yaw"]
        body_x = math.cos(heading) * dx + math.sin(heading) * dy
        body_y = -math.sin(heading) * dx + math.cos(heading) * dy
        vx = self.xy_kp * body_x
        vy = self.xy_kp * body_y
        wz = self.yaw_kp * yaw_error
        self._publish_cmd(vx, vy, wz)
        return False

    def _run_move_state(self):
        wp = self._current_waypoint()
        if wp is None:
            self._set_state("MISSION_DONE")
            return
        done = self._run_odom_waypoint(wp) if self.use_odom else self._run_open_loop_waypoint(wp)
        if done:
            self.settle_deadline = time.time() + self.settle_time
            self._set_state("SETTLE")

    def _run_settle_state(self):
        self._publish_cmd(0.0, 0.0, 0.0)
        if time.time() >= self.settle_deadline:
            wp = self._current_waypoint()
            if wp is None:
                self._set_state("MISSION_DONE")
                return
            self.request_pub.publish(String(data=wp["name"]))
            self.waiting_result_deadline = time.time() + self.inspect_timeout
            self._publish_status("inspect request %s" % wp["name"])
            self._set_state("WAIT_INSPECTION")

    def _run_wait_inspection_state(self):
        self._publish_cmd(0.0, 0.0, 0.0)
        if self.pending_result:
            result = self.pending_result
            self.pending_result = None
            if result.startswith("OK"):
                self._finish_waypoint_and_advance()
            elif result.startswith("RETRY"):
                self._handle_retry_or_skip()
            else:
                self._publish_status("inspection result=%s" % result)
                self._finish_waypoint_and_advance()
            return
        if time.time() >= self.waiting_result_deadline:
            self._publish_status("inspection timeout")
            self._handle_retry_or_skip()

    def _run_local_scan_state(self):
        if time.time() < self.scan_end_time:
            self._publish_cmd(0.0, 0.0, self.scan_wz)
        else:
            self._publish_cmd(0.0, 0.0, 0.0)
            self.waiting_result_deadline = time.time() + self.inspect_timeout
            wp = self._current_waypoint()
            if wp is not None:
                self.request_pub.publish(String(data=wp["name"]))
            self._set_state("WAIT_INSPECTION")

    def run(self):
        rate = rospy.Rate(self.control_hz)
        self.estop_pub.publish(Bool(data=False))
        self._set_state("READY")
        start_at = time.time() + self.start_delay

        while not rospy.is_shutdown():
            if not self.mission_started:
                self._publish_cmd(0.0, 0.0, 0.0)
                if time.time() >= start_at:
                    self.mission_started = True
                    self._start_current_waypoint()
                rate.sleep()
                continue

            if self.state == "MOVE_TO_WAYPOINT":
                self._run_move_state()
            elif self.state == "SETTLE":
                self._run_settle_state()
            elif self.state == "WAIT_INSPECTION":
                self._run_wait_inspection_state()
            elif self.state == "LOCAL_SCAN":
                self._run_local_scan_state()
            elif self.state == "MISSION_DONE":
                self._publish_cmd(0.0, 0.0, 0.0)
                self._publish_status("inspection mission done")
            else:
                self._publish_cmd(0.0, 0.0, 0.0)
            rate.sleep()


def main():
    rospy.init_node("inspection_mission", anonymous=False)
    node = InspectionMission()
    try:
        node.run()
    except rospy.ROSInterruptException:
        pass
    finally:
        node._publish_cmd(0.0, 0.0, 0.0)


if __name__ == "__main__":
    main()
