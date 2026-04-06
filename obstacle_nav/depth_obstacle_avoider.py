#!/usr/bin/env python3
import math
import time

import numpy as np
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String


class DepthObstacleAvoider:
    STATE_CRUISE = "CRUISE"
    STATE_BRAKE = "BRAKE"
    STATE_AVOID_LEFT = "AVOID_LEFT"
    STATE_AVOID_RIGHT = "AVOID_RIGHT"
    STATE_RECOVER = "RECOVER"
    STATE_ESTOP = "ESTOP"

    def __init__(self):
        self.depth_topic = rospy.get_param("~depth_topic", "/camera/depth/image_raw")
        self.cmd_topic = rospy.get_param("~cmd_topic", "/cmd_vel")
        self.estop_topic = rospy.get_param("~estop_topic", "/estop")
        self.control_hz = float(rospy.get_param("~control_hz", 12.0))
        self.depth_timeout = float(rospy.get_param("~depth_timeout", 0.5))

        self.min_valid_depth = float(rospy.get_param("~min_valid_depth", 0.18))
        self.max_valid_depth = float(rospy.get_param("~max_valid_depth", 2.50))
        self.emergency_stop_m = float(rospy.get_param("~emergency_stop_m", 0.35))
        self.blocked_depth_m = float(rospy.get_param("~blocked_depth_m", 0.75))
        self.clear_depth_m = float(rospy.get_param("~clear_depth_m", 1.10))
        self.side_blocked_depth_m = float(rospy.get_param("~side_blocked_depth_m", 0.55))
        self.block_ratio_threshold = float(rospy.get_param("~block_ratio_threshold", 0.18))

        self.roi_top_ratio = float(rospy.get_param("~roi_top_ratio", 0.35))
        self.roi_bottom_ratio = float(rospy.get_param("~roi_bottom_ratio", 0.78))
        self.roi_left_ratio = float(rospy.get_param("~roi_left_ratio", 0.10))
        self.roi_right_ratio = float(rospy.get_param("~roi_right_ratio", 0.90))

        self.cruise_vx = float(rospy.get_param("~cruise_vx", 0.18))
        self.cruise_wz_gain = float(rospy.get_param("~cruise_wz_gain", 0.9))
        self.max_cruise_wz = float(rospy.get_param("~max_cruise_wz", 0.25))
        self.brake_time = float(rospy.get_param("~brake_time", 0.25))
        self.avoid_time = float(rospy.get_param("~avoid_time", 1.25))
        self.avoid_vx = float(rospy.get_param("~avoid_vx", 0.08))
        self.avoid_vy = float(rospy.get_param("~avoid_vy", 0.16))
        self.avoid_wz = float(rospy.get_param("~avoid_wz", 0.18))
        self.recover_vx = float(rospy.get_param("~recover_vx", 0.14))
        self.recover_wz_gain = float(rospy.get_param("~recover_wz_gain", 0.7))
        self.recover_clear_hold = float(rospy.get_param("~recover_clear_hold", 0.45))

        self.state = self.STATE_CRUISE
        self.state_deadline = 0.0
        self.clear_since = None
        self.last_depth_time = 0.0
        self.last_metrics = None
        self.estop_active = False

        self.cmd_pub = rospy.Publisher(self.cmd_topic, Twist, queue_size=10)
        self.estop_pub = rospy.Publisher(self.estop_topic, Bool, queue_size=5)
        self.state_pub = rospy.Publisher("~state", String, queue_size=10)
        self.debug_pub = rospy.Publisher("~debug", String, queue_size=10)
        self.depth_sub = rospy.Subscriber(self.depth_topic, Image, self._on_depth, queue_size=1)

    def _on_depth(self, msg):
        try:
            depth = self._depth_to_meters(msg)
            self.last_metrics = self._extract_metrics(depth)
            self.last_depth_time = time.time()
        except Exception as exc:
            rospy.logwarn_throttle(1.0, "depth parse failed: %s", exc)

    @staticmethod
    def _depth_to_meters(msg):
        if msg.encoding not in ("16UC1", "32FC1"):
            raise ValueError("unsupported depth encoding: %s" % msg.encoding)
        dtype = np.uint16 if msg.encoding == "16UC1" else np.float32
        depth = np.frombuffer(msg.data, dtype=dtype).reshape((msg.height, msg.width))
        if msg.is_bigendian and depth.dtype.itemsize > 1:
            depth = depth.byteswap().newbyteorder()
        if msg.encoding == "16UC1":
            depth = depth.astype(np.float32) * 0.001
        else:
            depth = depth.astype(np.float32)
        return depth

    def _extract_metrics(self, depth):
        h, w = depth.shape
        y0 = max(0, min(h - 1, int(h * self.roi_top_ratio)))
        y1 = max(y0 + 1, min(h, int(h * self.roi_bottom_ratio)))
        x0 = max(0, min(w - 1, int(w * self.roi_left_ratio)))
        x1 = max(x0 + 1, min(w, int(w * self.roi_right_ratio)))
        roi = depth[y0:y1, x0:x1]

        valid = np.isfinite(roi)
        valid &= roi >= self.min_valid_depth
        valid &= roi <= self.max_valid_depth
        filtered = np.where(valid, roi, np.nan)

        if not np.any(valid):
            return None

        cols = filtered.shape[1]
        cuts = [0, cols // 3, (2 * cols) // 3, cols]
        left = filtered[:, cuts[0]:cuts[1]]
        center = filtered[:, cuts[1]:cuts[2]]
        right = filtered[:, cuts[2]:cuts[3]]

        def sector_metrics(sector):
            values = sector[np.isfinite(sector)]
            if values.size == 0:
                return {"depth": math.nan, "block_ratio": 1.0}
            return {
                "depth": float(np.nanpercentile(values, 25)),
                "block_ratio": float(np.mean(values < self.blocked_depth_m)),
            }

        left_m = sector_metrics(left)
        center_m = sector_metrics(center)
        right_m = sector_metrics(right)

        col_depths = np.nanpercentile(filtered, 35, axis=0)
        valid_cols = np.isfinite(col_depths)
        open_bias = 0.0
        if np.any(valid_cols):
            normalized_x = np.linspace(-1.0, 1.0, col_depths.shape[0])
            weights = np.clip(col_depths[valid_cols], self.min_valid_depth, self.max_valid_depth)
            weights = weights / np.sum(weights)
            open_bias = float(np.sum(normalized_x[valid_cols] * weights))

        nearest = float(np.nanmin(filtered))
        return {
            "nearest": nearest,
            "left_depth": left_m["depth"],
            "center_depth": center_m["depth"],
            "right_depth": right_m["depth"],
            "left_ratio": left_m["block_ratio"],
            "center_ratio": center_m["block_ratio"],
            "right_ratio": right_m["block_ratio"],
            "open_bias": open_bias,
        }

    def _set_state(self, new_state, duration=0.0):
        if self.state != new_state:
            rospy.loginfo("obstacle state: %s -> %s", self.state, new_state)
        self.state = new_state
        self.state_deadline = time.time() + duration if duration > 0.0 else 0.0
        self.state_pub.publish(String(data=self.state))

    def _publish_cmd(self, vx=0.0, vy=0.0, wz=0.0):
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        self.cmd_pub.publish(msg)

    def _publish_estop(self, active):
        if self.estop_active != active:
            self.estop_active = active
            self.estop_pub.publish(Bool(data=active))

    def _choose_avoid_side(self, metrics):
        left_score = metrics["left_depth"] - 0.8 * metrics["left_ratio"]
        right_score = metrics["right_depth"] - 0.8 * metrics["right_ratio"]
        if metrics["left_depth"] < self.side_blocked_depth_m and metrics["right_depth"] >= self.side_blocked_depth_m:
            return self.STATE_AVOID_RIGHT
        if metrics["right_depth"] < self.side_blocked_depth_m and metrics["left_depth"] >= self.side_blocked_depth_m:
            return self.STATE_AVOID_LEFT
        return self.STATE_AVOID_LEFT if left_score >= right_score else self.STATE_AVOID_RIGHT

    def _is_blocked_ahead(self, metrics):
        return (
            metrics["center_depth"] < self.blocked_depth_m
            or metrics["center_ratio"] > self.block_ratio_threshold
        )

    def run(self):
        rate = rospy.Rate(self.control_hz)
        self._publish_estop(False)

        while not rospy.is_shutdown():
            now = time.time()
            if now - self.last_depth_time > self.depth_timeout or self.last_metrics is None:
                self._publish_estop(False)
                self._set_state(self.STATE_BRAKE)
                self._publish_cmd(0.0, 0.0, 0.0)
                rospy.logwarn_throttle(1.0, "depth timeout or no valid depth frame")
                rate.sleep()
                continue

            m = self.last_metrics
            self.debug_pub.publish(
                String(
                    data=(
                        "nearest=%.2f left=%.2f center=%.2f right=%.2f "
                        "ratio=(%.2f,%.2f,%.2f) bias=%.2f state=%s"
                        % (
                            m["nearest"],
                            m["left_depth"],
                            m["center_depth"],
                            m["right_depth"],
                            m["left_ratio"],
                            m["center_ratio"],
                            m["right_ratio"],
                            m["open_bias"],
                            self.state,
                        )
                    )
                )
            )

            if m["nearest"] < self.emergency_stop_m:
                self._publish_estop(True)
                self._set_state(self.STATE_ESTOP)
                self._publish_cmd(0.0, 0.0, 0.0)
                rate.sleep()
                continue

            self._publish_estop(False)

            if self.state == self.STATE_ESTOP:
                self._set_state(self.STATE_BRAKE, duration=self.brake_time)

            if self.state == self.STATE_CRUISE:
                if self._is_blocked_ahead(m):
                    self._set_state(self.STATE_BRAKE, duration=self.brake_time)
                    self._publish_cmd(0.0, 0.0, 0.0)
                else:
                    wz = float(np.clip(m["open_bias"] * self.cruise_wz_gain, -self.max_cruise_wz, self.max_cruise_wz))
                    self._publish_cmd(self.cruise_vx, 0.0, wz)

            elif self.state == self.STATE_BRAKE:
                self._publish_cmd(0.0, 0.0, 0.0)
                if now >= self.state_deadline:
                    self._set_state(self._choose_avoid_side(m), duration=self.avoid_time)

            elif self.state == self.STATE_AVOID_LEFT:
                self._publish_cmd(self.avoid_vx, self.avoid_vy, self.avoid_wz)
                if now >= self.state_deadline:
                    self.clear_since = None
                    self._set_state(self.STATE_RECOVER)

            elif self.state == self.STATE_AVOID_RIGHT:
                self._publish_cmd(self.avoid_vx, -self.avoid_vy, -self.avoid_wz)
                if now >= self.state_deadline:
                    self.clear_since = None
                    self._set_state(self.STATE_RECOVER)

            elif self.state == self.STATE_RECOVER:
                wz = float(np.clip(m["open_bias"] * self.recover_wz_gain, -self.max_cruise_wz, self.max_cruise_wz))
                self._publish_cmd(self.recover_vx, 0.0, wz)
                if m["center_depth"] >= self.clear_depth_m and m["center_ratio"] < self.block_ratio_threshold * 0.5:
                    if self.clear_since is None:
                        self.clear_since = now
                    elif now - self.clear_since >= self.recover_clear_hold:
                        self.clear_since = None
                        self._set_state(self.STATE_CRUISE)
                else:
                    self.clear_since = None
                    if self._is_blocked_ahead(m):
                        self._set_state(self.STATE_BRAKE, duration=self.brake_time)

            rate.sleep()


def main():
    rospy.init_node("depth_obstacle_avoider", anonymous=False)
    node = DepthObstacleAvoider()
    try:
        node.run()
    except rospy.ROSInterruptException:
        pass
    finally:
        node._publish_estop(False)
        node._publish_cmd(0.0, 0.0, 0.0)


if __name__ == "__main__":
    main()
