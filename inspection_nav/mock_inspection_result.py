#!/usr/bin/env python3
import rospy
from std_msgs.msg import String


class MockInspectionResult:
    def __init__(self):
        self.auto_reply = bool(rospy.get_param("~auto_reply", True))
        self.reply_text = rospy.get_param("~reply_text", "OK")
        self.delay = float(rospy.get_param("~delay", 1.0))
        self.pending_name = None
        self.pending_deadline = None
        self.req_sub = rospy.Subscriber("/inspection_mission/inspection_request", String, self._on_request, queue_size=10)
        self.pub = rospy.Publisher("/inspection_mission/inspection_result", String, queue_size=10)

    def _on_request(self, msg):
        rospy.loginfo("mock inspection request: %s", msg.data)
        if self.auto_reply:
            self.pending_name = msg.data
            self.pending_deadline = rospy.Time.now().to_sec() + self.delay

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if self.pending_deadline is not None and rospy.Time.now().to_sec() >= self.pending_deadline:
                self.pub.publish(String(data=self.reply_text))
                rospy.loginfo("mock inspection reply: %s -> %s", self.pending_name, self.reply_text)
                self.pending_name = None
                self.pending_deadline = None
            rate.sleep()


def main():
    rospy.init_node("mock_inspection_result", anonymous=False)
    node = MockInspectionResult()
    node.run()


if __name__ == "__main__":
    main()
