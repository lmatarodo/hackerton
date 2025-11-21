#!/usr/bin/env python3
import rospy
import csv
import os
from geometry_msgs.msg import PointStamped


class ClickRecorder:
    def __init__(self):
        # Output path parameter (defaults to project global_path.csv)
        default_path = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "csv", "global_path.csv")
        )
        self.out_csv = rospy.get_param("~out_csv", default_path)

        # Ensure directory exists
        os.makedirs(os.path.dirname(self.out_csv), exist_ok=True)

        # Open CSV and write header
        self.file = open(self.out_csv, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["x", "y"])
        rospy.loginfo(f"[click_path_recorder] Recording RViz clicks to {self.out_csv}")

        self.count = 0
        rospy.Subscriber("/clicked_point", PointStamped, self.callback)

    def callback(self, msg: PointStamped):
        self.writer.writerow([msg.point.x, msg.point.y])
        self.file.flush()
        self.count += 1
        rospy.loginfo(
            f"[click_path_recorder] #{self.count} added: ({msg.point.x:.2f}, {msg.point.y:.2f})"
        )

    def __del__(self):
        try:
            self.file.close()
        except Exception:
            pass


if __name__ == "__main__":
    rospy.init_node("click_path_recorder")
    ClickRecorder()
    rospy.spin()
