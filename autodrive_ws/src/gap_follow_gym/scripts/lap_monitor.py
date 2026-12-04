import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class LapMonitor(Node):
    def __init__(self):
        super().__init__("lap_monitor")
        self.start_x = 0.0
        self.start_y = 0.0
        yaw = 0.0
        self.forward_x = math.cos(yaw)
        self.forward_y = math.sin(yaw)

        self.previous = None
        self.lap_start = None
        self.armed = False
        self.laps = 0
        self.best = None
        self.create_subscription(
            Odometry, "/ego_racecar/odom", self.on_odom, qos_profile_sensor_data
        )
        self.get_logger().info("Vong 0/10 | Dang cho xe xuat phat")

    def on_odom(self, msg):
        pos = msg.pose.pose.position
        dx = pos.x - self.start_x
        dy = pos.y - self.start_y
        along = dx * self.forward_x + dy * self.forward_y
        across = -dx * self.forward_y + dy * self.forward_x
        stamp = msg.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9

        previous = self.previous
        self.previous = (along, across, now)
        if previous is None:
            return

        if self.lap_start is None:
            if abs(msg.twist.twist.linear.x) < 0.05:
                return
            self.lap_start = now
            self.get_logger().info("Da xuat phat | Dang tinh gio vong 1")

        # Xe phai roi xa vach truoc khi duoc phep tinh mot vong.
        if math.hypot(dx, dy) > 5.0:
            self.armed = True

        prev_along, prev_across, prev_time = previous
        if not (self.armed and prev_along < 0 <= along):
            return

        # Noi suy diem cat vach giua hai mau odometry.
        fraction = -prev_along / (along - prev_along)
        cross_offset = prev_across + fraction * (across - prev_across)
        if abs(cross_offset) > 1.0:
            return

        crossing = prev_time + fraction * (now - prev_time)
        duration = crossing - self.lap_start
        self.laps += 1
        self.best = duration if self.best is None else min(self.best, duration)
        self.get_logger().info(
            f"Vong {self.laps}/10 | Thoi gian: {duration:.2f} s | "
            f"Tot nhat: {self.best:.2f} s"
        )
        self.lap_start = crossing
        self.armed = False


def main():
    rclpy.init()
    node = LapMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
