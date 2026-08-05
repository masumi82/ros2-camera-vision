import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from slam_toolbox.srv import SaveMap
from std_msgs.msg import String as StringMsg


class AutoExplorer(Node):
    """Fully autonomous mapping: repeatedly picks a reachable free cell near
    the frontier of the unknown, navigates there, and stops when the map has
    stopped growing — then saves the finished map. No human input needed."""

    def __init__(self):
        super().__init__('auto_explorer')
        self.declare_parameter('max_goals', 20)
        self.declare_parameter('clearance_cells', 5)   # 5 * 0.05m = 0.25m
        self.declare_parameter('min_goal_dist', 1.0)   # meters
        self.declare_parameter('min_growth', 150)      # cells per goal
        self.declare_parameter('dry_limit', 2)         # consecutive dry trips -> done
        self.declare_parameter('sweep_speed', 0.25)    # rad/s; slow keeps SLAM accurate
        self.declare_parameter('map_save_name',
                               '/home/m-horiuchi/ros2_ws/maps/auto_explored')

        self.map_msg = None
        self.pose = (0.0, 0.0)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.saver = self.create_client(SaveMap, '/slam_toolbox/save_map')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def look_around(self, turns=1.0):
        """Rotate in place so the LiDAR sweeps the surroundings into the map
        (what a robot vacuum does right after starting). Slow rotation keeps
        SLAM's scan matching accurate — fast spins create ghost walls."""
        speed = float(self.get_parameter('sweep_speed').value or 0.25)
        sec = turns * 2 * math.pi / speed
        self.get_logger().info(f'looking around ({turns:.0f} turn, {sec:.0f}s)...')
        t = Twist()
        t.angular.z = speed
        end = time.time() + sec
        while time.time() < end:
            self.cmd_pub.publish(t)
            rclpy.spin_once(self, timeout_sec=0.1)
        self.cmd_pub.publish(Twist())  # stop

    def on_map(self, m):
        self.map_msg = m

    def on_odom(self, m):
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y)

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.3)

    def known_cells(self):
        return sum(1 for c in self.map_msg.data if c >= 0) if self.map_msg else 0

    def pick_goal(self, min_d=None, blacklist=()):
        m = self.map_msg
        if m is None:
            return None
        cl = int(self.get_parameter('clearance_cells').value or 5)
        if min_d is None:
            min_d = float(self.get_parameter('min_goal_dist').value or 1.0)
        info, data = m.info, m.data
        w, h, res = info.width, info.height, info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        rx, ry = self.pose

        def free(cx, cy):
            return 0 <= cx < w and 0 <= cy < h and 0 <= data[cy * w + cx] <= 10

        best, best_score = None, -1.0
        for cy in range(cl, h - cl, 2):
            for cx in range(cl, w - cl, 2):
                if not free(cx, cy):
                    continue
                if not all(free(cx + dx, cy + dy)
                           for dx in (-cl, 0, cl) for dy in (-cl, 0, cl)):
                    continue
                frontier = sum(
                    1 for dx in (-cl - 2, 0, cl + 2) for dy in (-cl - 2, 0, cl + 2)
                    if 0 <= cx + dx < w and 0 <= cy + dy < h
                    and data[(cy + dy) * w + (cx + dx)] == -1)
                wx, wy = ox + cx * res, oy + cy * res
                d = math.dist((wx, wy), (rx, ry))
                if d < min_d:
                    continue
                # avoid goals we already failed to reach
                if any(math.dist((wx, wy), b) < 0.6 for b in blacklist):
                    continue
                score = frontier * 2.0 + d
                if score > best_score:
                    best_score, best = score, (wx, wy)
        return best

    def navigate(self, x, y, timeout=120):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0
        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15)
        handle = fut.result()
        if not handle or not handle.accepted:
            return 'rejected'
        rf = handle.get_result_async()
        t0 = time.time()
        while not rf.done() and time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.5)
        return rf.result().status if rf.done() else 'timeout'

    def save_map(self):
        name = str(self.get_parameter('map_save_name').value)
        if not self.saver.wait_for_service(timeout_sec=10):
            self.get_logger().error('map save service unavailable')
            return False
        req = SaveMap.Request()
        req.name = StringMsg(data=name)
        fut = self.saver.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20)
        ok = fut.result() is not None
        self.get_logger().info(f'map saved to {name}: {"OK" if ok else "FAILED"}')
        return ok

    def explore(self):
        max_goals = int(self.get_parameter('max_goals').value or 20)
        min_growth = int(self.get_parameter('min_growth').value or 150)
        if not self.nav.wait_for_server(timeout_sec=30):
            self.get_logger().error('Nav2 action server unavailable')
            return
        self.spin_for(3)
        self.look_around()          # seed the map before the first goal
        self.spin_for(2)
        known_before, dry = self.known_cells(), 0
        blacklist = []
        for i in range(1, max_goals + 1):
            self.spin_for(3)
            goal_xy = (self.pick_goal(blacklist=blacklist)
                       or self.pick_goal(min_d=0.4, blacklist=blacklist))
            if goal_xy is None:
                self.get_logger().info(f'[{i}] no reachable goal, sweeping again')
                self.look_around(0.5)
                continue
            self.get_logger().info(
                f'[{i}/{max_goals}] goal ({goal_xy[0]:.2f},{goal_xy[1]:.2f}) '
                f'known={known_before}')
            status = self.navigate(*goal_xy)
            self.spin_for(2)
            known = self.known_cells()
            grew = known - known_before
            known_before = known
            self.get_logger().info(f'  -> status={status} (4=SUCCEEDED), grew +{grew}')
            if status == 4:
                # judge completeness only on journeys that actually happened
                dry_limit = int(self.get_parameter('dry_limit').value or 2)
                dry = dry + 1 if grew < min_growth else 0
                if dry >= dry_limit:
                    self.get_logger().info('map stopped growing -> complete')
                    break
            else:
                blacklist.append(goal_xy)
        self.get_logger().info(f'exploration finished, known={self.known_cells()}')
        self.save_map()


def main(args=None):
    rclpy.init(args=args)
    node = AutoExplorer()
    try:
        node.explore()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
