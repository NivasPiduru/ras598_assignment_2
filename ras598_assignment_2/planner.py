import rclpy
from rclpy.node import Node
from example_interfaces.srv import Trigger
import cv2
import numpy as np
import os
import heapq
import math
from visualization_msgs.msg import MarkerArray, Marker
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32


class PlannerNode(Node):

    def energy_callback(self, msg):
        self.energy = msg.data

    def __init__(self):
        super().__init__('planner_node')
        self.get_logger().info('Planner node started!')
        self.marker_pub = self.create_publisher(MarkerArray, '/planner_markers', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth', self.gt_callback, 10)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.got_position = False

        self.current_waypoint_idx = 1
        self.state = 'ROTATE'
        self.mission_complete = False

        self.get_task()
        self.build_occupancy_grid()
        self.path = self.run_astar()
        self.pruned_path = self.prune_path(self.path)
        # Tried to merge close waypoints
        self.pruned_path = self.merge_close_waypoints(self.pruned_path)

        self.create_timer(1.0, self.publish_markers_timer)
        self.create_timer(0.1, self.control_loop)


        self.create_subscription(Float32, '/energy_consumed', self.energy_callback, 10)
        self.energy = 0.0

    def gt_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)
        self.got_position = True

    def publish_markers_timer(self):
        if self.pruned_path and self.current_waypoint_idx < len(self.pruned_path):
            current_goal = self.pruned_path[self.current_waypoint_idx]
        else:
            current_goal = None
        self.publish_markers(self.path, self.pruned_path, current_goal)

    def get_task(self):
        client = self.create_client(Trigger, '/get_task')
        self.get_logger().info('Waiting for /get_task service...')
        client.wait_for_service(timeout_sec=5.0)
        request = Trigger.Request()
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response.success:
            coords = response.message.split(',')
            self.start_x = float(coords[0])
            self.start_y = float(coords[1])
            self.goal_x  = float(coords[2])
            self.goal_y  = float(coords[3])
            self.get_logger().info(f'Start: ({self.start_x}, {self.start_y})')
            self.get_logger().info(f'Goal:  ({self.goal_x}, {self.goal_y})')
        else:
            self.get_logger().error('Failed to get task!')

    def build_occupancy_grid(self):
        img_path = os.path.join(os.path.dirname(__file__), 'cave_filled.png')
        img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
        self.get_logger().info(f'Image loaded: {img.shape}')
        self.resolution = 0.2
        self.grid_size = 80
        self.origin = -8.0
        img_resized = cv2.resize(img, (self.grid_size, self.grid_size),
                                 interpolation=cv2.INTER_NEAREST)
        self.grid = (img_resized < 128).astype(np.uint8)
        inflation_cells = 4
        kernel = np.ones((2*inflation_cells+1, 2*inflation_cells+1), np.uint8)
        self.grid = cv2.dilate(self.grid, kernel)
        self.get_logger().info(f'Grid built: {self.grid_size}x{self.grid_size}')
        self.get_logger().info(f'Inflation radius: {inflation_cells} cells')

    def run_astar(self):
        start_col = int((self.start_x - self.origin) / self.resolution)
        start_row = int(self.grid_size - (self.start_y - self.origin) / self.resolution)
        goal_col  = int((self.goal_x - self.origin) / self.resolution)
        goal_row  = int(self.grid_size - (self.goal_y - self.origin) / self.resolution)

        self.get_logger().info(f'Start cell: ({start_row}, {start_col})')
        self.get_logger().info(f'Goal cell:  ({goal_row}, {goal_col})')
        self.get_logger().info(f'Start cell value: {self.grid[start_row][start_col]}')
        self.get_logger().info(f'Goal cell value:  {self.grid[goal_row][goal_col]}')

        if self.grid[start_row][start_col] == 1:
            self.get_logger().error('Start is inside a wall!')
            return []
        if self.grid[goal_row][goal_col] == 1:
            self.get_logger().error('Goal is inside a wall!')
            return []

        def heuristic(row, col):
            return math.sqrt((row - goal_row)**2 + (col - goal_col)**2)

        open_list = []
        heapq.heappush(open_list, (0, 0, start_row, start_col))
        g_scores = {(start_row, start_col): 0}
        parents = {(start_row, start_col): None}
        closed_set = set()

        neighbors = [
            (-1,  0, 1.0),
            ( 1,  0, 1.0),
            ( 0, -1, 1.0),
            ( 0,  1, 1.0),
            (-1, -1, 1.414),
            (-1,  1, 1.414),
            ( 1, -1, 1.414),
            ( 1,  1, 1.414),
        ]

        while open_list:
            f, g, row, col = heapq.heappop(open_list)
            if (row, col) in closed_set:
                continue
            closed_set.add((row, col))

            if (row, col) == (goal_row, goal_col):
                path = []
                current = (goal_row, goal_col)
                while current is not None:
                    r, c = current
                    world_x = (c * self.resolution) + self.origin + self.resolution/2
                    world_y = self.origin + (self.grid_size - r) * self.resolution - self.resolution/2
                    path.append((world_x, world_y))
                    current = parents[current]
                path.reverse()
                self.get_logger().info(f'Path found! {len(path)} waypoints')
                return path

            for dr, dc, cost in neighbors:
                nr, nc = row + dr, col + dc
                if nr < 0 or nr >= self.grid_size or nc < 0 or nc >= self.grid_size:
                    continue
                if self.grid[nr][nc] == 1:
                    continue
                if (nr, nc) in closed_set:
                    continue
                new_g = g + cost
                if (nr, nc) not in g_scores or new_g < g_scores[(nr, nc)]:
                    g_scores[(nr, nc)] = new_g
                    h = heuristic(nr, nc)
                    f = new_g + h
                    heapq.heappush(open_list, (f, new_g, nr, nc))
                    parents[(nr, nc)] = (row, col)

        self.get_logger().error('No path found!')
        return []
    def merge_close_waypoints(self, path, min_dist=1.0):
        if len(path) <= 2:
            return path
        merged = [path[0]]
        for i in range(1, len(path)-1):
            wx0, wy0 = merged[-1]
            wx1, wy1 = path[i]
            dist = math.sqrt((wx1-wx0)**2 + (wy1-wy0)**2)
            if dist > min_dist:
                merged.append(path[i])
        merged.append(path[-1])
        self.get_logger().info(f'After merging: {len(merged)} waypoints')
        return merged

    def publish_markers(self, raw_path, pruned_path=None, current_goal=None):
        ma = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        ma.markers.append(clear)

        if raw_path:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = 0
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.1
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 0.0
            m.color.a = 1.0
            for wx, wy in raw_path:
                p = Point()
                p.x = wx
                p.y = wy
                p.z = 0.0
                m.points.append(p)
            ma.markers.append(m)

        if pruned_path:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = 1
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.15
            m.color.r = 0.0
            m.color.g = 0.0
            m.color.b = 1.0
            m.color.a = 1.0
            for wx, wy in pruned_path:
                p = Point()
                p.x = wx
                p.y = wy
                p.z = 0.0
                m.points.append(p)
            ma.markers.append(m)
        

        # Red sphere = current target waypoint
        if current_goal is not None:
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.id = 2
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = current_goal[0]
            m.pose.position.y = current_goal[1]
            m.pose.position.z = 0.0
            m.pose.orientation.w = 1.0
            m.scale.x = 0.3
            m.scale.y = 0.3
            m.scale.z = 0.3
            m.color.r = 1.0
            m.color.g = 0.0
            m.color.b = 0.0
            m.color.a = 1.0
            ma.markers.append(m)
        self.marker_pub.publish(ma)

    def has_los(self, r0, c0, r1, c1):
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        r, c = r0, c0
        sr = 1 if r1 > r0 else -1
        sc = 1 if c1 > c0 else -1

        if dc > dr:
            err = dc / 2
            while c != c1:
                if self.grid[r][c] == 1:
                    return False
                err -= dr
                if err < 0:
                    r += sr
                    err += dc
                c += sc
        else:
            err = dr / 2
            while r != r1:
                if self.grid[r][c] == 1:
                    return False
                err -= dc
                if err < 0:
                    c += sc
                    err += dr
                r += sr
        return True

    def prune_path(self, path):
        if len(path) <= 2:
            return path
        pruned = [path[0]]
        i = 0
        while i < len(path) - 1:
            wx0, wy0 = path[i]
            r0 = int(self.grid_size - (wy0 - self.origin) / self.resolution)
            c0 = int((wx0 - self.origin) / self.resolution)
            j = len(path) - 1
            while j > i + 1:
                wx1, wy1 = path[j]
                r1 = int(self.grid_size - (wy1 - self.origin) / self.resolution)
                c1 = int((wx1 - self.origin) / self.resolution)
                if self.has_los(r0, c0, r1, c1):
                    break
                j -= 1
            pruned.append(path[j])
            i = j
        self.get_logger().info(f'Pruned path: {len(pruned)} waypoints')
        for i, (wx, wy) in enumerate(pruned):
            self.get_logger().info(f'  {i}: ({wx:.2f}, {wy:.2f})')
        return pruned

    def control_loop(self):
        if not self.got_position:
            return
        if self.mission_complete:
            return
        if not self.pruned_path:
            return
        if self.current_waypoint_idx >= len(self.pruned_path):
            self.get_logger().info('Mission Complete!')
            self.get_logger().info(f'Final position: ({self.robot_x:.2f}, {self.robot_y:.2f})')
            self.mission_complete = True
            cmd = Twist()
            self.cmd_pub.publish(cmd)
            return

        wx, wy = self.pruned_path[self.current_waypoint_idx]
        dx = wx - self.robot_x
        dy = wy - self.robot_y
        distance = math.sqrt(dx**2 + dy**2)
        desired_angle = math.atan2(dy, dx)
        heading_error = math.atan2(
            math.sin(desired_angle - self.robot_yaw),
            math.cos(desired_angle - self.robot_yaw)
        )

        cmd = Twist()

        if self.state == 'ROTATE':
            if abs(heading_error) > 0.1:
                cmd.angular.z = 1.5 * heading_error
                cmd.linear.x = 0.05
            else:
                self.state = 'DRIVE'
                self.get_logger().info(f'Driving to waypoint {self.current_waypoint_idx}')

        elif self.state == 'DRIVE':
            if distance > 1.5:
                cmd.linear.x = 1.0
                cmd.angular.z = 9.0 * heading_error
            elif distance > 0.3:
                cmd.linear.x = 1.0
                cmd.angular.z = 0.1 * heading_error
            else:
                self.current_waypoint_idx += 1
                self.state = 'ROTATE'
                cmd.linear.x = 0.6
                cmd.angular.z = 0.3 * heading_error
                self.get_logger().info(f'Reached waypoint {self.current_waypoint_idx}')

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()