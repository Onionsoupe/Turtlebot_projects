import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import math
from tf2_ros import Buffer, TransformListener


class Explorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        self.marker_pub = self.create_publisher(
            Marker,
            '/frontiers',
            10
        )

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )

        self.map_data = None
        self.goal_active = False

        # blacklist for unreachable goals
        self.failed_goals = []

        self.get_logger().info("Frontier Explorer Started")

    def get_robot_pose(self):

        try:
            transform = self.tf_buffer.lookup_transform(
                "map",
                "base_link",
                rclpy.time.Time()
            )

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            return x, y

        except Exception:
            self.get_logger().warn("TF lookup failed")
            return None

    def map_callback(self, msg):

        if self.goal_active:
            return

        self.map_data = msg

        frontiers = self.detect_frontiers(msg)

        if len(frontiers) == 0:
            self.get_logger().info("No frontiers found")
            return

        self.publish_frontiers(frontiers, msg)

        goal = self.choose_goal(frontiers)

        if goal is not None:
            self.send_goal(goal)

    def detect_frontiers(self, map_msg):

        width = map_msg.info.width
        height = map_msg.info.height
        data = map_msg.data

        frontiers = []

        for y in range(1, height - 1):
            for x in range(1, width - 1):

                idx = y * width + x

                if data[idx] != 0:
                    continue

                neighbors = [
                    data[idx - 1],
                    data[idx + 1],
                    data[idx - width],
                    data[idx + width]
                ]

                # frontier condition
                if -1 not in neighbors:
                    continue

                # obstacle filter
                obstacle_neighbors = [
                    data[idx - 1],
                    data[idx + 1],
                    data[idx - width],
                    data[idx + width],
                    data[idx - width - 1],
                    data[idx - width + 1],
                    data[idx + width - 1],
                    data[idx + width + 1]
                ]

                if 100 in obstacle_neighbors:
                    continue

                frontiers.append((x, y))

        return frontiers

    def grid_to_world(self, x, y, map_msg):

        resolution = map_msg.info.resolution
        origin = map_msg.info.origin.position

        world_x = origin.x + x * resolution
        world_y = origin.y + y * resolution

        return world_x, world_y

    def choose_goal(self, frontiers):

        map_msg = self.map_data

        pose = self.get_robot_pose()
        if pose is None:
            return None

        robot_x, robot_y = pose

        best_goal = None
        best_distance = float('inf')

        for x, y in frontiers:

            wx, wy = self.grid_to_world(x, y, map_msg)

            distance = math.sqrt((wx - robot_x)**2 + (wy - robot_y)**2)

            # reject too close goals
            if distance < 1.0:
                continue

            # reject blacklisted goals
            if (wx, wy) in self.failed_goals:
                continue

            if distance < best_distance:

                best_distance = distance
                best_goal = (wx, wy)

        return best_goal

    def send_goal(self, goal):

        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("Nav2 action server not available")
            return

        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = goal[0]
        pose.pose.position.y = goal[1]
        pose.pose.orientation.w = 1.0

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose

        self.goal_active = True
        self.current_goal = goal

        send_goal_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )

        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().info("Goal rejected")
            self.goal_active = False
            return

        self.get_logger().info("Goal accepted")

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):

        result = future.result().result

        # if navigation failed add to blacklist
        if result is None:
            self.failed_goals.append(self.current_goal)
            self.get_logger().warn("Goal failed, blacklisting")

        else:
            self.get_logger().info("Goal reached")

        self.goal_active = False

    def feedback_callback(self, feedback_msg):
        pass

    def publish_frontiers(self, frontiers, map_msg):

        marker = Marker()

        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()

        marker.type = Marker.POINTS
        marker.action = Marker.ADD

        marker.scale.x = 0.1
        marker.scale.y = 0.1

        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0

        for x, y in frontiers:

            wx, wy = self.grid_to_world(x, y, map_msg)

            p = Point()
            p.x = wx
            p.y = wy
            p.z = 0.0

            marker.points.append(p)

        self.marker_pub.publish(marker)


def main(args=None):

    rclpy.init(args=args)

    node = Explorer()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
