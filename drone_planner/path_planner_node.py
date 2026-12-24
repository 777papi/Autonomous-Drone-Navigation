"""Plans a route with A* and feeds the waypoints to the offboard node."""

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from drone_planner.astar import AStarPlanner
from drone_planner.offboard_node import OffboardControl

# NED metres: x north, y east, z down (negative = up)
START = (0.0, 0.0, -2.0)
GOAL = (20.0, 10.0, -10.0)

OBSTACLES = [
    (5.0, 3.0, -4.0),
    (8.0, 6.0, -6.0),
    (10.0, 5.0, -5.0),
    (12.0, 4.0, -8.0),
    (15.0, 8.0, -8.0),
    (17.0, 6.0, -9.0),
]

WAYPOINT_TOLERANCE = 0.8   # metres


class PathPlannerNode(Node):
    def __init__(self, offboard):
        super().__init__('path_planner_node')
        self.offboard = offboard

        planner = AStarPlanner(grid_size=1.0, obstacle_radius=1.5)
        for x, y, z in OBSTACLES:
            planner.add_obstacle(x, y, z)

        self.waypoints = planner.plan(START, GOAL)
        self.index = 0

        if not self.waypoints:
            self.get_logger().error('A* found no path, check the obstacle list')
        else:
            self.get_logger().info(
                f'A* found {len(self.waypoints)} waypoints '
                f'({len(OBSTACLES)} obstacles)')
            self.offboard.set_target(*self.waypoints[0])

        self.create_timer(1.0, self.follow_path)

    def follow_path(self):
        if not self.waypoints:
            return

        if self.index >= len(self.waypoints):
            self.get_logger().info('Mission complete, all waypoints reached')
            return

        if self.offboard.reached_target(WAYPOINT_TOLERANCE):
            self.get_logger().info(f'Reached waypoint {self.index}')
            self.index += 1
            if self.index < len(self.waypoints):
                wp = self.waypoints[self.index]
                self.get_logger().info(
                    f'Going to waypoint {self.index}/{len(self.waypoints) - 1}: {wp}')
                self.offboard.set_target(*wp)


def main(args=None):
    rclpy.init(args=args)

    offboard = OffboardControl()
    planner = PathPlannerNode(offboard)

    executor = MultiThreadedExecutor()
    executor.add_node(offboard)
    executor.add_node(planner)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        offboard.destroy_node()
        planner.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
