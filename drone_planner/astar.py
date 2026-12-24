"""3D grid A* used by the path planner node.

Coordinates are in metres, NED frame (z is negative when the drone is above
the ground). Everything is snapped to a grid of `grid_size` metres.
"""

import heapq
import math


class AStarPlanner:
    def __init__(self, grid_size=1.0, obstacle_radius=1.0, margin=5):
        self.grid_size = grid_size
        self.obstacle_radius = obstacle_radius
        # How many cells beyond the start/goal box the search may wander.
        self.margin = margin
        self.obstacles = set()

        steps = (-1, 0, 1)
        self.moves = [
            (dx, dy, dz, math.sqrt(dx * dx + dy * dy + dz * dz) * grid_size)
            for dx in steps
            for dy in steps
            for dz in steps
            if (dx, dy, dz) != (0, 0, 0)
        ]

    def _to_grid(self, point):
        return tuple(int(c / self.grid_size) for c in point)

    def _to_world(self, cell):
        return tuple(c * self.grid_size for c in cell)

    def add_obstacle(self, x, y, z):
        """Block a cube of cells around (x, y, z), sized by obstacle_radius."""
        ox, oy, oz = self._to_grid((x, y, z))
        r = int(self.obstacle_radius / self.grid_size) + 1
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                for dz in range(-r, r + 1):
                    self.obstacles.add((ox + dx, oy + dy, oz + dz))

    @staticmethod
    def _heuristic(a, b):
        return math.dist(a, b)

    def plan(self, start, goal):
        """Return a list of (x, y, z) waypoints from start to goal.

        Returns an empty list if the goal is blocked or no path exists.
        """
        start_cell = self._to_grid(start)
        goal_cell = self._to_grid(goal)

        if goal_cell in self.obstacles:
            return []

        low = tuple(min(s, g) - self.margin for s, g in zip(start_cell, goal_cell))
        high = tuple(max(s, g) + self.margin for s, g in zip(start_cell, goal_cell))

        open_heap = [(self._heuristic(start_cell, goal_cell), 0.0, start_cell)]
        came_from = {}
        best_cost = {start_cell: 0.0}

        while open_heap:
            _, cost, current = heapq.heappop(open_heap)

            if current == goal_cell:
                return self._build_path(came_from, current, start)

            # A cheaper route to this cell was found after it was queued.
            if cost > best_cost.get(current, math.inf):
                continue

            for dx, dy, dz, step_cost in self.moves:
                neighbour = (current[0] + dx, current[1] + dy, current[2] + dz)

                if neighbour in self.obstacles:
                    continue
                if any(n < lo or n > hi for n, lo, hi in zip(neighbour, low, high)):
                    continue

                new_cost = cost + step_cost
                if new_cost < best_cost.get(neighbour, math.inf):
                    best_cost[neighbour] = new_cost
                    came_from[neighbour] = current
                    priority = new_cost + self._heuristic(neighbour, goal_cell)
                    heapq.heappush(open_heap, (priority, new_cost, neighbour))

        return []

    def _build_path(self, came_from, current, start):
        path = []
        while current in came_from:
            path.append(self._to_world(current))
            current = came_from[current]
        path.append(tuple(start))
        path.reverse()
        return path
