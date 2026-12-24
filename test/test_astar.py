from drone_planner.astar import AStarPlanner


def test_straight_line_without_obstacles():
    path = AStarPlanner().plan((0.0, 0.0, 0.0), (5.0, 0.0, 0.0))
    assert path[0] == (0.0, 0.0, 0.0)
    assert path[-1] == (5.0, 0.0, 0.0)
    assert len(path) == 6


def test_path_goes_around_obstacle():
    planner = AStarPlanner(obstacle_radius=1.0)
    planner.add_obstacle(5.0, 0.0, 0.0)
    path = planner.plan((0.0, 0.0, 0.0), (10.0, 0.0, 0.0))

    assert path, 'expected a path around the obstacle'
    assert path[-1] == (10.0, 0.0, 0.0)
    for point in path:
        cell = tuple(int(c) for c in point)
        assert cell not in planner.obstacles


def test_blocked_goal_returns_empty_path():
    planner = AStarPlanner(obstacle_radius=1.0)
    planner.add_obstacle(10.0, 0.0, 0.0)
    assert planner.plan((0.0, 0.0, 0.0), (10.0, 0.0, 0.0)) == []
