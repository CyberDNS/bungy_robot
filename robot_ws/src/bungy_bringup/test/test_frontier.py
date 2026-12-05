import numpy as np

from bungy_bringup import frontier

RES = 0.05


def room(width_m=4.0, height_m=3.0, known_width_m=2.0):
    """Walled room, the left part known (free), the right part unknown."""
    h, w = int(height_m / RES), int(width_m / RES)
    data = np.full((h, w), -1, dtype=np.int8)
    data[:, :int(known_width_m / RES)] = 0
    data[0, :], data[-1, :], data[:, 0] = 100, 100, 100
    return frontier.Grid(data, RES, 0.0, 0.0)


def test_goal_on_the_edge_of_the_known_area():
    goals, mask = frontier.find_goals(room(), (0.5, 1.5))
    assert goals
    g = goals[0]
    assert 1.7 < g.x < 2.0          # just inside the known part, at the frontier
    assert 0.2 < g.y < 2.8          # kept away from the walls
    assert g.size > 2.0             # the whole open side is one frontier
    assert mask[:, int(2.0 / RES) - 1].any()


def test_fully_known_room_has_no_goals():
    grid = room(known_width_m=4.0)
    grid.data[:, -1] = 100
    goals, mask = frontier.find_goals(grid, (0.5, 1.5))
    assert goals == []
    assert not mask.any()


def test_blocked_goal_is_skipped():
    goals, _ = frontier.find_goals(room(), (0.5, 1.5))
    again, _ = frontier.find_goals(room(), (0.5, 1.5), blocked=[(goals[0].x, goals[0].y)],
                                   blocked_radius=5.0)
    assert again == []


def test_frontier_behind_a_wall_is_not_reachable():
    grid = room()
    grid.data[:, int(1.0 / RES)] = 100     # full wall between robot and frontier
    goals, _ = frontier.find_goals(grid, (0.5, 1.5))
    assert goals == []


def test_narrow_gap_is_not_reachable():
    grid = room()
    col = int(1.0 / RES)
    grid.data[:, col] = 100
    grid.data[28:32, col] = 0              # 0.2 m gap: too narrow for 0.2 m clearance on each side
    assert frontier.find_goals(grid, (0.5, 1.5))[0] == []
    grid.data[18:42, col] = 0              # 1.2 m doorway
    assert frontier.find_goals(grid, (0.5, 1.5))[0]


def test_small_frontier_is_ignored():
    grid = room(known_width_m=4.0)
    grid.data[:, -1] = 100
    grid.data[30:33, 40:43] = -1           # 15 cm unknown blob in the middle
    assert frontier.find_goals(grid, (0.5, 1.5), min_size=1.0)[0] == []


def test_robot_next_to_a_wall_still_plans():
    goals, _ = frontier.find_goals(room(), (0.08, 1.5))   # 3 cm from the wall, inside clearance
    assert goals


def test_near_frontier():
    grid = room()
    _, mask = frontier.find_goals(grid, (0.5, 1.5))
    assert frontier.near_frontier(grid, mask, 1.9, 1.5, 0.2)
    assert not frontier.near_frontier(grid, mask, 0.5, 1.5, 0.2)


def test_long_frontier_survives_a_visited_end():
    # the nearest point of the 2.8 m frontier was visited: another point of it is still a goal
    goals, _ = frontier.find_goals(room(), (0.5, 1.5))
    near = (goals[0].x, goals[0].y)
    again, _ = frontier.find_goals(room(), (0.5, 1.5), blocked=[near], blocked_radius=0.4)
    assert again
    assert all(np.hypot(g.x - near[0], g.y - near[1]) >= 0.4 for g in again)


def test_speckled_far_area_is_reachable():
    # far-away free space seen only through fanned-out rays: free cells with 1-cell gaps
    grid = room(known_width_m=1.0)
    grid.data[1:-1, int(1.0 / RES):int(2.5 / RES):2] = 0     # every other column free
    goals, _ = frontier.find_goals(grid, (0.5, 1.5))
    assert goals
    assert max(g.x for g in goals) > 2.0      # the frontier beyond the speckle is reached
