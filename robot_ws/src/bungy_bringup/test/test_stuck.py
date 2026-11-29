from bungy_bringup.stuck import Stuck


def test_three_failures_in_place_are_stuck():
    s = Stuck(fails=3)
    assert not s.failure(0.0, 0.0, 0.0, 2.0, 0.0)
    assert not s.failure(5.0, 0.05, 0.0, 2.0, 0.5)
    assert s.failure(10.0, 0.0, 0.05, 3.0, -0.3)


def test_moving_away_resets_the_count():
    s = Stuck(fails=3, radius=0.3)
    s.failure(0.0, 0.0, 0.0, 2.0, 0.0)
    s.failure(5.0, 0.0, 0.0, 2.0, 0.0)
    s.moved(1.0, 0.0)                      # drove a metre: it was not stuck
    assert not s.failure(10.0, 1.0, 0.0, 3.0, 0.0)


def test_failed_direction_is_avoided_for_a_while():
    s = Stuck(fails=3, avoid_time=60.0)
    for t in (0.0, 1.0, 2.0):
        s.failure(t, 0.0, 0.0, 2.0, 0.0)  # everything east fails
    assert s.avoids(10.0, 4.0, 0.5)        # still east (7 degrees off)
    assert not s.avoids(10.0, 0.0, 3.0)    # north is fine
    assert not s.avoids(10.0, -2.0, 0.0)   # west is fine
    assert not s.avoids(10.0, 0.1, 0.0)    # right next to the robot is not "a direction"
    assert not s.avoids(70.0, 4.0, 0.5)    # expired
