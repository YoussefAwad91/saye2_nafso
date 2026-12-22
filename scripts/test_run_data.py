"""The window must name the real reason when the car stops itself."""
import math

from run_data import RunData


def standing(seconds=5., **last):
    """A run that drove, then asked for no speed for this long, with every sensor fresh unless changed."""
    run = RunData(2)
    run.moved, run.still_since, run.now = True, 10., 10. + seconds
    run.truth = [(run.now, 5.8, 0, 0, 0, 0)]
    run.estimate, run.lane, run.range = [(run.now,)], [(run.now, True, 0, 0, 1)], [(run.now, math.inf, 1.2)]
    for name, value in last.items():
        setattr(run, name, value)
    return run


def test_each_stop_has_its_own_reason():
    assert 'camera picture' in standing(lane=[(10., True, 0, 0, 1)]).why_still()[1]
    assert 'distance sensor' in standing(range=[(15., math.nan, 1.2)]).why_still()[1]
    assert 'position' in standing(estimate=[(10.,)]).why_still()[1]
    assert 'lane beside it' in standing(no_way_round=True, range=[(14.9, .7, 1.2), (15., math.nan, 1.2)]).why_still()[1]
    assert 'see the lane' in standing().why_still()[1]
    assert not standing().why_still()[0] and standing().status().startswith('Waiting at 5.8 m')


def test_a_safety_stop_is_for_good_and_comes_from_the_program_itself(tmp_path):
    log = tmp_path / 'launch.log'
    log.write_text('Starting smooth lane change to left\nLane change failed to')
    run = standing()
    run.read_log(log)
    assert not run.gave_up
    log.write_text('Starting smooth lane change to left\nLane change failed to settle; latched stop\n')
    run.read_log(log)
    assert run.why_still()[0] and "won't restart" in run.status()


def test_no_free_lane_is_over_once_the_car_picks_one(tmp_path):
    log = tmp_path / 'launch.log'
    log.write_text('Obstacle detected, but no confident adjacent lane is available\n')
    run = standing()
    run.read_log(log)
    assert run.no_way_round
    with log.open('a') as f:
        f.write('something else\n')
    run.read_log(log)
    assert run.no_way_round
    with log.open('a') as f:
        f.write('Switching target to left lane\n')
    run.read_log(log)
    assert not run.no_way_round


def test_short_waits_and_a_finished_run_are_not_called_stops():
    assert standing(.4).why_still() is None
    assert standing(finished=True, gave_up=True).why_still() is None
    assert standing(still_since=None).why_still() is None
