"""The window's settings: allowed ranges, the run's own file, and the check after a run."""
import json

from run_settings import BY_ID, clash, confirm, load, NOISE, ros_parameters, save, SETTINGS
import pytest

SPEED = 'lane_controller_node.cruise_speed_mps'
MISSING = 'ultrasonic_sim_adapter.invalid_probability'


@pytest.mark.parametrize('setting', SETTINGS, ids=lambda s: s.id)
def test_normal_value_is_allowed_and_values_outside_the_range_are_refused(setting):
    assert setting.read(f'{setting.normal:.9g}') == (setting.normal, '')
    for text in (str(setting.low - 1), str(setting.high + 1), 'fast', '', 'nan', 'inf'):
        value, message = setting.read(text)
        assert value is None and message


def test_run_file_holds_only_the_changes_in_the_programs_own_units():
    asked = {SPEED: .3, MISSING: 10, 'sensor_noise_adapter.seed': 7}
    assert ros_parameters(asked) == {
        'lane_controller_node': {'ros__parameters': {'cruise_speed_mps': .3}},
        'ultrasonic_sim_adapter': {'ros__parameters': {'invalid_probability': .1}}}


def test_a_value_counts_as_used_only_when_the_program_reports_it():
    def same(reported):
        return confirm({SPEED: .3}, reported)[0][3]
    assert same({'/lane_controller_node': {'cruise_speed_mps': .3}})
    assert not same({'/lane_controller_node': {'cruise_speed_mps': .25}})
    assert not same({})


def test_lane_turn_limit_cannot_exceed_the_box_turn_limit():
    lane = 'lane_controller_node.max_lane_follow_angular_speed_rps'
    box = 'lane_controller_node.max_angular_speed_rps'
    assert clash({}) is None
    assert clash({lane: .3, box: .2})[0] == lane


def test_a_saved_set_is_checked_again_when_opened(tmp_path):
    path = tmp_path / 'set.json'
    save(path, 2, 'Harsh', {SPEED: .3})
    assert load(path) == {'task': 2, 'noise': 'Harsh', 'changed': {SPEED: .3}, 'floor': 'Plain'}
    save(path, 1, 'Normal', {}, 'Corridor')
    assert load(path)['floor'] == 'Corridor'
    for bad in ({SPEED: 9}, {'unknown.setting': 1}):
        path.write_text(json.dumps({'task': 2, 'noise': 'Harsh', 'changed': bad}))
        with pytest.raises(ValueError):
            load(path)


def test_settings_say_when_they_do_nothing():
    assert set(NOISE) == {'Clean', 'Normal', 'New noise', 'Harsh'}
    assert BY_ID['sensor_noise_adapter.gyro_noise_std'].used(2, 'New noise') and not BY_ID[MISSING].used(2, 'New noise')
    assert BY_ID[MISSING].used(2, 'Harsh') and not BY_ID[MISSING].used(2, 'Normal')
    assert BY_ID['obstacle_detector_node.detection_range_m'].used(1, 'Normal')
