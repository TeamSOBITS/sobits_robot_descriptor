"""end_effectors: a robot references its hands' descriptors (groups, cameras, TCP per side)."""
import pytest
import yaml
from conftest import DATA

from sobits_robot_descriptor import DescriptorError, load_file, resolve_path
from sobits_robot_descriptor.validate import check

HANDS = DATA / 'hands'
ARMED = HANDS / 'armed.robot.yaml'


@pytest.fixture
def hands_env(clean_env):
    clean_env.setenv('SOBITS_ROBOT_DESCRIPTOR_PATH', str(HANDS))
    return clean_env


def test_left_hand_by_reference(hands_env):
    d = load_file(ARMED)
    assert [g.name for g in d.groups] == ['arm_left', 'arm_right', 'hand_left']
    assert [c.name for c in d.cameras] == ['hand_left_camera']
    (ee,) = d.ee
    assert (ee.name, ee.ee_link, ee.reference_frame) == ('left', 'hand_left_end_effector_link', 'torso_link')
    assert ee.control.group == 'arm_left'
    # the hand's group states come with its group
    assert d.group('hand_left').states == {'open': {'left_finger_joint': 'upper'}, 'close': {'left_finger_joint': 0.0}}


def test_side_args_and_variant_pass_through(hands_env):
    d = load_file(ARMED, args={'hand_right_type': 'gripper'})
    assert [g.name for g in d.groups][-2:] == ['hand_right', 'hand_right_b']  # variant b from the robot's build
    right = d.end_effector('right')
    assert (right.ee_link, right.reference_frame, right.control) == (
        'hand_right_end_effector_link', 'base_footprint', None)
    assert [g.name for g in load_file(ARMED, args={'hand_right_type': 'gripper', 'build': 'a'}).groups][-1] == \
        'hand_right'


def test_no_hand(hands_env):
    d = load_file(ARMED, args={'hand_left_type': 'none'})
    assert ([g.name for g in d.groups], d.cameras, d.ee) == (['arm_left', 'arm_right'], [], [])


def test_the_tcp_belongs_to_the_hand(hands_env, tmp_path):
    data = yaml.safe_load(ARMED.read_text())
    data['ee'] = [{'name': 'left', 'ee_link': 'tool_link', 'reference_frame': 'base_footprint'}]
    path = tmp_path / 'armed.robot.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(DescriptorError, match='belongs to the hand'):
        load_file(path)


def test_any_package_config_is_found(clean_env, tmp_path):
    cfg = tmp_path / 'share' / 'gripper_description' / 'config'
    cfg.mkdir(parents=True)
    (cfg / 'gripper_floating.robot.yaml').write_text('x: 1\n')
    clean_env.setenv('AMENT_PREFIX_PATH', str(tmp_path))
    assert resolve_path('gripper_floating') == str(cfg / 'gripper_floating.robot.yaml')


def test_validate_end_effectors():
    data = yaml.safe_load(ARMED.read_text())
    assert check(data)[0] == []
    data['end_effectors'] = [{'side': 'up', 'type': 'gripper', 'type_arg': 'hand_left_type', 'ee': {'ee_link': 'x'}},
                             {'side': 'left', 'type_arg': 'no_such_arg'}]
    errors = '\n'.join(check(data)[0])
    for text in ('side must be left or right', 'exactly one of type', "unknown key 'ee_link'", 'is not a urdf arg'):
        assert text in errors
