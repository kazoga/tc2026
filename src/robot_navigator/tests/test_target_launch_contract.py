"""LaunchDescriptionの引数伝播を検査する。Node・LaunchServiceは実行しない。"""

import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions


PACKAGE = Path(__file__).resolve().parents[1]


def load_launch(filename):
    spec = importlib.util.spec_from_file_location(
        'navigator_launch_contract', PACKAGE / 'launch' / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def resolve(context, value):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def context_for(description, **overrides):
    context = LaunchContext()
    context.launch_configurations.update(
        param_file=str(PACKAGE / 'params' / 'default.yaml'))
    context.launch_configurations.update(overrides)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            # 引数の宣言だけを評価する。プロセス起動アクションは実行しない。
            action.execute(context)
    return context


def navigator_description(monkeypatch):
    module = load_launch('robot_navigator.launch.py')
    original_node = module.Node
    configured = []

    def capture_node(**kwargs):
        node = original_node(**kwargs)
        configured.append((node, kwargs))
        return node

    monkeypatch.setattr(module, 'Node', capture_node)
    description = module.generate_launch_description()
    assert len(configured) == 1
    node, arguments = configured[0]
    assert node in description.entities
    return description, arguments


@pytest.mark.parametrize('filename', ['robot_navigator.launch.py', 'all.launch.py'])
def test_launch_defaults_declare_state_and_route_inputs(filename):
    description = load_launch(filename).generate_launch_description()
    context = context_for(description)
    assert context.launch_configurations['follower_state_topic'] == '/follower_state'
    assert context.launch_configurations['active_route_topic'] == '/active_route'
    assert context.launch_configurations['active_target_topic'] == '/active_target'


def test_navigator_remaps_state_and_route_independently_of_display_topic(monkeypatch):
    description, arguments = navigator_description(monkeypatch)
    context = context_for(description,
                          follower_state_topic='/robot_b/follower_state',
                          active_route_topic='/mission_b/active_route',
                          active_target_topic='/display/active_target')
    remaps = {resolve(context, source): resolve(context, target)
              for source, target in arguments['remappings']}
    assert remaps['follower_state'] == '/robot_b/follower_state'
    assert remaps['active_route'] == '/mission_b/active_route'
    assert remaps['active_target'] == '/display/active_target'


def test_all_launch_passes_selected_state_and_route_to_navigator(monkeypatch):
    description = load_launch('all.launch.py').generate_launch_description()
    context = context_for(description,
                          follower_state_topic='/robot_b/follower_state',
                          active_route_topic='/mission_b/active_route',
                          active_target_topic='/display/active_target')
    includes = [action for action in description.entities
                if isinstance(action, IncludeLaunchDescription)
                and 'follower_state_topic' in dict(action.launch_arguments)]
    assert len(includes) == 1
    passed_arguments = {resolve(context, name): resolve(context, value)
                        for name, value in includes[0].launch_arguments}
    assert passed_arguments['follower_state_topic'] == '/robot_b/follower_state'
    assert passed_arguments['active_route_topic'] == '/mission_b/active_route'
    assert passed_arguments['active_target_topic'] == '/display/active_target'

    child, node_arguments = navigator_description(monkeypatch)
    child_context = context_for(child, **passed_arguments)
    remaps = {resolve(child_context, source): resolve(child_context, target)
              for source, target in node_arguments['remappings']}
    assert remaps['follower_state'] == '/robot_b/follower_state'
    assert remaps['active_route'] == '/mission_b/active_route'
