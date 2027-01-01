"""验证 dogdingwei 组合启动入口对驱动开关、10/20/25 Hz 频率覆盖及前后端参数传递的约束。"""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml

_spec = importlib.util.spec_from_file_location(
    'dogdingwei_launch', Path(__file__).resolve().parents[1] / 'launch/dogdingwei.launch.py')
dogdingwei = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(dogdingwei)


def _expand(overrides=None):
    description = dogdingwei.generate_launch_description()
    context = LaunchContext()
    if overrides:
        context.launch_configurations.update(overrides)
    expanded = []
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            expanded.extend(action.execute(context))
        else:
            expanded.append(action)
    return context, expanded


def _include_args(action, context):
    return {
        name: perform_substitutions(context, normalize_to_list_of_substitutions(value))
        for name, value in action.launch_arguments
    }


def _active_includes(actions, context):
    return [
        action for action in actions
        if isinstance(action, IncludeLaunchDescription)
        and (action.condition is None or action.condition.evaluate(context))
    ]


@pytest.mark.parametrize('mode', ['mapping', 'localization'])
def test_overrides_reach_frontend_and_backend_cleanly(mode, tmp_path):
    fe_cfg = str(tmp_path / 'lio.yaml')
    be_cfg = str(tmp_path / 'backend.yaml')
    prior = str(tmp_path / 'stones_aligned_bundle')
    overrides = {
        'frontend_config': fe_cfg,
        'backend_config': be_cfg,
        'input_type': 'livox',
        'lidar_topic': '/livox/lidar',
        'imu_topic': '/livox/imu',
        'imu_acceleration_scale': '9.81',
        'use_sim_time': 'false',
        'mode': mode,
        'prior_map': prior,
        'driver': 'false',
        'rviz': 'false',
    }
    context, expanded = _expand(overrides)
    children = _active_includes(expanded, context)
    assert len(children) == 2

    frontend = _include_args(children[0], context)
    backend = _include_args(children[1], context)

    assert frontend['config'] == fe_cfg
    assert frontend['output_resolution'] == ''
    assert backend['config_file'] == be_cfg
    assert backend['mode'] == mode
    assert backend['prior_map'] == prior
    assert backend['save_directory'] == ''
    assert backend['map_voxel_resolution'] == ''
    assert backend['startup_hint'] == ''

    for child, passed in zip(children, (frontend, backend)):
        child_desc = child.launch_description_source.get_launch_description(context)
        declared = {argument.name for argument in child_desc.get_launch_arguments()}
        assert set(passed) <= declared


@pytest.mark.parametrize('driver, freq_override, expected_freq, course', [
    ('true', '', 20.0, 'stones'),
    ('true', '', 20.0, 'gap'),
    ('true', '10.0', 10.0, 'stones'),
    ('false', '', None, 'stones'),
])
def test_driver_toggle_and_publish_freq_override(driver, freq_override, expected_freq, course):
    overrides = {'driver': driver, 'course': course}
    if freq_override:
        overrides['publish_freq'] = freq_override

    context, expanded = _expand(overrides)
    nodes = [action for action in expanded if isinstance(action, Node)]
    if expected_freq is None:
        assert not nodes
        return

    assert len(nodes) == 1
    assert perform_substitutions(
        context, normalize_to_list_of_substitutions(nodes[0].node_package)) == 'livox_ros_driver2'
    assert perform_substitutions(
        context, normalize_to_list_of_substitutions(nodes[0].node_executable)
    ) == 'livox_ros_driver2_node'

    merged = {}
    for entry in nodes[0]._Node__parameters:
        if isinstance(entry, dict):
            for k, v in entry.items():
                key = perform_substitutions(context, list(k)) if isinstance(k, tuple) else k
                val = perform_substitutions(context, list(v)) if isinstance(v, tuple) else v
                if isinstance(val, str):
                    val = yaml.safe_load(val)
                merged[key] = val
    assert float(merged['publish_freq']) == pytest.approx(expected_freq)
    assert str(merged['user_config_path']).endswith('mid360_net.json')


def test_driver_xfer_format_and_cli_input_type_stay_synchronized(tmp_path):
    """内置驱动 xfer_format 与前端 input_type/绝对时间戳设置必须严格一致，禁止静默错配。"""
    net_json = tmp_path / 'mid360_net.json'
    net_json.write_text('{}\n', encoding='utf-8')
    pc2_yaml = tmp_path / 'driver_pc2.yaml'
    pc2_yaml.write_text(
        'livox_driver:\n  xfer_format: 0\n  publish_freq: 20.0\n  user_config_file: mid360_net.json\n',
        encoding='utf-8',
    )

    def _driver_params(context, node):
        merged = {}
        for entry in node._Node__parameters:
            if isinstance(entry, dict):
                for k, v in entry.items():
                    key = perform_substitutions(context, list(k)) if isinstance(k, tuple) else k
                    val = perform_substitutions(context, list(v)) if isinstance(v, tuple) else v
                    if isinstance(val, str):
                        val = yaml.safe_load(val)
                    merged[key] = val
        return merged

    # 1) YAML 指定 xfer_format=0 (PointCloud2) -> 前端自动切 pointcloud2 + 绝对 timestamp
    ctx1, exp1 = _expand({'driver': 'true', 'driver_config': str(pc2_yaml)})
    drv1 = [a for a in exp1 if isinstance(a, Node)][0]
    fe1 = _include_args(_active_includes(exp1, ctx1)[0], ctx1)
    assert int(_driver_params(ctx1, drv1)['xfer_format']) == 0
    assert fe1['input_type'] == 'pointcloud2'
    assert fe1['point_time_field'] == 'timestamp'
    assert fe1['point_time_absolute'] == 'true'

    # 2) 默认 YAML (xfer_format=1) 下 CLI 显式传 input_type:=pointcloud2 -> CLI 覆盖驱动与前端一致
    ctx2, exp2 = _expand({'driver': 'true', 'input_type': 'pointcloud2'})
    drv2 = [a for a in exp2 if isinstance(a, Node)][0]
    fe2 = _include_args(_active_includes(exp2, ctx2)[0], ctx2)
    assert int(_driver_params(ctx2, drv2)['xfer_format']) == 0
    assert fe2['input_type'] == 'pointcloud2'
    assert fe2['point_time_field'] == 'timestamp'
    assert fe2['point_time_absolute'] == 'true'

    # 3) 不受 ROS 2 支持的 xfer_format=2 应在启动前明确报错
    bad_yaml = tmp_path / 'driver_bad.yaml'
    bad_yaml.write_text(
        'livox_driver:\n  xfer_format: 2\n  user_config_file: mid360_net.json\n',
        encoding='utf-8',
    )
    with pytest.raises(ValueError):
        _expand({'driver': 'true', 'driver_config': str(bad_yaml)})


@pytest.mark.parametrize('course, filename', [('stones', 'backend.yaml'), ('gap', 'backend_gap.yaml')])
def test_course_uses_matching_backend(course, filename):
    context, expanded = _expand({'course': course, 'driver': 'false'})
    frontend = _include_args(_active_includes(expanded, context)[0], context)
    assert frontend['config'].endswith('/lio.yaml')
    assert frontend['output_resolution'] == ''
    backend = _include_args(_active_includes(expanded, context)[1], context)
    assert backend['config_file'].endswith('/' + filename)
    assert backend['rviz'] == 'true'
    assert backend['prior_map'] == ''
    assert backend['startup_hint'] == ''
    map_ctx, map_exp = _expand({'course': course, 'mode': 'mapping', 'driver': 'false'})
    map_fe = _include_args(_active_includes(map_exp, map_ctx)[0], map_ctx)
    assert map_fe['config'].endswith('/lio_mapping.yaml')
    assert map_fe['output_resolution'] == ''
    with pytest.raises(ValueError, match='course'):
        _expand({'course': 'invalid'})
