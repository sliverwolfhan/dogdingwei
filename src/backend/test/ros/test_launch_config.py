"""验证 dogdingwei 后端启动配置继承、YAML 单一真相源及建图/定位模式切换。"""

import importlib.util
from pathlib import Path

import pytest

_spec = importlib.util.spec_from_file_location(
    'backend_launch', Path(__file__).resolve().parents[2] / 'launch/backend.launch.py')
backend_launch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(backend_launch)


@pytest.mark.parametrize('text, expected',
                         [('true', True), ('OFF', False), ('1', True), ('0', False)])
def test_boolean_values(text, expected):
    """核对启动布尔值的受支持文本形式。"""
    assert backend_launch.launch_bool(text) is expected


def test_invalid_boolean_is_not_silently_true():
    """未知布尔文本应显式报错。"""
    with pytest.raises(ValueError):
        backend_launch.launch_bool('maybe')


def test_relative_inheritance_merges_leaves_without_losing_siblings(tmp_path):
    """相对父配置按叶项合并，子项覆盖后保留父配置的其他字段。"""
    (tmp_path / 'base.yaml').write_text('graph: {lag: 30, noise: 0.1}\n', encoding='utf-8')
    (tmp_path / 'child.yaml').write_text('extends: base.yaml\ngraph: {lag: 10}\n', encoding='utf-8')
    result = backend_launch.load_params(tmp_path / 'child.yaml')
    assert result == {'graph': {'lag': 10, 'noise': .1}}


def test_cycle_and_nonmapping_are_rejected(tmp_path):
    """拒绝循环继承和根节点类型无效的 YAML。"""
    (tmp_path / 'a.yaml').write_text('extends: b.yaml\n', encoding='utf-8')
    (tmp_path / 'b.yaml').write_text('extends: a.yaml\n', encoding='utf-8')
    with pytest.raises(ValueError):
        backend_launch.load_params(tmp_path / 'a.yaml')
    (tmp_path / 'list.yaml').write_text('[1, 2, 3]\n', encoding='utf-8')
    with pytest.raises(ValueError):
        backend_launch.load_params(tmp_path / 'list.yaml')


def launch_actions(config, **overrides):
    """解析声明与覆盖参数，执行生产启动入口并返回生成的动作。"""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    context = LaunchContext()
    context.launch_configurations.update({'config_file': str(config), **overrides})
    description = backend_launch.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    setup = next(action for action in description.entities if isinstance(action, OpaqueFunction))
    return context, setup.execute(context)


@pytest.mark.parametrize('overrides', [
    {'mode': 'unknown'}, {'mode': 'localization', 'prior_map': 'missing'},
    {'mode': 'mapping', 'rviz': 'perhaps'},
])
def test_invalid_launch_mode_map_or_switch_fails_before_process_creation(tmp_path, overrides):
    """非法模式、地图路径或开关应在创建进程前失败。"""
    config = tmp_path / 'configuration.yaml'
    config.write_text('{}\n', encoding='utf-8')
    overrides = dict(overrides)
    if 'prior_map' in overrides:
        overrides['prior_map'] = str(tmp_path / 'missing_map')
    with pytest.raises(ValueError):
        launch_actions(config, **overrides)


def test_localization_visualization_selects_backend_and_rviz_actions(tmp_path):
    """先验定位启用可视化时生成后端与 RViz 两个节点动作。"""
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    from launch_ros.actions import Node

    config = tmp_path / 'configuration.yaml'
    config.write_text('{}\n', encoding='utf-8')
    context, actions = launch_actions(
        config, mode='localization', prior_map=str(tmp_path), rviz='true')
    assert len(actions) == 2
    assert all(isinstance(action, Node) for action in actions)
    executables = [perform_substitutions(context, normalize_to_list_of_substitutions(
        action.node_executable)) for action in actions]
    assert executables == ['backend_node', 'rviz2']


def test_dogdingwei_yaml_is_single_source_of_truth_and_mapping_disables_stones_output(tmp_path):
    """定位模式完整保留 backend.yaml 真相源参数；建图模式自动禁用先验提示与控制输出。"""
    from launch_ros.utilities import evaluate_parameters

    repo_cfg = Path(__file__).resolve().parents[3] / 'config/backend.yaml'
    assert repo_cfg.exists()

    loc_ctx, loc_actions = launch_actions(
        repo_cfg, mode='localization', prior_map=str(tmp_path), use_sim_time='false', rviz='false')
    loc_eval = evaluate_parameters(loc_ctx, loc_actions[0]._Node__parameters)
    assert loc_eval[0]['common.body.rotation.roll_deg'] == pytest.approx(180.0)
    assert loc_eval[0]['common.body.offset.x'] == pytest.approx(-0.011)
    assert loc_eval[0]['common.body.offset.y'] == pytest.approx(0.02329)
    assert loc_eval[0]['common.body.offset.z'] == pytest.approx(-0.04412)
    assert loc_eval[0]['startup_hint.enabled'] is False
    assert loc_eval[0]['recovery.yaw_sweep_count'] >= 8
    assert loc_eval[0]['recovery.initial_max_descriptor_distance'] >= 0.80
    assert loc_eval[0]['startup_hint.allow_yaw_sweep_fallback'] is False
    assert loc_eval[0]['startup_hint.use_z'] is False
    assert loc_eval[0]['startup_hint.max_yaw_error_deg'] == pytest.approx(35.0)
    assert loc_eval[0]['startup_hint.z_offsets'] == pytest.approx([0.0, -0.15, 0.15, 0.25])
    assert loc_eval[0]['common.scan_context.lidar_height'] == pytest.approx(2.0)
    assert loc_eval[0]['prior_map.bundle.sensor_heights'] == pytest.approx([0.45, 0.70, 0.95])
    assert loc_eval[0]['common.scan_context.lidar_height'] >= (
        max(loc_eval[0]['prior_map.bundle.sensor_heights']) + 1.0)
    assert loc_eval[0]['innovation.conflicts_before_suspect'] == 3
    assert loc_eval[0]['recovery.automatic_when_suspect'] is False
    assert loc_eval[0]['recovery.automatic_when_lost'] is False
    assert loc_eval[0]['output.stones.enabled'] is True
    assert loc_eval[0]['output.stones.odom_topic'] == '/dog_w1/stones_odom'
    assert loc_eval[0]['output.stones.max_rate_hz'] == pytest.approx(200.0)
    assert loc_eval[0]['output.stones.watchdog.max_stamp_age_sec'] == pytest.approx(0.015)
    assert loc_eval[0]['output.stones.watchdog.max_stamp_future_sec'] == pytest.approx(0.002)
    gap_ctx, gap_actions = launch_actions(
        repo_cfg.with_name('backend_gap.yaml'), mode='localization', prior_map=str(tmp_path),
        use_sim_time='false', rviz='false')
    gap = evaluate_parameters(gap_ctx, gap_actions[0]._Node__parameters)[0]
    assert gap['output.stones.odom_topic'] == '/dog_w1/gap_odom'
    assert gap['output.stones.frame_id'] == 'gap_start'
    assert gap['output.stones.reset_service'] == '/dog_w1/gap_reset'
    assert gap['output.stones.diagnostics_topic'] == '/dog_w1/gap_diagnostics'
    assert gap['output.stones.max_rate_hz'] == pytest.approx(200.0)
    assert gap['startup_hint.z'] == pytest.approx(0.606)
    assert loc_eval[0]['output.stones.watchdog.lidar_timeout_sec'] == pytest.approx(0.35)
    assert loc_eval[0]['output.stones.watchdog.prior_registration_timeout_sec'] == pytest.approx(1.2)
    assert loc_eval[0]['output.stones.watchdog.max_step_translation_m'] == pytest.approx(0.06)
    assert loc_eval[0]['output.stones.watchdog.max_step_rotation_deg'] == pytest.approx(5.0)

    map_ctx, map_actions = launch_actions(
        repo_cfg, mode='mapping', use_sim_time='true', rviz='false')
    map_eval = evaluate_parameters(map_ctx, map_actions[0]._Node__parameters)
    assert map_eval[0]['prior_map.enabled'] is False
    assert map_eval[0]['startup_hint.enabled'] is False
    assert map_eval[0]['output.stones.enabled'] is False
    assert map_eval[0]['trajectory.map_voxel_resolution'] == pytest.approx(0.03)
    assert map_eval[0]['trajectory.keyframe.distance'] >= 0.25
    assert map_eval[0]['trajectory.keyframe.max_interval'] == pytest.approx(0.0)
    assert map_eval[1]['use_sim_time'] is True
    expected_raw = (Path(__file__).resolve().parents[3] / 'maps/stones_raw_bundle').resolve()
    assert Path(map_eval[0]['trajectory.save_directory']).resolve() == expected_raw

    map_override_ctx, map_override_actions = launch_actions(
        repo_cfg, mode='mapping', map_voxel_resolution='0.20')
    map_override_eval = evaluate_parameters(
        map_override_ctx, map_override_actions[0]._Node__parameters)
    assert map_override_eval[0]['trajectory.map_voxel_resolution'] == pytest.approx(0.20)

    no_hint_ctx, no_hint_actions = launch_actions(
        repo_cfg, mode='localization', prior_map=str(tmp_path), startup_hint='false')
    no_hint_eval = evaluate_parameters(no_hint_ctx, no_hint_actions[0]._Node__parameters)
    assert no_hint_eval[0]['startup_hint.enabled'] is False
    assert no_hint_eval[0]['recovery.yaw_sweep_count'] >= 8
    assert no_hint_eval[0]['recovery.initial_max_descriptor_distance'] >= 0.80


def test_evaluate_stones_odom_gates_diagnostics_and_handles_all_nan_samples(tmp_path):
    """评估脚本必须拦下故障锁存/中途重定位、不因全 NaN 崩溃、用单调时钟算间隔，且正确处理仅位置参考 CSV。"""
    import math

    eval_path = Path(__file__).resolve().parents[4] / 'scripts/evaluate_stones_odom.py'
    spec = importlib.util.spec_from_file_location('evaluate_stones_odom', eval_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    base = {
        'frame_id': 'stones_start', 'child_frame_id': 'base',
        'x': 0.0, 'y': 0.0, 'z': 0.45,
        'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0,
        'vx': 0.0, 'vy': 0.0, 'vz': 0.0, 'wx': 0.0, 'wy': 0.0, 'wz': 0.0,
    }
    # 1) 健康里程计 + 含故障锁存/多次重定位的诊断 -> overall_pass 必须为 False
    #    同时模拟 ROS 时钟前跳但单调时钟间隔严格 5 ms（200 Hz），验证频率与间隔走单调时钟
    samples = []
    for i in range(10):
        t_ros = 1_000_000_000 + i * 5_000_000 + (500_000_000 if i >= 5 else 0)
        samples.append({
            **base,
            'stamp_ns': t_ros - 5_000_000,
            'recv_ns': t_ros,
            'recv_mono_ns': 2_000_000_000 + i * 5_000_000,
        })
    diag_fault = [{'fault_latched': True, 'relocalization_events': 3, 'backend_status': 'NORMAL'}]
    res_fault = mod.evaluate_samples(
        samples, diag_fault, stationary=False, ref_csv=None, max_sync_dt_sec=0.02,
        field_axis_error_deg=None, max_step_pos_m=0.06, max_step_yaw_deg=5.0,
        lidar_rate_hz=10.0, source_desc='unit_test',
    )
    assert res_fault['checks']['target_no_midcourse_fault_or_reloc'] is False
    assert res_fault['overall_pass'] is False
    assert res_fault['timing']['recv_gap_ms']['max'] == pytest.approx(5.0, abs=1e-6)
    assert res_fault['timing']['output_hz'] == pytest.approx(200.0, abs=1e-3)

    # 2) 全 NaN 样本（含 --reference）不得抛异常崩溃，且有限值/四元数/总判定均为 False
    pos_only_csv = tmp_path / 'ref_pos_only.csv'
    pos_only_csv.write_text('x,y,z\n0.0,0.0,0.32\n', encoding='utf-8')
    nan = float('nan')
    nan_samples = [
        {**base, 'x': nan, 'stamp_ns': 1_000_000_000 + i * 5_000_000,
         'recv_ns': 1_005_000_000 + i * 5_000_000, 'recv_mono_ns': 2_000_000_000 + i * 5_000_000}
        for i in range(5)
    ]
    res_nan = mod.evaluate_samples(
        nan_samples, [], stationary=True, ref_csv=pos_only_csv, max_sync_dt_sec=0.02,
        field_axis_error_deg=None, max_step_pos_m=0.06, max_step_yaw_deg=5.0,
        lidar_rate_hz=10.0, source_desc='unit_test_nan',
    )
    assert res_nan['checks']['hard_finite_values'] is False
    assert res_nan['checks']['hard_quat_norm_lt_0_05'] is False
    assert res_nan['checks']['target_ref_pos_p95_le_0_005m'] is False
    assert res_nan['overall_pass'] is False
    assert 'FAIL' in mod.render_markdown_report(res_nan)

    # 3) 仅含位置或姿态列留空的静态参考 CSV 在 12° 趴地倾角下不得伪造 0° 真值误报或崩溃
    blank_att_csv = tmp_path / 'ref_blank_att.csv'
    blank_att_csv.write_text('x,y,z,roll_deg,pitch_deg,yaw_deg\n0.0,0.0,0.32,,,\n', encoding='utf-8')
    pitched_samples = [
        {**base, 'z': 0.32, 'qy': math.sin(math.radians(6.0)), 'qw': math.cos(math.radians(6.0)),
         'stamp_ns': 1_000_000_000 + i * 5_000_000,
         'recv_ns': 1_005_000_000 + i * 5_000_000, 'recv_mono_ns': 2_000_000_000 + i * 5_000_000}
        for i in range(6)
    ]
    for csv_file in (pos_only_csv, blank_att_csv):
        res_pos = mod.evaluate_samples(
            pitched_samples, [], stationary=False, ref_csv=csv_file, max_sync_dt_sec=0.02,
            field_axis_error_deg=None, max_step_pos_m=0.06, max_step_yaw_deg=5.0,
            lidar_rate_hz=10.0, source_desc='unit_test_pos_only',
        )
        assert res_pos['checks']['target_ref_pos_p95_le_0_005m'] is True
        assert 'target_ref_att_p95_le_0_3_deg' not in res_pos['checks']
        assert res_pos['reference']['att_abs_err_deg'] is None
        assert res_pos['overall_pass'] is True
        assert '未提供姿态参考真值' in mod.render_markdown_report(res_pos)


    # 沟壑必须拒绝六桩坐标、无效起点、过期或超前样本，且不能用部分参考覆盖冒充全程。
    opts = dict(stationary=False, ref_csv=None, max_sync_dt_sec=0.002, field_axis_error_deg=None,
                max_step_pos_m=0.06, max_step_yaw_deg=5.0, lidar_rate_hz=20.0, source_desc='gap',
                course='gap', require_start_box=True)
    gap = [{**s, 'frame_id': 'gap_start', 'z': 0.606} for s in samples]
    assert mod.evaluate_samples(gap, [], **opts)['overall_pass']
    for change in [{'frame_id': 'stones_start'}, {'x': 0.081},
                   {'stamp_ns': gap[0]['recv_ns'] - 20_000_001},
                   {'stamp_ns': gap[0]['recv_ns'] + 2_000_001}]:
        bad = [{**gap[0], **change}, *gap[1:]]
        assert not mod.evaluate_samples(bad, [], **opts)['overall_pass']
    partial = tmp_path / 'partial.csv'
    partial.write_text('t_sec,x,y,z\n0.995,0,0,0.606\n', encoding='utf-8')
    opts['ref_csv'] = partial
    assert not mod.evaluate_samples(gap, [], **opts)['checks']['target_reference_coverage']
