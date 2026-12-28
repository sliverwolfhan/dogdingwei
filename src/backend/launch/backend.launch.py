"""启动 dog_w1 六桩定位后端，严格以 YAML 为单一真相源并支持命令行显式覆盖。"""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_bool(value):
    """解析启动参数中的布尔值并拒绝非法文本。"""
    if str(value).lower() not in ('true', 'false', '1', '0', 'yes', 'no', 'on', 'off'):
        raise ValueError(f'Invalid boolean: {value}')
    return str(value).lower() in ('true', '1', 'yes', 'on')


def merge(base, overrides):
    """递归合并配置字典，以覆盖值替换对应叶参数。"""
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge(base[key], value)
        else:
            base[key] = value
    return base


def expand_dotted_keys(mapping):
    """将点分键（如 trajectory.save_directory）展开为嵌套字典。"""
    expanded = {}
    for key, value in mapping.items():
        if isinstance(value, dict):
            value = expand_dotted_keys(value)
        if isinstance(key, str) and '.' in key:
            target = expanded
            parts = key.split('.')
            for part in parts[:-1]:
                existing = target.get(part)
                if not isinstance(existing, dict):
                    existing = {}
                    target[part] = existing
                target = existing
            leaf = parts[-1]
            if isinstance(value, dict) and isinstance(target.get(leaf), dict):
                merge(target[leaf], value)
            else:
                target[leaf] = value
        else:
            if isinstance(value, dict) and isinstance(expanded.get(key), dict):
                merge(expanded[key], value)
            else:
                expanded[key] = value
    return expanded


def load_params(path, ancestors=()):
    """读取单父继承 YAML 配置并检查循环引用。"""
    path = Path(path).resolve()
    if path in ancestors:
        raise ValueError(f'Configuration inheritance cycle: {path}')
    with path.open(encoding='utf-8') as stream:
        params = yaml.safe_load(stream) or {}
    if not isinstance(params, dict):
        raise ValueError(f'Configuration must be a mapping: {path}')
    parent = params.pop('extends', None)
    params = expand_dotted_keys(params)
    if parent:
        params = merge(load_params(path.parent / parent, ancestors=(*ancestors, path)), params)
    return params


def resolve_relative_path(path_str, share_dir, config_file_path):
    """解析相对路径：依次检查工作目录、配置文件所属工程目录、package share 目录。"""
    if not path_str:
        return path_str
    p = Path(path_str)
    if p.is_absolute():
        return str(p)
    if (Path.cwd() / p).exists():
        return str((Path.cwd() / p).resolve())
    cfg_parent = Path(config_file_path).resolve().parent.parent
    if (cfg_parent / p).exists():
        return str((cfg_parent / p).resolve())
    share_path = Path(share_dir) / p
    if share_path.exists():
        return str(share_path.resolve())
    if (Path.cwd() / p).parent.exists():
        return str((Path.cwd() / p).resolve())
    if (cfg_parent / p).parent.exists():
        return str((cfg_parent / p).resolve())
    if share_path.parent.exists():
        return str(share_path.resolve())
    return str((Path.cwd() / p).resolve())


def generate_launch_description():
    """声明后端启动参数并构造节点动作（YAML 默认 < 命令行覆盖）。"""
    share = get_package_share_directory('backend')
    defaults = {
        'config_file': os.path.join(share, 'config', 'backend.yaml'),
        'use_sim_time': 'false',
        'rviz': 'false',
        'mode': 'config',
        'prior_map': '',
        'save_directory': '',
        'map_voxel_resolution': '',
        'startup_hint': '',
        'publish_prior_map': '',
        'stones_enabled': '',
    }

    def setup(context):
        args = {key: LaunchConfiguration(key).perform(context) for key in defaults}
        params = load_params(args['config_file'])

        if args['mode'] not in ('config', 'mapping', 'localization'):
            raise ValueError('mode must be config, mapping or localization')
        if args['mode'] != 'config':
            is_loc = args['mode'] == 'localization'
            params.setdefault('prior_map', {})['enabled'] = is_loc
            if not is_loc:
                traj = params.setdefault('trajectory', {})
                traj.setdefault('save_on_shutdown', True)
                if not traj.get('save_directory'):
                    traj['save_directory'] = 'maps/stones_raw_bundle'
                # 建图模式放宽关键帧间隔并关闭静止定时强制插帧，避免原地积压大量重复关键帧与点云
                kf = traj.setdefault('keyframe', {})
                kf['distance'] = max(float(kf.get('distance', 0.25)), 0.25)
                kf['angle_deg'] = max(float(kf.get('angle_deg', 10.0)), 10.0)
                kf['min_interval'] = max(float(kf.get('min_interval', 0.25)), 0.25)
                kf['max_interval'] = 0.0
                # 建图模式默认关闭起台先验提示与 /dog_w1/stones_odom 控制输出，防止误喂控制器
                params.setdefault('startup_hint', {})['enabled'] = False
                if not args['stones_enabled'].strip():
                    params.setdefault('output', {}).setdefault('stones', {})['enabled'] = False

        if args['map_voxel_resolution'].strip():
            voxel = float(args['map_voxel_resolution'])
            if voxel < 0.0:
                raise ValueError(f'map_voxel_resolution must be non-negative, got {voxel}')
            params.setdefault('trajectory', {})['map_voxel_resolution'] = voxel

        if args['startup_hint'].strip():
            hint_enabled = launch_bool(args['startup_hint'])
            params.setdefault('startup_hint', {})['enabled'] = hint_enabled
            if not hint_enabled:
                # 显式关闭起台先验提示（如未对齐原始地图测试）时，放开全局描述子 + 8 扇区航向检索
                rec = params.setdefault('recovery', {})
                rec['yaw_sweep_count'] = max(int(rec.get('yaw_sweep_count', 8)), 8)
                rec['initial_max_descriptor_distance'] = max(
                    float(rec.get('initial_max_descriptor_distance', 0.80)), 0.80
                )

        if args['stones_enabled'].strip():
            params.setdefault('output', {}).setdefault('stones', {})['enabled'] = launch_bool(
                args['stones_enabled']
            )
        if args['prior_map']:
            params.setdefault('prior_map', {})['directory'] = args['prior_map']
        if args['save_directory']:
            params.setdefault('trajectory', {})['save_directory'] = args['save_directory']

        if 'trajectory' in params and 'save_directory' in params['trajectory']:
            params['trajectory']['save_directory'] = resolve_relative_path(
                params['trajectory']['save_directory'], share, args['config_file']
            )
        if 'prior_map' in params and 'directory' in params['prior_map']:
            params['prior_map']['directory'] = resolve_relative_path(
                params['prior_map']['directory'], share, args['config_file']
            )

        prior = bool(params.get('prior_map', {}).get('enabled', False))
        if prior:
            prior_entry = Path(params['prior_map'].get('directory', ''))
            if not (
                prior_entry.is_dir()
                or (prior_entry.is_file() and prior_entry.suffix == '.pcd')
                or prior_entry.exists()
            ):
                raise ValueError(
                    f'Prior map does not exist: {prior_entry}; '
                    'set prior_map:=src/maps/stones_aligned_bundle (or .pcd) or mode:=mapping'
                )

        publish_prior_arg = str(args.get('publish_prior_map', '')).strip()
        if publish_prior_arg:
            params.setdefault('visualization', {})['publish_prior_map'] = launch_bool(
                publish_prior_arg
            )

        use_rviz = launch_bool(args['rviz'])
        if use_rviz:
            params.setdefault('visualization', {}).update(
                enabled=True,
                publish_prior_map=prior if not publish_prior_arg else launch_bool(publish_prior_arg),
                publish_runtime_map=not prior,
                publish_map_axes=True,
                publish_paths=True,
                publish_debug_registration=True,
            )

        use_sim_time = launch_bool(args['use_sim_time'])
        actions = [
            Node(
                package='backend',
                executable='backend_node',
                name='backend_node',
                output='screen',
                parameters=[params, {'use_sim_time': use_sim_time}],
            )
        ]
        if use_rviz:
            actions.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='backend_rviz',
                    parameters=[{'use_sim_time': use_sim_time}],
                    arguments=['-d', os.path.join(share, 'rviz', 'backend.rviz')],
                    remappings=[
                        (
                            '/backend_node/rviz_map',
                            '/backend_node/prior_map' if prior else '/backend_node/runtime_map',
                        )
                    ],
                )
            )
        return actions

    return LaunchDescription(
        [
            *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
            OpaqueFunction(function=setup),
        ]
    )
