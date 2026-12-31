"""dog_w1 梅花桩与沟壑雷达定位统一启动入口（驱动 + ZLIO 前端 + 原生看门狗后端）。

遵循参数优先级：独立 YAML 配置 < 命令行显式覆盖。
常用命令：
  1) 定位模式（同机内置驱动）：
     ros2 launch bringup dogdingwei.launch.py mode:=localization driver:=true \\
       prior_map:=src/maps/stones_aligned_bundle
  2) 建图模式（保存完整关键帧地图包）：
     ros2 launch bringup dogdingwei.launch.py mode:=mapping driver:=true
  3) 外接已有驱动或离线回放 rosbag：
     ros2 launch bringup dogdingwei.launch.py mode:=localization driver:=false use_sim_time:=true
  4) 切换 10 Hz 雷达对比测试：
     ros2 launch bringup dogdingwei.launch.py mode:=localization driver:=true publish_freq:=10.0
"""

from pathlib import Path
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _parse_bool(value):
    text = str(value).strip().lower()
    if text not in ('true', 'false', '1', '0', 'yes', 'no', 'on', 'off'):
        raise ValueError(f'Invalid boolean argument: {value}')
    return text in ('true', '1', 'yes', 'on')


def _load_driver_config(
    driver_config_path, mid360_override, publish_freq_override, input_type_override=''
):
    cfg_path = Path(driver_config_path).resolve()
    with cfg_path.open(encoding='utf-8') as fin:
        raw = yaml.safe_load(fin) or {}
    driver_cfg = raw.get('livox_driver', raw)
    if not isinstance(driver_cfg, dict):
        raise ValueError(f'Invalid livox driver config mapping: {cfg_path}')

    if input_type_override:
        if input_type_override == 'livox':
            xfer_format = 1
        elif input_type_override == 'pointcloud2':
            xfer_format = 0
        else:
            raise ValueError(f'input_type must be livox or pointcloud2, got {input_type_override}')
    else:
        xfer_format = int(driver_cfg.get('xfer_format', 1))
        if xfer_format not in (0, 1):
            raise ValueError(
                f'Unsupported livox_driver.xfer_format={xfer_format} for ROS 2; '
                'must be 1 (CustomMsg) or 0 (PointCloud2)'
            )
    multi_topic = int(driver_cfg.get('multi_topic', 0))
    data_src = int(driver_cfg.get('data_src', 0))
    publish_freq = float(
        publish_freq_override if publish_freq_override else driver_cfg.get('publish_freq', 20.0)
    )
    if publish_freq <= 0.0:
        raise ValueError(f'publish_freq must be positive, got {publish_freq}')
    output_data_type = int(driver_cfg.get('output_data_type', 0))
    frame_id = str(driver_cfg.get('frame_id', 'livox_frame'))

    user_cfg_entry = mid360_override if mid360_override else str(
        driver_cfg.get('user_config_file', 'mid360_net.json')
    )
    user_cfg_path = Path(user_cfg_entry)
    if not user_cfg_path.is_absolute():
        user_cfg_path = (cfg_path.parent / user_cfg_path).resolve()
    if not user_cfg_path.exists():
        raise ValueError(f'Mid-360 network config JSON not found: {user_cfg_path}')

    return [
        {'xfer_format': xfer_format},
        {'multi_topic': multi_topic},
        {'data_src': data_src},
        {'publish_freq': publish_freq},
        {'output_data_type': output_data_type},
        {'frame_id': frame_id},
        {'lvx_file_path': 'livox_unused.lvx'},
        {'user_config_path': str(user_cfg_path)},
        {'cmdline_input_bd_code': 'livox0000000001'},
    ], xfer_format, publish_freq, str(user_cfg_path)


def _launch_setup(context, *args, **kwargs):
    bringup_share = FindPackageShare('bringup')
    frontend_share = FindPackageShare('frontend')
    backend_share = FindPackageShare('backend')

    def get_arg(name, default=''):
        val = context.launch_configurations.get(name, '').strip()
        return val if val else default

    course = get_arg('course', 'stones')
    if course not in ('stones', 'gap'):
        raise ValueError('course must be stones or gap')
    mode = get_arg('mode', 'localization')
    if mode not in ('config', 'mapping', 'localization'):
        raise ValueError('mode must be config, mapping, or localization')

    use_driver = _parse_bool(get_arg('driver', 'true'))
    use_sim_time = _parse_bool(get_arg('use_sim_time', 'false'))
    use_rviz = _parse_bool(get_arg('rviz', 'false'))

    frontend_file = 'lio_stones.yaml' if mode == 'localization' and course == 'stones' else 'lio.yaml'
    frontend_config = get_arg(
        'frontend_config',
        PathJoinSubstitution([frontend_share, 'config', frontend_file]).perform(context),
    )
    # 仅精细定位提高六桩侧壁分辨率，建图沿用原始采样参数。
    backend_file = f'backend_{course}.yaml' if mode == 'localization' or course == 'gap' else 'backend.yaml'
    backend_config = get_arg(
        'backend_config',
        PathJoinSubstitution([backend_share, 'config', backend_file]).perform(context),
    )
    driver_config = get_arg(
        'driver_config',
        PathJoinSubstitution([bringup_share, 'config', 'livox_driver.yaml']).perform(context),
    )
    mid360_config = get_arg('mid360_config', '')
    # 六桩定位 25 Hz，连续丢失六帧时理论有效扫描间隔 280 ms。自定义驱动配置仍优先。
    stones_default = course == 'stones' and mode == 'localization' and not get_arg('driver_config')
    publish_freq_arg = get_arg('publish_freq', '25.0' if stones_default else '')

    input_type_arg = get_arg('input_type', '')
    lidar_topic = get_arg('lidar_topic', '/livox/lidar')
    imu_topic = get_arg('imu_topic', '/livox/imu')
    imu_scale = get_arg('imu_acceleration_scale', '9.81')
    point_time_field_arg = get_arg('point_time_field', '')
    point_time_scale = get_arg('point_time_scale', '1e-9')
    point_time_absolute_arg = get_arg('point_time_absolute', '')
    maximum_imu_interval = get_arg('maximum_imu_interval', '0.1')
    resolution = '0.022' if mode == 'localization' and course == 'stones' else '0.04'
    output_resolution = get_arg('output_resolution', '0.15' if mode == 'mapping' else resolution)
    lidar_reliable_qos = get_arg('lidar_reliable_qos', 'false')
    wait_for_start = get_arg('wait_for_start', 'false')
    reset_mode = get_arg('reset_mode', 'warm')
    coordinated_reset = get_arg('coordinated_reset', 'true')
    prior_map = get_arg('prior_map', '')
    save_directory = get_arg('save_directory', '')
    map_voxel_resolution = get_arg('map_voxel_resolution', '')
    startup_hint = get_arg('startup_hint', '')
    publish_prior_map = get_arg('publish_prior_map', '')
    stones_enabled = get_arg('stones_enabled', '')

    actions = []
    if use_driver and use_rviz:
        actions.append(
            LogInfo(
                msg='[WARN] [dogdingwei]: Running RViz on the onboard control PC alongside Mid-360 '
                'driver may increase CPU jitter; prefer remote RViz during live stones runs.'
            )
        )

    # 1. 可选内置 Livox Mid-360 驱动（与前端 input_type / 点时间格式保持严格一致）
    if use_driver:
        driver_params, eff_xfer, eff_freq, eff_json = _load_driver_config(
            driver_config, mid360_config, publish_freq_arg, input_type_arg
        )
        input_type = 'livox' if eff_xfer == 1 else 'pointcloud2'
        # livox_ros_driver2 在 xfer_format=0 (PointCloud2) 时输出绝对纳秒字段 "timestamp"
        point_time_field = point_time_field_arg or (
            'timestamp' if eff_xfer == 0 else 'offset_time'
        )
        point_time_absolute = point_time_absolute_arg or ('true' if eff_xfer == 0 else 'false')
        actions.append(
            LogInfo(
                msg=f'[dogdingwei]: Starting livox_ros_driver2 (xfer_format={eff_xfer}, '
                f'input_type={input_type}, publish_freq={eff_freq:.1f} Hz, net_config={eff_json})'
            )
        )
        actions.append(
            Node(
                package='livox_ros_driver2',
                executable='livox_ros_driver2_node',
                name='livox_lidar_publisher',
                output='screen',
                parameters=driver_params,
            )
        )
    else:
        input_type = input_type_arg or 'livox'
        if input_type not in ('livox', 'pointcloud2'):
            raise ValueError(f'input_type must be livox or pointcloud2, got {input_type}')
        point_time_field = point_time_field_arg or 'offset_time'
        point_time_absolute = point_time_absolute_arg or 'false'

    # 2. ZLIO 前端（含 3D CropBox 与 0.04 m 近距输出体素）
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([frontend_share, 'launch', 'lio.launch.py'])
            ),
            launch_arguments={
                'config': frontend_config,
                'input_type': input_type,
                'lidar_topic': lidar_topic,
                'imu_topic': imu_topic,
                'imu_acceleration_scale': imu_scale,
                'use_sim_time': 'true' if use_sim_time else 'false',
                'wait_for_start': wait_for_start,
                'reset_mode': reset_mode,
                'coordinated_reset': coordinated_reset,
                'point_time_field': point_time_field,
                'point_time_scale': point_time_scale,
                'point_time_absolute': point_time_absolute,
                'body_frame': 'imu',
                'world_frame': 'odom',
                'maximum_buffered_points': '5000000',
                'maximum_imu_interval': maximum_imu_interval,
                'output_resolution': output_resolution,
                'lidar_reliable_qos': lidar_reliable_qos,
            }.items(),
        )
    )

    # 3. 定位后端（原生 /dog_w1/stones_odom + 看门狗 + 诊断 + 复位服务）
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([backend_share, 'launch', 'backend.launch.py'])
            ),
            launch_arguments={
                'config_file': backend_config,
                'use_sim_time': 'true' if use_sim_time else 'false',
                'mode': mode,
                'prior_map': prior_map,
                'save_directory': save_directory,
                'map_voxel_resolution': map_voxel_resolution,
                'startup_hint': startup_hint,
                'publish_prior_map': publish_prior_map,
                'stones_enabled': stones_enabled,
                'rviz': 'true' if use_rviz else 'false',
            }.items(),
        )
    )

    return actions


def generate_launch_description():
    """声明 dogdingwei 统一启动参数。"""
    defaults = {
        'course': 'stones',
        'mode': 'localization',
        'driver': 'true',
        'publish_freq': '',
        'driver_config': '',
        'mid360_config': '',
        'frontend_config': '',
        'backend_config': '',
        'prior_map': '',
        'save_directory': '',
        'map_voxel_resolution': '',
        'startup_hint': '',
        'publish_prior_map': '',
        'stones_enabled': '',
        'input_type': '',
        'lidar_topic': '/livox/lidar',
        'imu_topic': '/livox/imu',
        'imu_acceleration_scale': '9.81',
        'point_time_field': '',
        'point_time_scale': '1e-9',
        'point_time_absolute': '',
        'maximum_imu_interval': '0.1',
        'output_resolution': '',
        'lidar_reliable_qos': 'false',
        'wait_for_start': 'false',
        'reset_mode': 'warm',
        'coordinated_reset': 'true',
        'use_sim_time': 'false',
        'rviz': 'false',
    }
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
            OpaqueFunction(function=_launch_setup),
        ]
    )
