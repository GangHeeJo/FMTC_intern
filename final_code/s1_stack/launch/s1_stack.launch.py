import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

MODES = ('time_trial', 'mission')


def mode_nodes(context):
    """(교재판 추가) mode:=time_trial | mission 에 맞는 설정 파일 config/mode_<mode>.yaml을 고르고,
    경기 운영 노드(mission_manager, park_mission)를 켠다. 설정 파일은 각 노드에 '마지막으로' 줘서
    앞의 파일(s1_stack.yaml, auto_params) 값 중 이 파일에 적힌 것만 덮어쓴다."""
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in MODES:
        raise RuntimeError(f"mode:={mode} ? time_trial 또는 mission 중 하나")
    share = get_package_share_directory('s1_stack')
    params = os.path.join(share, 'config', 's1_stack.yaml')
    mode_file = os.path.join(share, 'config', f'mode_{mode}.yaml')
    auto_params = LaunchConfiguration('auto_params').perform(context)
    return [
        Node(package='s1_stack', executable='serial_sender', name='serial_sender', output='screen',
             parameters=[params, mode_file]),
        Node(package='s1_stack', executable='decision_auto', name='decision_auto', output='screen',
             parameters=[auto_params, mode_file]),
        Node(package='s1_stack', executable='mission_manager', name='mission_manager', output='screen',
             parameters=[mode_file]),
        Node(package='s1_stack', executable='park_mission', name='park_mission', output='screen',
             parameters=[mode_file]),
    ]


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('s1_stack'),
        'config',
        's1_stack.yaml'
    ])

    # decision_auto 전용 파라미터 파일 (2026-10-21 수정).
    # 이전 버전은 decision_auto를 파라미터 없이 켰기 때문에 stop_line_mode=false(기본값)로 동작했고,
    # front_1019.yaml의 decision_auto 설정(stop_line_mode: true 등)을 쓰려면 이 노드를 따로 다시 띄워야 했음.
    # 기본값은 현행 설정 front_1019.yaml. 다른 파일을 쓰려면:
    #   ros2 launch s1_stack s1_stack.launch.py auto_params:=<yaml 파일 경로>
    # 파라미터 파일 안의 'decision_auto:' 항목만 이 노드에 적용되고, 다른 노드 항목은 무시됨.
    auto_params_arg = DeclareLaunchArgument(
        'auto_params',
        default_value=PathJoinSubstitution([
            FindPackageShare('s1_stack'),
            'config',
            'front_1019.yaml'
        ]),
        description='decision_auto에 줄 파라미터 파일 (기본: front_1019.yaml)'
    )

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='mission',
        description='경기 종류: time_trial(시간 측정) | mission(장애물·횡단보도 / 주차, key_control로 선택)')

    return LaunchDescription([
        auto_params_arg,
        mode_arg,
        OpaqueFunction(function=mode_nodes),   # serial_sender, decision_auto, mission_manager, park_mission
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='s1_stack',
            executable='joy_to_twist',
            name='joy_to_twist',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='s1_stack',
            executable='cmd_mux',
            name='cmd_mux',
            output='screen',
            parameters=[params],
        ),
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[params],
        ),
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_cam_lane',
            namespace='cam_lane',
            output='screen',
            parameters=[{
                'video_device': '/dev/cam_lane',
                # 640x480은 DDS 전달 중 프레임이 많이 빠짐. lane_trace가 640x480으로 늘려서 처리함
                'image_width': 320,
                'image_height': 240,
                'framerate': 30.0,
                'pixel_format': 'mjpeg2rgb',
            }],
        ),
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_cam_front',
            namespace='cam_front',
            output='screen',
            parameters=[{
                'video_device': '/dev/cam_front',
                'image_width': 640,
                'image_height': 480,
                'framerate': 30.0,
                'pixel_format': 'mjpeg2rgb',
            }],
        ),
    ])
