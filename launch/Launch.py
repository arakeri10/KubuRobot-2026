from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    channel_type =  LaunchConfiguration('channel_type', default='serial')
    serial_port = LaunchConfiguration('serial_port', default='/dev/Lidar')
    serial_baudrate = LaunchConfiguration('serial_baudrate', default='256000')
    frame_id = LaunchConfiguration('frame_id', default='laser')
    inverted = LaunchConfiguration('inverted', default='false')
    angle_compensate = LaunchConfiguration('angle_compensate', default='true')
    scan_mode = LaunchConfiguration('scan_mode', default='Standard')
    starting = LaunchConfiguration('Starting', default="-1")

    channel_type_arg = DeclareLaunchArgument(
            'channel_type',
            default_value=channel_type,
            description='Specifying channel type of lidar')

    serial_port_arg = DeclareLaunchArgument(
            'serial_port',
            default_value=serial_port,
            description='Specifying usb port to connected lidar')

    serial_baudrate_arg = DeclareLaunchArgument(
            'serial_baudrate',
            default_value=serial_baudrate,
            description='Specifying usb port baudrate to connected lidar')

    frame_id_arg = DeclareLaunchArgument(
            'frame_id',
            default_value=frame_id,
            description='Specifying frame_id of lidar')

    inverted_arg = DeclareLaunchArgument(
            'inverted',
            default_value=inverted,
            description='Specifying whether or not to invert scan data')

    angle_compensate_arg = DeclareLaunchArgument(
            'angle_compensate',
            default_value=angle_compensate,
            description='Specifying whether or not to enable angle_compensate of scan data')
    scan_mode_arg = DeclareLaunchArgument(
            'scan_mode',
            default_value=scan_mode,
            description='Specifying scan mode of lidar')
    starting_arg = DeclareLaunchArgument(
            'Starting',
            default_value='0',
            description='Specifying the starting mode of the robot')

    lidar_lib = Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[{'channel_type':channel_type,
                         'serial_port': serial_port,
                         'serial_baudrate': serial_baudrate,
                         'frame_id': frame_id,
                         'inverted': inverted,
                         'angle_compensate': angle_compensate,
                         'scan_mode': scan_mode}],
            output='screen')

    lidar = Node(
            package='lidar',
            executable='lidar',
            name='lidar',
            ros_arguments=['--log-level', 'info']
    )

    ihm = Node(
        package='ihm',
        executable='ihm',
        name='ihm',
        parameters=[{
            "Starting": starting,
        }]
    )

    cmd_txt = Node(
        package='cmd_txt',
        executable='cmd_txt',
        name='cmd_txt',
        parameters=[{
            "Starting": starting,
        }]
    )

    communication = Node(
            package='communication',
            executable='communication',
            name='communication'
    )
    timer = Node(
            package='timer',
            executable='timer',
            name='timer'
    )

    dynamixel = Node(
            package='dynamixel_sdk_examples',
            executable='read_write_node',
            name='dynamixel_sdk_examples'
    )

    predict_path = Node(
            package='predict_path',
            executable='predict_path',
            name='predict_path',
        )





    return LaunchDescription([
        # Lidar Args
        channel_type_arg,
        serial_port_arg,
        serial_baudrate_arg,
        frame_id_arg,
        inverted_arg,
        angle_compensate_arg,
        scan_mode_arg,

        lidar_lib,
        lidar,

        # Main Nodes
        ihm,
        communication,
        starting_arg,
        timer,
        dynamixel,

        RegisterEventHandler(
            OnProcessStart(
                target_action=ihm,
                on_start=[cmd_txt]
            )
        ),

        # Sub Nodes
        # predict_path,
    ])