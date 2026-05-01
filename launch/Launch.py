from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    channel_type =  LaunchConfiguration('channel_type', default='serial')
    serial_port = LaunchConfiguration('serial_port', default='/dev/Lidar')
    serial_baudrate = LaunchConfiguration('serial_baudrate', default='256000')
    frame_id = LaunchConfiguration('frame_id', default='laser')
    inverted = LaunchConfiguration('inverted', default='false')
    angle_compensate = LaunchConfiguration('angle_compensate', default='true')
    scan_mode = LaunchConfiguration('scan_mode', default='Standard')
    starting = LaunchConfiguration('Starting', default=-1)

    return LaunchDescription([
        DeclareLaunchArgument(
            'channel_type',
            default_value=channel_type,
            description='Specifying channel type of lidar'),
        
        DeclareLaunchArgument(
            'serial_port',
            default_value=serial_port,
            description='Specifying usb port to connected lidar'),

        DeclareLaunchArgument(
            'serial_baudrate',
            default_value=serial_baudrate,
            description='Specifying usb port baudrate to connected lidar'),
        
        DeclareLaunchArgument(
            'frame_id',
            default_value=frame_id,
            description='Specifying frame_id of lidar'),

        DeclareLaunchArgument(
            'inverted',
            default_value=inverted,
            description='Specifying whether or not to invert scan data'),

        DeclareLaunchArgument(
            'angle_compensate',
            default_value=angle_compensate,
            description='Specifying whether or not to enable angle_compensate of scan data'),
        DeclareLaunchArgument(
            'scan_mode',
            default_value=scan_mode,
            description='Specifying scan mode of lidar'),
        DeclareLaunchArgument(
            'Starting',
            default_value='0',
            description='Specifying the starting mode of the robot'),


        Node(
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
            output='screen'),

        Node(
            package='ihm',
            executable='ihm',
            name='ihm',
            parameters=[{
                "Starting": starting,
            }]
        ),
        Node(
            package='communication',
            executable='communication',
            name='communication'
        ),
        Node(
            package='timer',
            executable='timer',
            name='timer'
        ),
        Node(
            package='cmd_txt',
            executable='cmd_txt',
            name='cmd_txt',
            parameters=[{
                "Starting": starting,
            }]
        ),
        Node(
            package='dynamixel_sdk_examples',
            executable='read_write_node',
            name='dynamixel_sdk_examples'
        ),
         Node(
             package='lidar',
             executable='lidar',
             name='lidar'
         ),
        Node(
            package='predict_path',
            executable='predict_path',
            name='predict_path',
            output='screen',
            arguments=['--ros-args', '--log-level', 'predict_path:=debug'],
        ),
    ])