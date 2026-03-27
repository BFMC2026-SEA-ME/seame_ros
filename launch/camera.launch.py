from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# 카메라 노드 실행을 위한 런치 파일


def generate_launch_description():
    camera_name = LaunchConfiguration('camera_name')
    serial_no   = LaunchConfiguration('serial_no')

    return LaunchDescription([
        DeclareLaunchArgument('camera_name', default_value='d455f'),
        DeclareLaunchArgument('serial_no', default_value=''),

        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='d455f',
            namespace=camera_name,
            output='screen',
            parameters=[{
                'serial_no': serial_no,

                'enable_color': True,
                'enable_depth': True,
                'enable_infra1': False,
                'enable_infra2': False,
                'enable_gyro': True,
                'enable_accel': True,

                # 모든 센서 스트림을 best effort 성향으로
                # => wrapper에서는 SENSOR_DATA 사용
                'color_qos': 'SENSOR_DATA',
                'depth_qos': 'SENSOR_DATA',
                'infra1_qos': 'SENSOR_DATA',
                'infra2_qos': 'SENSOR_DATA',
                'gyro_qos': 'SENSOR_DATA',
                'accel_qos': 'SENSOR_DATA',

                # camera_info / metadata도 동일하게
                'color_info_qos': 'SENSOR_DATA',
                'depth_info_qos': 'SENSOR_DATA',
                'infra1_info_qos': 'SENSOR_DATA',
                'infra2_info_qos': 'SENSOR_DATA',
                'gyro_info_qos': 'SENSOR_DATA',
                'accel_info_qos': 'SENSOR_DATA',

                'rgb_camera.color_profile': '640x480x30',
                'rgb_camera.color_format': 'BGR8',   # 추가

                'infra_fps': 30,
                'infra_width': 848,
                'infra_height': 480,

                'gyro_fps': 400,
                'accel_fps': 100,
                'unite_imu_method': 2,

                'enable_sync': False,
                'align_depth.enable': True,

                # 포인트클라우드 켤 때만 의미 있음
                'pointcloud.enable': False,
                'pointcloud.pointcloud_qos': 'SENSOR_DATA',
            }],
        ),
    ])