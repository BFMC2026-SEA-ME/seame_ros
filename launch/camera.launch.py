from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

# 카메라 런치 파일
# 이 파일은 Intel Realsense 카메라 노드를 실행하는 런치 정의를 제공합니다.
# 사용법:
# - 런치 인자 `camera_name`으로 노드 네임스페이스를 지정합니다. (예: d455 -> /d455/...)
# - 런치 인자 `serial_no`에 특정 카메라의 시리얼을 넣으면 그 장치만 실행됩니다.
# 주요 설정 위치:
# - `enable_*` 값으로 필요한 스트림만 활성화하여 CPU/USB 부하를 줄이세요.
# - 적외선 스트림(`infra_*`)의 해상도와 FPS를 변경하여 성능을 조절하세요.
# - IMU 샘플링 주파수(`gyro_fps`, `accel_fps`)는 센서 처리 요구에 맞게 조정하세요.
# 수정 팁:
# - 기본값을 변경하려면 아래 `DeclareLaunchArgument`의 `default_value`를 수정하세요.
# - 노드 파라미터는 `parameters` 딕셔너리에서 직접 수정할 수 있습니다.
def generate_launch_description():

    camera_name = LaunchConfiguration('camera_name')
    serial_no   = LaunchConfiguration('serial_no')

    # 런치에서 전달되는 구성 인자들입니다.
    # `camera_name`: 노드의 네임스페이스로 사용됩니다.
    # `serial_no`: 특정 카메라를 지정할 때 사용합니다. 비워두면 모든 연결 장치 대상입니다.

    return LaunchDescription([
        DeclareLaunchArgument('camera_name', default_value='d455f'),
        DeclareLaunchArgument('serial_no', default_value=''),

        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='d455f',
            namespace=camera_name,  # => /d455/...
            # 네임스페이스로 감싸서 여러 카메라를 구분합니다. 
            output='screen',
            parameters=[{
                # ---- 장치 관련 ----
                # `serial_no`에 값을 넣으면 해당 시리얼 장치만 사용합니다.
                'serial_no': serial_no,

                # ---- 필요한 스트림만 활성화 ----
                # 리소스 절약을 위해 사용하지 않는 스트림은 False로 설정하세요.
                'enable_color': True,
                'enable_depth': True,
                'enable_infra1': True,
                'enable_infra2': True,
                'enable_gyro': True,
                'enable_accel': True,

                # ---- RGB 카메라 스트림 설정 ----
                # RGB 카메라의 해상도와 프레임을 설정합니다.
                'color_fps': 30,        # 30hz
                'color_width': 1280,
                'color_height': 720,

                # ---- 적외선 스트림 설정 ----
                # 해상도와 프레임을 조절하여 처리량/화질을 균형 맞추세요.
                'infra_fps': 30, # 30hz
                'infra_width': 848,
                'infra_height': 480,

                # ---- IMU 설정 ----
                # IMU 샘플링 주파수를 필요에 맞게 조정하세요.
                'gyro_fps': 400,
                'accel_fps': 100, # 250은 unsupported
                'unite_imu_method': 2,  # 0: none, 1: linear interpolation, 2: most recent

                # ---- 동기화 옵션 ----
                # 외부 동기화가 필요하면 True로 변경하세요. (OpenVINS 등과 함께 쓸 때)
                'enable_sync': False, 
                'align_depth.enable': False, 
                

                # ---- 부하 감소 옵션 ----
                # 포인트클라우드가 필요 없으면 비활성화하여 CPU/GPU 부하 감소
                'pointcloud.enable': False,
            }],
        ),
    ])
