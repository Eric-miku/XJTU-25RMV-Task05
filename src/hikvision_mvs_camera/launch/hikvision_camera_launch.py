from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 固定的相机运行参数
    camera_params = {
        # 相机识别配置
        "connection_type": "ip",
        "device_ip": "192.168.1.100",
        "device_serial": "",

        # 相机消息发布配置
        "camera_frame_id": "hikvision_camera",
        "camera_name": "hikvision",
        "image_topic": "/image_raw",
        "camera_info_topic": "/camera_info",
        "search_interval": 2.0,

        # 核心参数（你重点关注的四个）
        "exposure_time": 5000.0,     # 曝光时间（μs）
        "gain": 10.0,                # 增益
        "frame_rate": 80.0,          # 帧率（FPS）
        "pixel_format": "BayerRG8",  # 图像格式
    }

    return LaunchDescription([
        Node(
            package="hikvision_mvs_camera",
            executable="hikvision_mvs_node",
            name="hikvision_mvs_node",
            output="screen",
            parameters=[camera_params],
        )
    ])
