#ifndef HIKVISION_MVS_NODE_H
#define HIKVISION_MVS_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include "hikvision_wrapper.h"
#include <opencv2/opencv.hpp>

class HikvisionNode : public rclcpp::Node {
public:
    HikvisionNode();
    ~HikvisionNode();

private:
    void deviceSearchLoop(double search_interval);
    void imageGrabLoop();
    void videoPublishLoop();
    void startVideoMode();
    void setupCameraParameters();  // 添加这个声明
    std::unique_ptr<sensor_msgs::msg::Image> convertFrameToMsg(const uint8_t* data, const MV_FRAME_OUT_INFO_EX& info);
    std::unique_ptr<sensor_msgs::msg::Image> convertMatToMsg(const cv::Mat& frame);
    std::unique_ptr<sensor_msgs::msg::CameraInfo> getCameraInfo();
    bool checkForKeyPress();

    // 相机相关
    HikvisionWrapper camera_;
    std::atomic<bool> camera_initialized_;
    std::atomic<bool> stop_signal_;
    std::atomic<bool> video_mode_;
    
    // 视频相关
    cv::VideoCapture video_cap_;
    std::string video_path_;
    int max_camera_retries_;

    // 参数
    double exposure_time_;
    double gain_;
    double frame_rate_;
    std::string pixel_format_str_;
    std::string camera_frame_id_;
    std::string camera_name_;
    std::string image_topic_;
    std::string camera_info_topic_;

    // ROS2 相关
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr camera_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
    std::shared_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
    std::thread worker_thread_;
};

#endif