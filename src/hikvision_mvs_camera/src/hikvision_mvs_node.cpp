#include "hikvision_mvs_camera/hikvision_wrapper.h"
#include "hikvision_mvs_camera/hikvision_mvs_node.h"
#include "MvCameraControl.h"
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>  // 添加 cv_bridge 头文件

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <memory>
#include <thread>
#include <chrono>
#include <atomic>
#include <cstring>

#ifdef _WIN32
#include <conio.h>
#else
#include <unistd.h>
#include <termios.h>
#include <fcntl.h>
#endif

HikvisionNode::HikvisionNode() 
: Node("hikvision_mvs_node"), stop_signal_(false), camera_initialized_(false), video_mode_(false)
{
    // ============ 声明参数 ============
    this->declare_parameter("exposure_time", 5000.0);
    this->declare_parameter("gain", 0.0);
    this->declare_parameter("frame_rate", 20.0);
    this->declare_parameter("pixel_format", "BayerRG8");

    this->declare_parameter("camera_frame_id", "hikvision_camera");
    this->declare_parameter("camera_name", "hikvision");
    this->declare_parameter("image_topic", "image_raw");
    this->declare_parameter("camera_info_topic", "camera_info");
    this->declare_parameter("search_interval", 2.0);
    // this->declare_parameter("video_path", "./src/armor_process/src/videos/blue_2.mp4");  // 新增视频路径参数
    std::string default_video_path;
    try {
        std::string pkg_share = ament_index_cpp::get_package_share_directory("hikvision_mvs_camera");
        default_video_path = pkg_share + "/videos/blue_2.mp4";
    } catch (const std::exception& e) {
        RCLCPP_WARN(this->get_logger(), "无法找到包目录: %s", e.what());
        default_video_path = "./videos/blue_2.mp4";
    }
    this->declare_parameter("video_path", default_video_path);
    this->declare_parameter("max_camera_retries", 3);  // 最大重试次数

    // ============ 获取参数 ============
    exposure_time_ = this->get_parameter("exposure_time").as_double();
    gain_ = this->get_parameter("gain").as_double();
    frame_rate_ = this->get_parameter("frame_rate").as_double();
    pixel_format_str_ = this->get_parameter("pixel_format").as_string();

    camera_frame_id_ = this->get_parameter("camera_frame_id").as_string();
    camera_name_ = this->get_parameter("camera_name").as_string();
    image_topic_ = this->get_parameter("image_topic").as_string();
    camera_info_topic_ = this->get_parameter("camera_info_topic").as_string();
    double search_interval = this->get_parameter("search_interval").as_double();
    video_path_ = this->get_parameter("video_path").as_string();
    max_camera_retries_ = this->get_parameter("max_camera_retries").as_int();

    // ============ 日志输出 ============
    RCLCPP_INFO(this->get_logger(),
        "加载参数成功：曝光 %.1f μs, 增益 %.1f, 帧率 %.1f FPS, 像素格式 %s",
        exposure_time_, gain_, frame_rate_, pixel_format_str_.c_str());
    RCLCPP_INFO(this->get_logger(), "备用视频路径: %s", video_path_.c_str());

    // ============ 创建发布者 ============
    camera_pub_ = this->create_publisher<sensor_msgs::msg::Image>(image_topic_, 10);
    camera_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(camera_info_topic_, 10);

    camera_info_manager_ = std::make_shared<camera_info_manager::CameraInfoManager>(this, camera_name_);
    if (camera_info_manager_->loadCameraInfo("")) {
        RCLCPP_INFO(this->get_logger(), "加载相机标定信息成功");
    } else {
        RCLCPP_INFO(this->get_logger(), "使用默认相机信息");
    }

    // ============ 添加动态参数回调 ============
    param_callback_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & params)
            -> rcl_interfaces::msg::SetParametersResult
        {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            result.reason = "";

            for (auto & p : params) {
                if (p.get_name() == "frame_rate") {
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
                        frame_rate_ = p.as_double();
                    else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
                        frame_rate_ = static_cast<double>(p.as_int());
                    // 保持原有逻辑：直接设置相机参数
                    camera_.setFrameRate(frame_rate_);
                    RCLCPP_INFO(this->get_logger(), "动态更新帧率: %.1f FPS", frame_rate_);
                }
                else if (p.get_name() == "exposure_time") {
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
                        exposure_time_ = p.as_double();
                    else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
                        exposure_time_ = static_cast<double>(p.as_int());
                    // 保持原有逻辑：直接设置相机参数
                    camera_.setExposureTime(exposure_time_);
                    RCLCPP_INFO(this->get_logger(), "动态更新曝光: %.1f μs", exposure_time_);
                }
                else if (p.get_name() == "gain") {
                    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
                        gain_ = p.as_double();
                    else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
                        gain_ = static_cast<double>(p.as_int());
                    // 保持原有逻辑：直接设置相机参数
                    camera_.setGain(gain_);
                    RCLCPP_INFO(this->get_logger(), "动态更新增益: %.1f", gain_);
                }
                else if (p.get_name() == "pixel_format") {
                    pixel_format_str_ = p.as_string();
                    unsigned int pf = PixelType_Gvsp_BayerRG8;
                    if (pixel_format_str_ == "RGB8") pf = PixelType_Gvsp_RGB8_Packed;
                    else if (pixel_format_str_ == "BGR8") pf = PixelType_Gvsp_BGR8_Packed;
                    else if (pixel_format_str_ == "Mono8") pf = PixelType_Gvsp_Mono8;
                    // 保持原有逻辑：直接设置相机参数
                    camera_.setPixelFormat(pf);
                    RCLCPP_INFO(this->get_logger(), "动态更新像素格式: %s", pixel_format_str_.c_str());
                }
                else if (p.get_name() == "video_path") {
                    video_path_ = p.as_string();
                    RCLCPP_INFO(this->get_logger(), "动态更新视频路径: %s", video_path_.c_str());
                }
            }
            return result;
        }
    );

    // ============ 启动设备搜索线程 ============
    worker_thread_ = std::thread(&HikvisionNode::deviceSearchLoop, this, search_interval);
    RCLCPP_INFO(this->get_logger(), "Hikvision MVS 节点启动完成");
}

HikvisionNode::~HikvisionNode() {
    stop_signal_ = true;
    if (worker_thread_.joinable()) worker_thread_.join();
    if (camera_initialized_) camera_.deinit();
    if (video_cap_.isOpened()) video_cap_.release();
}

// ============ 设置相机参数 ============
void HikvisionNode::setupCameraParameters() {
    // 设置帧率
    if (!camera_.setFrameRate(frame_rate_)) {
        RCLCPP_WARN(this->get_logger(), "设置帧率失败");
    } else {
        RCLCPP_INFO(this->get_logger(), "帧率设置为 %.1f FPS", frame_rate_);
    }

    // 设置曝光
    if (!camera_.setExposureTime(exposure_time_)) {
        RCLCPP_WARN(this->get_logger(), "设置曝光时间失败");
    } else {
        RCLCPP_INFO(this->get_logger(), "曝光时间设置为 %.1f μs", exposure_time_);
    }

    // 设置增益
    if (!camera_.setGain(gain_)) {
        RCLCPP_WARN(this->get_logger(), "设置增益失败");
    } else {
        RCLCPP_INFO(this->get_logger(), "增益设置为 %.1f", gain_);
    }

    // 设置像素格式
    unsigned int pixel_format = PixelType_Gvsp_BayerRG8;
    if (pixel_format_str_ == "BGR8") pixel_format = PixelType_Gvsp_BGR8_Packed;
    else if (pixel_format_str_ == "RGB8") pixel_format = PixelType_Gvsp_RGB8_Packed;
    else if (pixel_format_str_ == "Mono8") pixel_format = PixelType_Gvsp_Mono8;
    else if (pixel_format_str_ == "BayerGR8") pixel_format = PixelType_Gvsp_BayerGR8;
    else if (pixel_format_str_ == "BayerGB8") pixel_format = PixelType_Gvsp_BayerGB8;
    else if (pixel_format_str_ == "BayerBG8") pixel_format = PixelType_Gvsp_BayerBG8;

    if (!camera_.setPixelFormat(pixel_format)) {
        RCLCPP_WARN(this->get_logger(), "设置像素格式失败，使用默认值");
    } else {
        RCLCPP_INFO(this->get_logger(), "像素格式设置为 %s", pixel_format_str_.c_str());
    }
}

// ============ 设备搜索循环 ============
void HikvisionNode::deviceSearchLoop(double search_interval) {
    int camera_retry_count = 0;
    
    while (rclcpp::ok() && !stop_signal_) {
        if (checkForKeyPress()) {
            RCLCPP_INFO(this->get_logger(), "检测到 ESC 键，退出程序");
            stop_signal_ = true;
            rclcpp::shutdown();
            break;
        }

        if (!camera_initialized_ && !video_mode_) {
            RCLCPP_INFO(this->get_logger(), "正在搜索海康威视相机设备...");
            if (camera_.init()) {
                camera_initialized_ = true;
                camera_retry_count = 0;
                RCLCPP_INFO(this->get_logger(), "相机初始化成功");

                // 设置相机参数
                setupCameraParameters();

                // 启动采集
                if (camera_.startGrabbing()) {
                    RCLCPP_INFO(this->get_logger(), "开始采集图像");
                    imageGrabLoop();
                } else {
                    RCLCPP_ERROR(this->get_logger(), "启动采集失败");
                    camera_initialized_ = false;
                    camera_.deinit();
                }
            } else {
                camera_retry_count++;
                RCLCPP_WARN(this->get_logger(), "未找到相机设备 (尝试 %d/%d)，%.1f 秒后重试...", 
                           camera_retry_count, max_camera_retries_, search_interval);
                
                // 如果超过最大重试次数，切换到视频模式
                if (camera_retry_count >= max_camera_retries_) {
                    RCLCPP_WARN(this->get_logger(), "达到最大重试次数，切换到视频模式");
                    startVideoMode();
                } else {
                    std::this_thread::sleep_for(std::chrono::duration<double>(search_interval));
                }
            }
        } else if (video_mode_) {
            // 在视频模式下定期检查相机是否重新连接
            static auto last_check_time = std::chrono::steady_clock::now();
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - last_check_time).count();
            
            if (elapsed > 10) { // 每10秒检查一次相机
                RCLCPP_INFO(this->get_logger(), "检查相机是否重新连接...");
                if (camera_.init()) {
                    RCLCPP_INFO(this->get_logger(), "检测到相机重新连接，切换到相机模式");
                    video_mode_ = false;
                    if (video_cap_.isOpened()) {
                        video_cap_.release();
                    }
                    camera_initialized_ = true;
                    setupCameraParameters();
                    
                    if (camera_.startGrabbing()) {
                        imageGrabLoop();
                    }
                }
                last_check_time = now;
            }
            
            // 视频发布循环
            videoPublishLoop();
        }
    }
}

// ============ 图像采集循环 ============
void HikvisionNode::imageGrabLoop() {
    MV_FRAME_OUT_INFO_EX frameInfo = {0};
    std::vector<uint8_t> imageBuf;

    uint32_t bufSize = 0;
    if (!camera_.getFrameBufSize(bufSize)) {
        RCLCPP_ERROR(this->get_logger(), "无法获取帧缓冲区大小");
        camera_initialized_ = false;
        camera_.deinit();
        return;
    }
    imageBuf.resize(bufSize);

    int frame_count = 0;
    auto last_time = std::chrono::steady_clock::now();

    while (rclcpp::ok() && !stop_signal_ && camera_initialized_) {
        if (frame_count % 50 == 0 && checkForKeyPress()) {
            RCLCPP_INFO(this->get_logger(), "检测到 ESC 键，退出");
            stop_signal_ = true;
            rclcpp::shutdown();
            break;
        }

        memset(&frameInfo, 0, sizeof(frameInfo));
        bool got = camera_.getOneFrameTimeout(imageBuf.data(), (uint32_t)imageBuf.size(), frameInfo, 100);

        if (got && frameInfo.nFrameLen > 0) {
            frame_count++;

            if (frame_count % 100 == 0) {
                auto now = std::chrono::steady_clock::now();
                double elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_time).count();
                double fps = 100.0 * 1000.0 / elapsed;
                RCLCPP_INFO(this->get_logger(), "当前帧率: %.1f FPS", fps);
                last_time = now;
            }

            auto img_msg = convertFrameToMsg(imageBuf.data(), frameInfo);
            if (img_msg) camera_pub_->publish(*img_msg);

            static int info_count = 0;
            if (info_count++ % 10 == 0) {
                auto camera_info_msg = getCameraInfo();
                camera_info_pub_->publish(*camera_info_msg);
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "获取帧失败，可能设备断开");
            camera_initialized_ = false;
            camera_.deinit();
            // 自动切换到视频模式
            startVideoMode();
            break;
        }
    }
}

// ============ 启动视频模式 ============
void HikvisionNode::startVideoMode() {
    video_mode_ = true;
    
    // 打开视频文件
    video_cap_.open(video_path_);
    if (!video_cap_.isOpened()) {
        RCLCPP_ERROR(this->get_logger(), "无法打开视频文件: %s", video_path_.c_str());
        // 尝试其他可能的路径
        std::string alternative_path = "./src/armor_process/src/videos/blue_2.mp4";
        video_cap_.open(alternative_path);
        if (!video_cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "也无法打开备用视频文件: %s", alternative_path.c_str());
            video_mode_ = false;
            return;
        } else {
            RCLCPP_INFO(this->get_logger(), "成功打开备用视频文件: %s", alternative_path.c_str());
        }
    } else {
        RCLCPP_INFO(this->get_logger(), "成功打开视频文件: %s", video_path_.c_str());
    }
    
    RCLCPP_INFO(this->get_logger(), "进入视频模式，发布视频帧");
}

// ============ 视频发布循环 ============
void HikvisionNode::videoPublishLoop() {
    if (!video_cap_.isOpened()) {
        RCLCPP_ERROR(this->get_logger(), "视频捕获未初始化");
        return;
    }
    
    cv::Mat frame;
    if (video_cap_.read(frame)) {
        // 发布图像
        auto img_msg = convertMatToMsg(frame);
        if (img_msg) {
            camera_pub_->publish(*img_msg);
        }
        
        // 发布相机信息
        static int info_count = 0;
        if (info_count++ % 10 == 0) {
            auto camera_info_msg = getCameraInfo();
            camera_info_pub_->publish(*camera_info_msg);
        }
        
        // 控制帧率
        std::this_thread::sleep_for(std::chrono::milliseconds(33)); // ~30 FPS
    } else {
        // 视频播放完毕，重新开始
        RCLCPP_INFO(this->get_logger(), "视频播放完毕，重新开始");
        video_cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
    }
}

// ============ 将OpenCV Mat转换为ROS消息 ============
std::unique_ptr<sensor_msgs::msg::Image> HikvisionNode::convertMatToMsg(const cv::Mat& frame) {
    try {
        auto img_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", frame).toImageMsg();
        img_msg->header.stamp = this->now();
        img_msg->header.frame_id = camera_frame_id_;
        return std::make_unique<sensor_msgs::msg::Image>(*img_msg);
    } catch (const cv_bridge::Exception& e) {
        RCLCPP_ERROR(this->get_logger(), "cv_bridge异常: %s", e.what());
        return nullptr;
    }
}

// ============ 键盘检测 ============
bool HikvisionNode::checkForKeyPress() {
#ifdef _WIN32
    if (_kbhit()) return _getch() == 27;
#else
    struct termios oldt, newt;
    int ch;
    int oldf;
    tcgetattr(STDIN_FILENO, &oldt);
    newt = oldt;
    newt.c_lflag &= ~(ICANON | ECHO);
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);
    oldf = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, oldf | O_NONBLOCK);
    ch = getchar();
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
    fcntl(STDIN_FILENO, F_SETFL, oldf);
    if (ch != EOF && ch == 27) return true;
#endif
    return false;
}

std::unique_ptr<sensor_msgs::msg::Image> HikvisionNode::convertFrameToMsg(
    const uint8_t* data, const MV_FRAME_OUT_INFO_EX& info)
{
    auto img_msg = std::make_unique<sensor_msgs::msg::Image>();
    img_msg->header.stamp = this->now();
    img_msg->header.frame_id = camera_frame_id_;
    img_msg->height = info.nHeight;
    img_msg->width = info.nWidth;

    cv::Mat cv_img;

    switch (info.enPixelType) {
        case PixelType_Gvsp_Mono8:
            cv_img = cv::Mat(info.nHeight, info.nWidth, CV_8UC1, const_cast<uint8_t*>(data));
            img_msg->encoding = "mono8";
            break;

        case PixelType_Gvsp_RGB8_Packed:
            cv_img = cv::Mat(info.nHeight, info.nWidth, CV_8UC3, const_cast<uint8_t*>(data));
            cv::cvtColor(cv_img, cv_img, cv::COLOR_RGB2BGR);
            img_msg->encoding = "bgr8";
            break;

        case PixelType_Gvsp_BGR8_Packed:
            cv_img = cv::Mat(info.nHeight, info.nWidth, CV_8UC3, const_cast<uint8_t*>(data));
            img_msg->encoding = "bgr8";
            break;

        case PixelType_Gvsp_BayerRG8:
            cv_img = cv::Mat(info.nHeight, info.nWidth, CV_8UC1, const_cast<uint8_t*>(data));
            cv::cvtColor(cv_img, cv_img, cv::COLOR_BayerRG2BGR);
            img_msg->encoding = "bgr8";
            break;

        case PixelType_Gvsp_BayerGR8:
            cv_img = cv::Mat(info.nHeight, info.nWidth, CV_8UC1, const_cast<uint8_t*>(data));
            cv::cvtColor(cv_img, cv_img, cv::COLOR_BayerGR2BGR);
            img_msg->encoding = "bgr8";
            break;

        case PixelType_Gvsp_BayerGB8:
            cv_img = cv::Mat(info.nHeight, info.nWidth, CV_8UC1, const_cast<uint8_t*>(data));
            cv::cvtColor(cv_img, cv_img, cv::COLOR_BayerGB2BGR);
            img_msg->encoding = "bgr8";
            break;

        case PixelType_Gvsp_BayerBG8:
            cv_img = cv::Mat(info.nHeight, info.nWidth, CV_8UC1, const_cast<uint8_t*>(data));
            cv::cvtColor(cv_img, cv_img, cv::COLOR_BayerBG2BGR);
            img_msg->encoding = "bgr8";
            break;

        default:
            RCLCPP_ERROR(this->get_logger(), "不支持的像素格式: 0x%lx", info.enPixelType);
            return nullptr;
    }

    // 转为 ROS 消息
    cv_bridge::CvImage cv_bridge_img;
    cv_bridge_img.header.stamp = this->now();
    cv_bridge_img.header.frame_id = camera_frame_id_;
    cv_bridge_img.encoding = img_msg->encoding;
    cv_bridge_img.image = cv_img;

    auto shared_msg = cv_bridge_img.toImageMsg();
    auto unique_msg = std::make_unique<sensor_msgs::msg::Image>(*shared_msg);
    return unique_msg;
}

// ============ 相机信息 ============
std::unique_ptr<sensor_msgs::msg::CameraInfo> HikvisionNode::getCameraInfo() {
    auto info = std::make_unique<sensor_msgs::msg::CameraInfo>();
    *info = camera_info_manager_->getCameraInfo();
    info->header.stamp = this->now();
    info->header.frame_id = camera_frame_id_;
    return info;
}

// ============ 主函数 ============
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<HikvisionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}