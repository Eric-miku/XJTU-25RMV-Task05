#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d.hpp>
#include <Python.h>
#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <memory>

using namespace cv;
using namespace std;
using std::placeholders::_1;

// ------------------------
// 灯条类
// ------------------------
class LightDescriptor {
public:
    LightDescriptor() {};
    LightDescriptor(const cv::RotatedRect& light) {
        width = light.size.width;
        length = light.size.height;
        center = light.center;
        angle = light.angle;
        area = light.size.area();
    }
    const LightDescriptor& operator =(const LightDescriptor& ld) {
        this->width = ld.width;
        this->length = ld.length;
        this->center = ld.center;
        this->angle = ld.angle;
        this->area = ld.area;
        return *this;
    }
public:
    float width;
    float length;
    cv::Point2f center;
    float angle;
    float area;
};

// ------------------------
// 灯条组类
// ------------------------
class LightGroup {
public:
    float angle_dis;
    float center_distance;
    LightDescriptor A_light_;
    LightDescriptor B_light_;
    float A_light_angle;
    float B_light_angle;
    float meanLen;
    
public:
    LightGroup() {};
    LightGroup(LightDescriptor& A_light, LightDescriptor& B_light) {
        if(A_light.center.x < B_light.center.x) {
            A_light_ = A_light;
            B_light_ = B_light;
        } else {
            A_light_ = B_light;
            B_light_ = A_light;
        }
        
        A_light_angle = A_light.angle;
        B_light_angle = B_light.angle;
        
        if(abs(A_light_angle - B_light_angle) > 150) {
            if(A_light_angle > B_light_angle) {
                B_light_angle += 180;
            } else {
                A_light_angle += 180;
            }
        }
        
        angle_dis = abs(A_light_angle - B_light_angle);
        center_distance = sqrt(pow((A_light.center.x - B_light.center.x), 2) + 
                              pow((A_light.center.y - B_light.center.y), 2));
        meanLen = (A_light.length + B_light.length) / 2;
    }
    
    bool isValid() {
        if(abs(A_light_angle-90) <20)return false;
        if(center_distance > 1.25 * (A_light_.length + B_light_.length)) return false;
        if(abs(A_light_.length - B_light_.length) * 2 / (A_light_.length + B_light_.length) > 0.5) return false;
        if(abs(A_light_.center.x - B_light_.center.x) < meanLen) return false;
        if(abs(A_light_.center.x - B_light_.center.x)<abs(A_light_.center.y - B_light_.center.y)) return false;
        if(angle_dis > 5) return false;
        return true;
    }
};

// ------------------------
// 装甲板检测节点
// ------------------------
class ArmorDetectorNode : public rclcpp::Node {
public:
    ArmorDetectorNode() : Node("armor_detector_node") {
        // 声明参数
        this->declare_parameter("image_topic", "image_raw");
        this->declare_parameter("debug_mode", true);
        this->declare_parameter("binary_threshold", 190);
        this->declare_parameter("python_script_path", "./src/armor_process/models");
        this->declare_parameter("model_path", "./src/armor_process/models/digit_cnn_1.pth");
        
        // 获取参数
        std::string image_topic = this->get_parameter("image_topic").as_string();
        debug_mode_ = this->get_parameter("debug_mode").as_bool();
        binary_threshold_ = this->get_parameter("binary_threshold").as_int();
        python_script_path_ = this->get_parameter("python_script_path").as_string();
        model_path_ = this->get_parameter("model_path").as_string();
        
        // 创建订阅者
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            image_topic, 10, std::bind(&ArmorDetectorNode::imageCallback, this, _1));
            
        // 创建发布者（处理后的图像）
        processed_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("armor_detection_result", 10);
        
        // 初始化Python解释器
        if (!Py_IsInitialized()) {
            Py_Initialize();
        }
        
        RCLCPP_INFO(this->get_logger(), "装甲板检测节点已启动，订阅话题: %s", image_topic.c_str());
        RCLCPP_INFO(this->get_logger(), "Python脚本路径: %s", python_script_path_.c_str());
        RCLCPP_INFO(this->get_logger(), "模型路径: %s", model_path_.c_str());
    }
    
    ~ArmorDetectorNode() {
        if (Py_IsInitialized()) {
            Py_Finalize();
        }
    }

private:
    void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
        try {
            // 转换为OpenCV格式
            auto cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
            Mat image = cv_ptr->image;
            
            // 处理图像
            processImage(image);
            
            // 发布处理后的图像
            if (debug_mode_) {
                auto result_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "bgr8", image).toImageMsg();
                processed_image_pub_->publish(*result_msg);
            }
            
        } catch (const cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge异常: %s", e.what());
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "处理图像时发生异常: %s", e.what());
        }
    }
    
    void processImage(Mat& image) {
        Mat original_image = image.clone();
        Mat grayImage, binaryImage, edges;
        
        // 预处理
        cvtColor(image, grayImage, COLOR_BGR2GRAY);
        threshold(grayImage, binaryImage, binary_threshold_, 255, THRESH_BINARY);
        GaussianBlur(binaryImage, binaryImage, Size(5,5), 0);
        
        Mat element = getStructuringElement(MORPH_ELLIPSE, Size(5,5));
        dilate(binaryImage, binaryImage, element);
        Canny(binaryImage, edges, 50, 150);
        
        // 查找轮廓
        vector<vector<Point>> contours;
        vector<LightDescriptor> lightInfos;
        findContours(edges, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);
        
        // 筛选灯条
        for (const auto& contour : contours) {
            if (contour.size() < 5) continue;
            
            RotatedRect rotatedRect = fitEllipse(contour);
            double width = rotatedRect.size.width;
            double height = rotatedRect.size.height;
            double aspectRatio = max(width, height) / min(width, height);
            
            if (aspectRatio < 15.0 && aspectRatio > 2.0 && rotatedRect.size.area() > 100) {
                lightInfos.push_back(LightDescriptor(rotatedRect));
                if (debug_mode_) {
                    ellipse(image, rotatedRect, Scalar(255,0,0), 2);
                }
            }
        }
        
        // 按面积排序
        sort(lightInfos.begin(), lightInfos.end(), 
             [](const LightDescriptor& a, const LightDescriptor& b){ return a.area > b.area; });
        
        // 配对灯条
        vector<LightGroup> groups;
        for (size_t i = 0; i < lightInfos.size(); i++) {
            for (size_t j = i + 1; j < lightInfos.size(); j++) {
                groups.push_back(LightGroup(lightInfos[i], lightInfos[j]));
            }
        }
        
        // 按角度差排序
        sort(groups.begin(), groups.end(), 
             [](const LightGroup& a, const LightGroup& b){ return a.angle_dis < b.angle_dis; });
        
        // 处理有效的灯条组
        bool found_armor = false;
        for (size_t i = 0; i < groups.size(); i++) {
            if (groups[i].isValid()) {
                found_armor = true;
                processArmorGroup(image, original_image, groups[i]);
                break; // 暂时只处理第一个有效的装甲板
            }
        }
        
        if (!found_armor && debug_mode_) {
            RCLCPP_DEBUG(this->get_logger(), "未检测到装甲板");
        }
        
        // 显示结果
        if (debug_mode_) {
            cv::imshow("Armor Detection", image);
            cv::waitKey(1);
        }
    }
    
    void processArmorGroup(Mat& image, Mat& original_image, LightGroup& group) {
        // 绘制中心点
        if (debug_mode_) {
            circle(image, group.A_light_.center, 3, Scalar(0,255,0), 2);
            circle(image, group.B_light_.center, 3, Scalar(0,255,0), 2);
        }
        
        // 绘制装甲板矩形
        Point center((group.A_light_.center.x + group.B_light_.center.x) / 2,
                    (group.A_light_.center.y + group.B_light_.center.y) / 2);
        RotatedRect rect(center, Size(group.center_distance, 2 * group.meanLen),
                        (group.A_light_angle + group.B_light_angle) / 2);
        
        Point2f vertices[4];
        rect.points(vertices);
        
        if (debug_mode_) {
            for (int k = 0; k < 4; k++) {
                line(image, vertices[k], vertices[(k+1)%4], Scalar(0,0,255), 2);
            }
        }
        
        // 位置估计
        estimatePose(vertices);
        
        // 数字识别
        Mat digit_roi = cropDigitRegion(original_image, group);
        if (!digit_roi.empty()) {
            int predicted_number = predictDigit(digit_roi);
            
            if (debug_mode_) {
                // 在图像上显示预测结果
                putText(image, "Number: " + to_string(predicted_number),
                        Point(int(group.A_light_.center.x), int(group.A_light_.center.y) - 10),
                        FONT_HERSHEY_SIMPLEX, 0.8, Scalar(0,255,255), 2);
                
                RCLCPP_INFO(this->get_logger(), "检测到装甲板数字: %d", predicted_number);
            }
        }
    }
    
    void estimatePose(Point2f vertices[4]) {
        // 小装甲板尺寸 (mm)
        const float width = 135.0f;
        const float height = 114.0f;

        // 3D物体点定义（左上->右上->右下->左下）
        std::vector<cv::Point3f> object_points = {
            {-width/2, -height/2, 0},
            { width/2, -height/2, 0},
            { width/2,  height/2, 0},
            {-width/2,  height/2, 0}
        };

        // 图像点
        std::vector<cv::Point2f> image_points(vertices, vertices + 4);

        // 相机内参 (示例)
        cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
                              718.0, 0, 2673.0,
                              0, 560.0, 2673.0,
                              0, 0, 1);
        cv::Mat dist_coeffs = cv::Mat::zeros(1, 5, CV_64F);

        cv::Mat rvec, tvec;
        bool success = cv::solvePnP(object_points, image_points, camera_matrix, dist_coeffs, rvec, tvec);

        if (!success) {
            RCLCPP_WARN(this->get_logger(), "PnP计算失败");
            return;
        }

        // 装甲板中心在相机坐标系下的坐标
        double X = tvec.at<double>(0);
        double Y = tvec.at<double>(1);
        double Z = tvec.at<double>(2);
        double distance = sqrt(X*X + Y*Y + Z*Z);

        RCLCPP_INFO(this->get_logger(), "装甲板中心在相机坐标系下: X=%.2f Y=%.2f Z=%.2f mm", X, Y, Z);
        RCLCPP_INFO(this->get_logger(), "距离: %.2f cm", distance / 10.0);
    }

    // void estimatePose(Point2f vertices[4]) {
    //     // 使用大装甲板尺寸（单位：mm）
    //     float width = 135.0f;  // 230mm 对应 115*2
    //     float height = 57.0f;  // 57mm
        
    //     // 相机内参矩阵
    //     // cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
    //     //                     718.0, 0, 2673.0,
    //     //                     0, 560.0, 2673.0,
    //     //                     0, 0, 1);

    //     cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
    //                         718.0, 0, 640.0,
    //                         0, 718.0, 360.0,
    //                         0, 0, 1);

    //     // 无畸变
    //     cv::Mat distortion_coeffs = (cv::Mat_<double>(1, 5) << 0, 0, 0, 0, 0);

    //     // 使用第一种方法的物体坐标系定义（大装甲板）
    //     std::vector<cv::Point3f> object_points;
    //     object_points.push_back(cv::Point3f(-57.50F, -57.00F, 0));  // 左上角
    //     object_points.push_back(cv::Point3f(57.50F, -57.00F, 0));   // 右上角
    //     object_points.push_back(cv::Point3f(57.50F, 57.00F, 0));    // 右下角
    //     object_points.push_back(cv::Point3f(-57.50F, 57.00F, 0));   // 左下角

    //     vector<Point2f> image_points = { vertices[0], vertices[1], vertices[2], vertices[3] };
        
    //     Mat rvec, tvec;
    //     try {
    //         bool success = cv::solvePnP(object_points, image_points, camera_matrix, distortion_coeffs, rvec, tvec);
            
    //         if (success) {
    //             // 使用第一种方法的坐标转换逻辑
    //             cv::Mat R;
    //             cv::Rodrigues(rvec, R);  // 旋转向量 -> 旋转矩阵
                
    //             // 装甲板中心在相机坐标系下的坐标
    //             cv::Mat P_center_in_cam = -R.t() * tvec;
                
    //             // 计算距离（3D欧氏距离）
    //             double distance = sqrt(P_center_in_cam.at<double>(0) * P_center_in_cam.at<double>(0) +
    //                                 P_center_in_cam.at<double>(1) * P_center_in_cam.at<double>(1) +
    //                                 P_center_in_cam.at<double>(2) * P_center_in_cam.at<double>(2));
                
    //             // 输出详细坐标信息（像第一种方法那样）
    //             RCLCPP_INFO(this->get_logger(), "装甲板中心在相机坐标系下的坐标 (X, Y, Z): %.2f, %.2f, %.2f mm", 
    //                     P_center_in_cam.at<double>(0), 
    //                     P_center_in_cam.at<double>(1), 
    //                     P_center_in_cam.at<double>(2));
                
    //             RCLCPP_INFO(this->get_logger(), "装甲板距离: %.2f cm", distance / 10.0);  // mm转cm
                
    //             // 也可以直接使用tvec计算距离（作为对比验证）
    //             double tvec_distance = norm(tvec);
    //             RCLCPP_INFO(this->get_logger(), "tvec直接计算距离: %.2f cm", tvec_distance / 10.0);
                
    //         } else {
    //             RCLCPP_WARN(this->get_logger(), "PnP计算失败");
    //         }
            
    //     } catch (const cv::Exception& e) {
    //         RCLCPP_WARN(this->get_logger(), "位置估计失败: %s", e.what());
    //     }
    // }


    // void estimatePose(Point2f vertices[4]) {
    //     float width = 135.0f;  // cm
    //     float height = 57.0f;  // cm
        
    //     // Mat camera_matrix = (Mat_<double>(3, 3) << 718.2889, 0., 2673.8, 
    //     //                                             0., 560.3110, 2673.2,
    //     //                                             0., 0., 1.);
    //     // Mat distortion_coeffs = (Mat_<double>(1, 5) << -0.27582931901279197, 0.13973322381045875,
    //     //                      0.0028099747483245295, -0.00018185597815801518, 0.0);
    //     // 相机内参矩阵 (fx, fy, cx, cy)
    //     cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
    //                           718.0, 0, 2673.0,
    //                           0, 560.0, 2673.0,
    //                           0, 0, 1);

    //     // 相机畸变系数 (可以忽略畸变设置为0，若不考虑畸变)
    //     cv::Mat distortion_coeffs = (cv::Mat_<double>(1, 5) <<
    //                       0, 0, 0, 0, 0);

    //     vector<Point3f> object_points = {
    //         Point3f(width / 2, height / 2, 0),
    //         Point3f(width / 2, -height / 2, 0),
    //         Point3f(-width / 2, -height / 2, 0),
    //         Point3f(-width / 2, height / 2, 0)
    //     };
        
    //     vector<Point2f> image_points = { vertices[0], vertices[1], vertices[2], vertices[3] };
        
    //     Mat rvec, tvec;
    //     try {
    //         solvePnP(object_points, image_points, camera_matrix, distortion_coeffs, rvec, tvec);
    //         double distance = norm(tvec);
    //         RCLCPP_INFO(this->get_logger(), "装甲板距离: %.2f cm", distance / 100);
    //     } catch (const cv::Exception& e) {
    //         RCLCPP_WARN(this->get_logger(), "位置估计失败: %s", e.what());
    //     }
    // }
    
    Mat cropDigitRegion(const Mat& image, const LightGroup& group, 
                       int margin_along = -15, int margin_perp = -20) {
        Point2f p1 = group.A_light_.center;
        Point2f p2 = group.B_light_.center;
        Point2f center = (p1 + p2) * 0.5f;
        
        Point2f vec = p2 - p1;
        float length = norm(vec);
        
        if (vec.y > 0) {
            std::swap(p1, p2);
            vec = -vec;
        }
        
        float angle = atan2(vec.y, vec.x);
        
        if (fabs(angle) > CV_PI/2) {
            angle = angle > 0 ? angle - CV_PI : angle + CV_PI;
            vec = -vec;
        }
        
        // float width = length + 2 * margin_along;              
        // float height = group.meanLen * 2.2f + 2 * margin_perp;
        
        float width = length*0.8;              
        float height = group.meanLen * 1.8f ;

        Mat rot_mat = getRotationMatrix2D(center, angle * 180 / CV_PI, 1.0);
        Rect bbox = RotatedRect(center, Size2f(image.cols, image.rows), angle * 180 / CV_PI).boundingRect();
        
        rot_mat.at<double>(0,2) += bbox.width/2.0 - center.x;
        rot_mat.at<double>(1,2) += bbox.height/2.0 - center.y;
        
        Mat rotated;
        warpAffine(image, rotated, rot_mat, bbox.size(), INTER_CUBIC, BORDER_CONSTANT);
        
        Point2f rotated_center(bbox.width/2.0f, bbox.height/2.0f);
        Rect roi(rotated_center.x - width/2, rotated_center.y - height/2, width, height);
        
        roi.x = max(0, roi.x);
        roi.y = max(0, roi.y);
        roi.width = min(roi.width, rotated.cols - roi.x);
        roi.height = min(roi.height, rotated.rows - roi.y);
        
        if (roi.width <= 0 || roi.height <= 0) return Mat();
        
        Mat lampImg = rotated(roi).clone();
        Mat grayLamp;
        cvtColor(lampImg, grayLamp, COLOR_BGR2GRAY);
        
        Scalar meanGray = mean(grayLamp);
        double threshVal = meanGray[0] + 10;
        
        Mat binaryLamp;
        threshold(grayLamp, binaryLamp, threshVal, 255, THRESH_BINARY);
        
        if (mean(binaryLamp)[0] > 127) bitwise_not(binaryLamp, binaryLamp);
        
        Mat kernel = getStructuringElement(MORPH_RECT, Size(2,2));
        morphologyEx(binaryLamp, binaryLamp, MORPH_CLOSE, kernel);
        
        cv::imshow("binaryLamp", binaryLamp);

        Mat resizedLamp;
        resize(binaryLamp, resizedLamp, Size(20, 28));
        if (debug_mode_) {
            cv::imshow("Digit Region", resizedLamp);
        }
        
        return resizedLamp;
    }
    
    int predictDigit(const Mat& binaryLamp) {
        if (binaryLamp.empty()) {
            RCLCPP_WARN(this->get_logger(), "数字区域图像为空");
            return -1;
        }
        
        // 保存临时图像用于Python推理
        std::string temp_image_path = "/tmp/lamp_digit_temp.jpg";
        imwrite(temp_image_path, binaryLamp);
        
        // 调用Python推理
        int result = callPythonPredict(temp_image_path);
        
        // 清理临时文件
        std::remove(temp_image_path.c_str());
        
        return result;
    }
    
    int callPythonPredict(const std::string& image_path) {
        if (!Py_IsInitialized()) {
            RCLCPP_ERROR(this->get_logger(), "Python解释器未初始化");
            return -1;
        }

        try {
            PyRun_SimpleString("import sys, os");

            // 添加 Python 脚本所在目录到 sys.path
            std::string script_dir = "sys.path.append('" + python_script_path_ + "')";
            PyRun_SimpleString(script_dir.c_str());

            PyObject* pModule = PyImport_ImportModule("infer_1"); // 注意：文件名是 perdict_2.py
            if (!pModule) {
                PyErr_Print();
                RCLCPP_ERROR(this->get_logger(), "无法导入Python模块 infer");
                return -1;
            }

            PyObject* pFunc = PyObject_GetAttrString(pModule, "predict_number");
            if (!pFunc || !PyCallable_Check(pFunc)) {
                PyErr_Print();
                RCLCPP_ERROR(this->get_logger(), "无法获取预测函数 predict_number");
                Py_DECREF(pModule);
                return -1;
            }

            PyObject* pArgs = PyTuple_Pack(2,
                                        PyUnicode_FromString(image_path.c_str()),
                                        PyUnicode_FromString(model_path_.c_str()));

            PyObject* pValue = PyObject_CallObject(pFunc, pArgs);

            int number = -1;
            if (pValue) {
                number = (int)PyLong_AsLong(pValue);
                Py_DECREF(pValue);
            } else {
                PyErr_Print();
            }

            Py_DECREF(pArgs);
            Py_DECREF(pFunc);
            Py_DECREF(pModule);

            return number;

        } catch (...) {
            RCLCPP_ERROR(this->get_logger(), "Python调用异常");
            return -1;
        }
    }
    
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr processed_image_pub_;
    bool debug_mode_;
    int binary_threshold_;
    std::string python_script_path_;
    std::string model_path_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmorDetectorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}