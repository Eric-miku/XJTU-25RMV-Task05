#include "hikvision_mvs_camera/hikvision_wrapper.h"
#include <rclcpp/rclcpp.hpp>

HikvisionWrapper::HikvisionWrapper() : handle_(nullptr), initialized_(false) {
}

HikvisionWrapper::~HikvisionWrapper() {
    deinit();
}

bool HikvisionWrapper::init() {
    if (initialized_) {
        return true;
    }
    
    MV_CC_DEVICE_INFO_LIST stDeviceList;
    memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    
    // 枚举设备
    int nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
    if (MV_OK != nRet) {
        RCLCPP_ERROR(rclcpp::get_logger("hikvision_wrapper"), "枚举设备失败! 错误码: [0x%x]", nRet);
        return false;
    }
    
    if (stDeviceList.nDeviceNum == 0) {
        RCLCPP_ERROR(rclcpp::get_logger("hikvision_wrapper"), "未找到设备!");
        return false;
    }
    
    // 选择第一个设备
    nRet = MV_CC_CreateHandle(&handle_, stDeviceList.pDeviceInfo[0]);
    if (MV_OK != nRet) {
        RCLCPP_ERROR(rclcpp::get_logger("hikvision_wrapper"), "创建设备句柄失败! 错误码: [0x%x]", nRet);
        return false;
    }
    
    // 打开设备
    nRet = MV_CC_OpenDevice(handle_);
    if (MV_OK != nRet) {
        RCLCPP_ERROR(rclcpp::get_logger("hikvision_wrapper"), "打开设备失败! 错误码: [0x%x]", nRet);
        MV_CC_DestroyHandle(handle_);
        handle_ = nullptr;
        return false;
    }
    
    // 设置触发模式为连续采集
    nRet = MV_CC_SetEnumValue(handle_, "TriggerMode", 0);
    if (MV_OK != nRet) {
        RCLCPP_WARN(rclcpp::get_logger("hikvision_wrapper"), "设置触发模式失败! 错误码: [0x%x]", nRet);
    }
    
    initialized_ = true;
    RCLCPP_INFO(rclcpp::get_logger("hikvision_wrapper"), "Hikvision 相机初始化成功");
    return true;
}

bool HikvisionWrapper::deinit() {
    if (!initialized_) {
        return true;
    }
    
    stopGrabbing();
    
    if (handle_) {
        MV_CC_CloseDevice(handle_);
        MV_CC_DestroyHandle(handle_);
        handle_ = nullptr;
    }
    
    initialized_ = false;
    RCLCPP_INFO(rclcpp::get_logger("hikvision_wrapper"), "Hikvision 相机去初始化成功");
    return true;
}

bool HikvisionWrapper::startGrabbing() {
    if (!initialized_ || !handle_) {
        return false;
    }
    
    int nRet = MV_CC_StartGrabbing(handle_);
    if (MV_OK != nRet) {
        RCLCPP_ERROR(rclcpp::get_logger("hikvision_wrapper"), "开始采集失败! 错误码: [0x%x]", nRet);
        return false;
    }
    
    RCLCPP_INFO(rclcpp::get_logger("hikvision_wrapper"), "开始图像采集");
    return true;
}

bool HikvisionWrapper::stopGrabbing() {
    if (!handle_) {
        return true;
    }
    
    int nRet = MV_CC_StopGrabbing(handle_);
    if (MV_OK != nRet) {
        RCLCPP_ERROR(rclcpp::get_logger("hikvision_wrapper"), "停止采集失败! 错误码: [0x%x]", nRet);
        return false;
    }
    
    RCLCPP_INFO(rclcpp::get_logger("hikvision_wrapper"), "停止图像采集");
    return true;
}

bool HikvisionWrapper::getOneFrameTimeout(uint8_t* outBuf, uint32_t bufSize, MV_FRAME_OUT_INFO_EX& frameInfo, uint32_t timeoutMs) {
    if (!initialized_ || !handle_) {
        return false;
    }
    
    return MV_CC_GetOneFrameTimeout(handle_, outBuf, bufSize, &frameInfo, timeoutMs) == MV_OK;
}

bool HikvisionWrapper::getImageBuffer(MV_FRAME_OUT_INFO_EX& frameInfo, unsigned char*& pImgBuf) {
    // 对于 MV_CC_GetOneFrameTimeout，图像缓冲区是调用者提供的
    // 所以这里直接返回成功，pImgBuf 应该在调用 getOneFrameTimeout 时已经设置
    return true;
}

bool HikvisionWrapper::getFrameBufSize(uint32_t& bufSize) {
    if (!initialized_ || !handle_) {
        return false;
    }
    
    MVCC_INTVALUE stParam = {0};
    int rc = MV_CC_GetIntValue(handle_, "PayloadSize", &stParam);
    if (rc == MV_OK) {
        bufSize = stParam.nCurValue;
        return true;
    }
    
    RCLCPP_ERROR(rclcpp::get_logger("hikvision_wrapper"), "获取载荷大小失败! 错误码: [0x%x]", rc);
    return false;
}

bool HikvisionWrapper::setPixelFormat(unsigned int pixel_format) {
    int nRet = MV_CC_SetEnumValue(handle_, "PixelFormat", pixel_format);
    if (nRet != MV_OK) {
        RCLCPP_ERROR(rclcpp::get_logger("HikvisionCamera"), "设置像素格式失败: 0x%x", nRet);
        return false;
    }
    return true;
}

// bool HikvisionWrapper::setFrameRate(float fps) {
//     if (!initialized_) return false;

//     // 开启帧率控制
//     int ret = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
//     if (ret != 0) return false;

//     // 设置帧率
//     ret = MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", fps);
//     return ret == 0;
// }

bool HikvisionWrapper::setExposureTime(double exposure_time_us) {
    if (!initialized_) return false;
    int ret = MV_CC_SetFloatValue(handle_, "ExposureTime", exposure_time_us);
    return ret == MV_OK;
}

bool HikvisionWrapper::setGain(double gain) {
    if (!initialized_) return false;
    int ret = MV_CC_SetFloatValue(handle_, "Gain", gain);
    return ret == MV_OK;
}

bool HikvisionWrapper::setFrameRate(double fps) {
    if (!initialized_) return false;
    MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true); // 启用帧率控制
    int ret = MV_CC_SetFloatValue(handle_, "AcquisitionFrameRate", fps);
    return ret == MV_OK;
}