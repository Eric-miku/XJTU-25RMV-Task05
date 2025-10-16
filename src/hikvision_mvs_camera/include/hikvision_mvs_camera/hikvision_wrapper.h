#ifndef HIKVISION_MVS_CAMERA_HIKVISION_WRAPPER_H
#define HIKVISION_MVS_CAMERA_HIKVISION_WRAPPER_H

#include <MvCameraControl.h>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

class HikvisionWrapper {
public:
    HikvisionWrapper();
    ~HikvisionWrapper();

    bool init();
    bool deinit();
    
    bool startGrabbing();
    bool stopGrabbing();
    
    bool getOneFrameTimeout(uint8_t* outBuf, uint32_t bufSize, MV_FRAME_OUT_INFO_EX& frameInfo, uint32_t timeoutMs = 50);
    bool getImageBuffer(MV_FRAME_OUT_INFO_EX& frameInfo, unsigned char*& pImgBuf);
    bool getFrameBufSize(uint32_t& bufSize);
    // bool setFrameRate(float fps);
    bool setFrameRate(double fps);
    bool setPixelFormat(unsigned int pixel_format);
    bool setExposureTime(double exposure_time_us); // 单位微秒
    bool setGain(double gain);

private:
    void* handle_;
    bool initialized_;
    
    bool enumDevices();
    bool openDevice();
    bool configureDevice();
};

#endif // HIKVISION_MVS_CAMERA_HIKVISION_WRAPPER_H