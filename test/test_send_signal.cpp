#include <iostream>
#include <thread>
#include <chrono>
#include "serialport/SerialPort.h"
#include "global/Struct.hpp"

int main() {
    // 实例化 SerialPort 对象，它会自动调用 init() 打开串口
    SerialPort serial;

    // 构造视觉像素误差数据
    VisionData vd;
    vd.yaw_error = 100.0f;
    vd.target_status = 1;

    std::cout << "Starting to send yaw_error=100 px to MCU..." << std::endl;

    // 循环发送，方便下位机观察或抓包
    // 如果只需要发送一次，去掉循环即可
    while (true) {
        serial.send(vd);
        std::cout << "Sent yaw_error = " << vd.yaw_error << " px" << std::endl;
        
        // 适当延时，避免发送过快
        std::this_thread::sleep_for(std::chrono::milliseconds(3000));
    }

    return 0;
}
