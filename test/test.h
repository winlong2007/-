#ifndef TEST_H
#define TEST_H

// 临时的 VisionData 结构定义，用于测试
// 实际项目中，这个结构应该从它被定义的头文件中包含
struct VisionData {
    float pitch_angle;
    float yaw_angle;
    int target_status; // 假设 target_status 是 int 或可以转换为 int 的类型
    // ... 可能还有其他成员
};

#endif // TEST_H
