#ifndef TEST1F_V33_ROBOT_H
#define TEST1F_V33_ROBOT_H

#include <Arduino.h>

// 这一层是从 V3.3.txt 抽出来的“底层执行接口”。
// 设计目标：
// 1. 尽量保留 V3.3 的驱动协议与单侧机械臂逻辑；
// 2. 不承担 control.txt 的动作映射职责；
// 3. 对外只暴露“初始化 / 手指开合 / 手臂旋转”这些基础能力。
//
// 调用约定：
// - 上层 control 层只应该调用本头文件声明的函数；
// - 如果后续要改驱动协议、PID、串口、耦合补偿，应优先修改 v33_robot.cpp；
// - 如果后续要改 ZC/YAO/U/R/F 等动作映射，应修改 cube_control.cpp，而不是这里。

// 仅初始化 V3.3 底层驱动与串口，不做 control 层动作映射。
bool v33_begin();

// 直接复用 V3.3 的手指初始化动作。
void v33_left_finger_init();
// 功能: 声明 v33_right_finger_init 接口。
void v33_right_finger_init();

// grip=true 表示夹紧，grip=false 表示松开。
void v33_left_finger(bool grip);
// 功能: 声明 v33_right_finger 接口。
void v33_right_finger(bool grip);

// anticlockwise=true 表示逻辑逆时针，false 表示逻辑顺时针。
void v33_left_arm_rotate(bool anticlockwise, float angle,
                         uint16_t speed = 200, uint8_t accel = 100);
void v33_right_arm_rotate(bool anticlockwise, float angle,
                          uint16_t speed = 200, uint8_t accel = 100);

// 输出底层通信诊断（含每个驱动的通信/使能状态）。
void v33_print_diag();

// 当前左右侧底层链路是否在线。
bool v33_left_online();
// 功能: 声明 v33_right_online 接口。
bool v33_right_online();

#endif
