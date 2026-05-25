#ifndef TEST1F_CUBE_CONTROL_H
#define TEST1F_CUBE_CONTROL_H

#include <Arduino.h>

// 这一层是 test1f 的“动作桥接层”。
// 职责：
// 1. 按 control.txt 定义的顺序，组织 12 个机械原语；
// 2. 在原语基础上实现 U/D/F/L/R/B 与 2、' 等标准魔方动作；
// 3. 对主程序提供统一的字符串执行入口。
//
// 注意：
// - 这里不处理驱动器协议细节，那属于 v33_robot.cpp；
// - 这里也不处理求解算法，那属于 cube_solver_esp32 / solve.c；
// - 交接时如果“动作顺序不对”，优先从本层排查。

bool control_begin();
// 功能: 声明 control_run_init 接口。
void control_run_init();
// 功能: 声明 control_reset_state 接口。
void control_reset_state();
// 功能: 声明 control_execute_token 接口。
bool control_execute_token(const char* token);
// 功能: 声明 control_execute_sequence 接口。
bool control_execute_sequence(const char* sequence);
// 功能: 声明 control_print_help 接口。
void control_print_help(Stream& out);

#endif
