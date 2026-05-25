/**
 * ESP32-S3 通用求解接口头文件
 * 隐藏 POSIX 依赖，提供简洁的求解 API
 */

#ifndef CUBE_SOLVER_ESP32_H
#define CUBE_SOLVER_ESP32_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

#include "solve.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 初始化求解器（可选）
 * 虽然表数据已经静态编译，但如果需要做其他初始化可调用此函数
 */
void cube_solver_init(void);

/**
 * 快速求解接口
 * @param facelets: 54 位魔方状态字符串（UUUU...BBBB）
 * @param result: 输出缓冲区，至少 128 字节，存储解法字符串
 * @return: 解法步数（>=0 成功，<0 表示错误代码）
 * 
 * 错误代码:
 *   -1: 颜色不正确
 *   -2: 棱块不正确
 *   -3: 棱块翻转错误
 *   -4: 角块不正确
 *   -5: 角块旋转错误
 *   -6: 奇偶校验错误
 *   -7: 无解（超过 22 步）
 *   -8: 求解超时
 */
int cube_solve(const char *facelets, char *result);

/**
 * 获取编译时间戳（调试用）
 */
const char* cube_build_info(void);

#ifdef __cplusplus
}
#endif

#endif // CUBE_SOLVER_ESP32_H
