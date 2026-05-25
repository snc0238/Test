/**
 * ESP32-S3 求解器简化实现
 * 去除 POSIX 依赖，保留核心求解逻辑
 */

#include "cube_solver_esp32.h"

static bool initialized = false;

// 功能: cube_solver_init。
void cube_solver_init(void) {
    // 标记已初始化
    // 所有表数据已静态编译，不需要动态初始化
    initialized = true;
}

// 功能: cube_build_info。
const char* cube_build_info(void) {
    return "Cube Solver for ESP32-S3 | Built: " __DATE__ " " __TIME__;
}

// 功能: cube_solve。
int cube_solve(const char *facelets, char *result) {
    if (!initialized) {
        cube_solver_init();
    }
    
    if (!facelets || !result) {
        return -1;
    }
    
    memset(result, 0, 128);
    
    // 调用核心求解器
    int length = solve(facelets, result);
    
    return length;
}
