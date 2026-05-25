#ifndef COLOR_DETECT_H
#define COLOR_DETECT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int16_t x;
    int16_t y;
} Point;

/**
 * @brief 根据 6 个顶点计算 18 个细分四边形
 * @param point_xy[6] 输入顶点 (按两个 3x3 面排列)
 * @param output_quads[18][4] 输出 18 个四边形坐标
 * @return 0 成功，-1 失败
 */
int get_2x3x3_quads(const Point point_xy[6], Point output_quads[18][4]);

/** 打印四边形坐标 (调试用) */
void print_2x3x3_quads(const Point output_quads[18][4]);

/* 颜色空间转换 */
void rgb888_to_hsv(uint8_t r, uint8_t g, uint8_t b, uint8_t *h, uint8_t *s, uint8_t *v);
// 功能: 声明 rgb565_bytes_to_rgb888 接口。
void rgb565_bytes_to_rgb888(uint8_t low, uint8_t high, uint8_t *r, uint8_t *g, uint8_t *b);
// 功能: 声明 rgb565_to_rgb888 接口。
void rgb565_to_rgb888(uint16_t rgb565, uint8_t *r, uint8_t *g, uint8_t *b);
// 功能: 声明 rgb565_to_hsv 接口。
void rgb565_to_hsv(uint16_t rgb565, uint8_t *h, uint8_t *s, uint8_t *v);
// 功能: 声明 hsv_to_rgb565 接口。
uint16_t hsv_to_rgb565(uint8_t h, uint8_t s, uint8_t v);

// 功能: 声明 set_rgb565_decode_method 接口。
void set_rgb565_decode_method(int method);
// 功能: 声明 get_rgb565_decode_method 接口。
int get_rgb565_decode_method();

/** 计算两个 HSV 颜色之间的距离 (加权欧氏距离) */
uint16_t color_distance_hsv(uint8_t h1, uint8_t s1, uint8_t h2, uint8_t s2);
// 功能: 声明 is_similar_hsv 接口。
bool is_similar_hsv(uint8_t h1, uint8_t s1, uint8_t h2, uint8_t s2, uint16_t max_distance);

/**
 * @brief 从四边形区域内提取主色 (RGB565 图像)
 * @param quad 四边形四个顶点 (顺时针或逆时针)
 * @param img_rgb565 RGB565 图像缓冲区 (2 字节/像素，高字节在前)
 * @param width,height 图像尺寸
 * @param h,s,v 输出主色的 HSV 值
 * @param dominant_percentage 输出主色像素占比
 * @param avg_mode true=平均值模式, false=直方图模式
 */
void extract_dominant_color_from_quad_rgb565(
    Point quad[4],
     const uint8_t *img_rgb565,
    int width,
    int height,
    uint8_t *h,
    uint8_t *s,
    uint8_t *v,
    uint8_t *dominant_percentage,
    bool avg_mode
);

/**
 * @brief 批量检测 18 个色块
 * @param point_xy[6] 6 个标定点
 * @param img_rgb565 RGB565 图像缓冲区 (2 字节/像素，高字节在前)
 * @param width,height 图像尺寸
 * @param hsv_color[18][3] 输出 HSV 值
 * @param dominant_percentage[18] 输出置信度
 * @param output_quads[18][4] 输出四边形坐标 (可用于前端绘制)
 * @return 0 成功，-1 透视分割失败
 */
int detect_colors_from_rgb565(
    const Point point_xy[6],
    const uint8_t *img_rgb565,
    int width,
    int height,
    uint8_t hsv_color[18][3],
    uint8_t dominant_percentage[18],
    Point output_quads[18][4]
);

/**
 * @brief 基于 54 个色块的 H,S 值进行 6 面聚类
 * @param hsv_color[54][2] 输入 H,S 值
 * @param cube_str[55] 输出 54 个面字母 ('U','R','F','D','L','B')，以 '\0' 结尾
 * @return 未分配色块数量 (理想为 0)
 */
int color_detect(const uint8_t hsv_color[54][2], char cube_str[55]);

/** 将面字母转换为颜色字母 (U->W, R->R, F->G, D->Y, L->O, B->B) */
char face_to_color_letter(char face_letter);

/** 基于硬编码阈值猜测颜色字母 */
char guess_color_letter(uint8_t h, uint8_t s, uint8_t v);

#ifdef __cplusplus
}
#endif

#endif
