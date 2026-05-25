/**
 * @file color_detect.c
 * @brief 魔方颜色识别核心算法
 *
 * 功能：
 * - 根据 6 个顶点通过透视变换将两个 3x3 面分割为 18 个小四边形
 * - 在多边形内部提取主色（HSV 直方图 + 投票）
 * - RGB565 ↔ HSV 转换
 * - 基于 54 个色块的 H/S 进行 6 面聚类
 */

#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <Arduino.h>

#include "color_detect.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 像素采样率：1=全部像素, 2=每2个像素取1个, 4=每4个像素取1个
#ifndef COLOR_DETECT_PIXEL_SAMPLE_RATE
#define COLOR_DETECT_PIXEL_SAMPLE_RATE 4
#endif

// Set to 1 to print sampled RGB565 values during quad extraction.
#ifndef COLOR_DEBUG_RGB565
#define COLOR_DEBUG_RGB565 0
#endif

// 快速RGB565到HSV转换（内联函数，直接计算）
static inline void fast_rgb565_to_hsv(uint16_t rgb565, uint8_t *h, uint8_t *s, uint8_t *v) {
    // 从RGB565提取分量
    uint8_t r5 = (uint8_t)((rgb565 >> 11) & 0x1F);
    uint8_t g6 = (uint8_t)((rgb565 >> 5) & 0x3F);
    uint8_t b5 = (uint8_t)(rgb565 & 0x1F);
    
    // 转换到RGB888（使用位移优化，避免除法）
    uint8_t r = (uint8_t)(((uint16_t)r5 * 255 + 15) / 31);
    uint8_t g = (uint8_t)(((uint16_t)g6 * 255 + 31) / 63);
    uint8_t b = (uint8_t)(((uint16_t)b5 * 255 + 15) / 31);
    
    // 计算HSV
    uint8_t max = r > g ? (r > b ? r : b) : (g > b ? g : b);
    uint8_t min = r < g ? (r < b ? r : b) : (g < b ? g : b);
    
    *v = max;
    if (max == 0) {
        *s = 0;
        *h = 0;
        return;
    }
    
    // 优化计算s：避免乘法，使用位移
    *s = (uint8_t)((255U * (uint16_t)(max - min)) / max);
    if (max == min) {
        *h = 0;
        return;
    }
    
    int delta = max - min;
    int h_val;
    
    if (max == r) {
        h_val = 60 * (g - b) / delta;
    } else if (max == g) {
        h_val = 60 * (b - r) / delta + 120;
    } else {
        h_val = 60 * (r - g) / delta + 240;
    }
    
    if (h_val < 0) {
        h_val += 360;
    }
    *h = (uint8_t)(h_val / 2);  // 映射到 0~179
}

/*===========================================================================*/
/* 内部辅助函数                                                              */
/*===========================================================================*/

/**
 * @brief 高斯消元法求解线性方程组 A * x = b
 * @param n 方程阶数 (最大 8)
 * @param A 系数矩阵 (n x n)，会被修改
 * @param b 常数向量，会被修改
 * @param x 解向量输出
 * @return 0 成功，-1 矩阵奇异
 */
static int gaussian_elimination(int n, float A[][8], float b[], float x[]) {
    for (int k = 0; k < n; k++) {
        // 选主元
        int p = k;
        float max_val = fabsf(A[k][k]);
        for (int i = k + 1; i < n; i++) {
            if (fabsf(A[i][k]) > max_val) {
                max_val = fabsf(A[i][k]);
                p = i;
            }
        }

        if (fabsf(max_val) < 1e-10f) {
            return -1;  // 奇异矩阵
        }

        // 交换行
        if (p != k) {
            for (int j = k; j < n; j++) {
                float temp = A[k][j];
                A[k][j] = A[p][j];
                A[p][j] = temp;
            }
            float temp_b = b[k];
            b[k] = b[p];
            b[p] = temp_b;
        }

        // 消元
        for (int i = k + 1; i < n; i++) {
            float factor = A[i][k] / A[k][k];
            for (int j = k; j < n; j++) {
                A[i][j] -= factor * A[k][j];
            }
            b[i] -= factor * b[k];
        }
    }

    // 回代
    x[n - 1] = b[n - 1] / A[n - 1][n - 1];
    for (int i = n - 2; i >= 0; i--) {
        float sum = b[i];
        for (int j = i + 1; j < n; j++) {
            sum -= A[i][j] * x[j];
        }
        x[i] = sum / A[i][i];
    }
    return 0;
}

/**
 * @brief 对交点数组进行排序（冒泡）
 */
static void sort_intersects(int *values, int count) {
    for (int i = 0; i < count - 1; i++) {
        for (int j = i + 1; j < count; j++) {
            if (values[i] > values[j]) {
                int temp = values[i];
                values[i] = values[j];
                values[j] = temp;
            }
        }
    }
}

/*===========================================================================*/
/* 透视分割：6 个顶点 -> 18 个小四边形                                        */
/*===========================================================================*/

/**
 * @brief 根据 6 个顶点计算 18 个细分四边形
 * @param point_xy[6] 输入顶点 (按两个 3x3 面排列)
 * @param output_quads[18][4] 输出 18 个四边形坐标
 * @return 0 成功，-1 矩阵求解失败
 */
int get_2x3x3_quads(const Point point_xy[6], Point output_quads[18][4]) {
    unsigned long start_time = millis();
    
    // 两个大四边形 (左上、右上)
    Point quads[2][4] = {
        {
            {point_xy[0].x, point_xy[0].y},
            {point_xy[1].x, point_xy[1].y},
            {point_xy[4].x, point_xy[4].y},
            {point_xy[3].x, point_xy[3].y}
        },
        {
            {point_xy[1].x, point_xy[1].y},
            {point_xy[2].x, point_xy[2].y},
            {point_xy[5].x, point_xy[5].y},
            {point_xy[4].x, point_xy[4].y}
        }
    };
    const int divisions = 3;
    const int grid_size = divisions + 1;  // 4x4 网格

    for (int quad_index = 0; quad_index < 2; quad_index++) {
        Point A = quads[quad_index][0];
        Point B = quads[quad_index][1];
        Point C = quads[quad_index][2];
        Point D = quads[quad_index][3];

        // 构建 8x8 透视变换矩阵 H (3x3，自由度为8)
        float coefA[8][8] = {0};
        float b[8] = {0};

        // 四个角点的对应关系
        // A (0,0) -> 图像坐标 A
        coefA[0][2] = 1; b[0] = (float)A.x;
        coefA[1][5] = 1; b[1] = (float)A.y;

        // B (1,0) -> 图像坐标 B
        coefA[2][0] = 1; coefA[2][2] = 1; coefA[2][6] = -(float)B.x; b[2] = (float)B.x;
        coefA[3][3] = 1; coefA[3][5] = 1; coefA[3][6] = -(float)B.y; b[3] = (float)B.y;

        // C (1,1) -> 图像坐标 C
        coefA[4][0] = 1; coefA[4][1] = 1; coefA[4][2] = 1;
        coefA[4][6] = -(float)C.x; coefA[4][7] = -(float)C.x; b[4] = (float)C.x;
        coefA[5][3] = 1; coefA[5][4] = 1; coefA[5][5] = 1;
        coefA[5][6] = -(float)C.y; coefA[5][7] = -(float)C.y; b[5] = (float)C.y;

        // D (0,1) -> 图像坐标 D
        coefA[6][1] = 1; coefA[6][2] = 1; coefA[6][7] = -(float)D.x; b[6] = (float)D.x;
        coefA[7][4] = 1; coefA[7][5] = 1; coefA[7][7] = -(float)D.y; b[7] = (float)D.y;

        float H[8];
        if (gaussian_elimination(8, coefA, b, H) != 0) {
            return -1;
        }

        // 生成 4x4 网格点
        Point grid[4][4];
        for (int i = 0; i < grid_size; i++) {
            float t = (float)i / divisions;  // 垂直方向参数 (0~1)
            for (int j = 0; j < grid_size; j++) {
                float s = (float)j / divisions;  // 水平方向参数
                float w = H[6] * s + H[7] * t + 1.0f;
                float px = (H[0] * s + H[1] * t + H[2]) / w + 0.5f;
                float py = (H[3] * s + H[4] * t + H[5]) / w + 0.5f;
                grid[i][j] = (Point){(int16_t)px, (int16_t)py};
            }
        }

        // 将网格细分为 9 个小四边形
        for (int i = 0; i < divisions; i++) {
            for (int j = 0; j < divisions; j++) {
                int index = quad_index * 9 + i * 3 + j;
                output_quads[index][0] = grid[i][j];
                output_quads[index][1] = grid[i][j + 1];
                output_quads[index][2] = grid[i + 1][j + 1];
                output_quads[index][3] = grid[i + 1][j];
            }
        }
    }
    
    unsigned long elapsed_time = millis() - start_time;
    printf("[耗时] get_2x3x3_quads: %lu ms\n", elapsed_time);
    
    return 0;
}

/*===========================================================================*/
/* 颜色空间转换                                                              */
/*===========================================================================*/

void rgb888_to_hsv(uint8_t r, uint8_t g, uint8_t b, uint8_t *h, uint8_t *s, uint8_t *v) {
    uint8_t max = r > g ? (r > b ? r : b) : (g > b ? g : b);
    uint8_t min = r < g ? (r < b ? r : b) : (g < b ? g : b);

    *v = max;
    if (max == 0) {
        *s = 0;
        *h = 0;
        return;
    }

    *s = (uint8_t)(255U * (uint16_t)(max - min) / max);
    if (max == min) {
        *h = 0;
        return;
    }

    int delta = max - min;
    int h_val;

    if (max == r) {
        h_val = 60 * (g - b) / delta;
    } else if (max == g) {
        h_val = 60 * (b - r) / delta + 120;
    } else {
        h_val = 60 * (r - g) / delta + 240;
    }

    if (h_val < 0) {
        h_val += 360;
    }
    *h = (uint8_t)(h_val / 2);  // 映射到 0~179
}

// 功能: rgb565_bytes_to_rgb888。
void rgb565_bytes_to_rgb888(uint8_t low, uint8_t high, uint8_t *r, uint8_t *g, uint8_t *b) {
    uint8_t r5 = (uint8_t)((high >> 3) & 0x1F);
    uint8_t g6 = (uint8_t)(((high & 0x07) << 3) | ((low >> 5) & 0x07));
    uint8_t b5 = (uint8_t)(low & 0x1F);

    *r = (uint8_t)((r5 * 255 + 15) / 31);
    *g = (uint8_t)((g6 * 255 + 31) / 63);
    *b = (uint8_t)((b5 * 255 + 15) / 31);
}

static int s_rgb565_decode_method = 0;

// 功能: set_rgb565_decode_method。
void set_rgb565_decode_method(int method) {
    if (method < 0) method = 0;
    if (method > 3) method = 3;
    s_rgb565_decode_method = method;
}

// 功能: get_rgb565_decode_method。
int get_rgb565_decode_method() {
    return s_rgb565_decode_method;
}

// 功能: decode_rgb565_candidate。
static void decode_rgb565_candidate(uint8_t low, uint8_t high, int method, uint8_t *r, uint8_t *g, uint8_t *b) {
    uint8_t rr = 0;
    uint8_t gg = 0;
    uint8_t bb = 0;

    switch (method) {
        case 0:
            rgb565_bytes_to_rgb888(low, high, &rr, &gg, &bb);
            break;
        case 1:
            rgb565_bytes_to_rgb888(high, low, &rr, &gg, &bb);
            break;
        case 2:
            rgb565_bytes_to_rgb888(low, high, &rr, &gg, &bb);
            {
                uint8_t t = rr;
                rr = bb;
                bb = t;
            }
            break;
        default:
            rgb565_bytes_to_rgb888(high, low, &rr, &gg, &bb);
            {
                uint8_t t = rr;
                rr = bb;
                bb = t;
            }
            break;
    }

    *r = rr;
    *g = gg;
    *b = bb;
}

// 功能: rgb565_to_rgb888。
void rgb565_to_rgb888(uint16_t rgb565, uint8_t *r, uint8_t *g, uint8_t *b) {
    uint8_t low = (uint8_t)(rgb565 & 0xFF);
    uint8_t high = (uint8_t)((rgb565 >> 8) & 0xFF);
    rgb565_bytes_to_rgb888(low, high, r, g, b);
}

// 功能: rgb565_to_hsv。
void rgb565_to_hsv(uint16_t rgb565, uint8_t *h, uint8_t *s, uint8_t *v) {
    uint8_t r, g, b;
    rgb565_to_rgb888(rgb565, &r, &g, &b);
    rgb888_to_hsv(r, g, b, h, s, v);
}

// 功能: hsv_to_rgb565。
uint16_t hsv_to_rgb565(uint8_t h, uint8_t s, uint8_t v) {
    if (s == 0) {
        uint8_t gray5 = (uint8_t)((v * 31 + 127) / 255);
        uint8_t gray6 = (uint8_t)((v * 63 + 127) / 255);
        return (uint16_t)((gray5 << 11) | (gray6 << 5) | gray5);
    }

    uint16_t hue = (uint16_t)h * 2;
    uint8_t region = hue / 60;
    uint16_t remainder = (hue - region * 60U) * 255U / 60U;

    uint16_t p = (uint16_t)v * (255U - s) / 255U;
    uint16_t q = (uint16_t)v * (255U - (uint16_t)s * remainder / 255U) / 255U;
    uint16_t t = (uint16_t)v * (255U - (uint16_t)s * (255U - remainder) / 255U) / 255U;

    uint8_t r, g, b;
    switch (region % 6U) {
        case 0: r = v; g = (uint8_t)t; b = (uint8_t)p; break;
        case 1: r = (uint8_t)q; g = v; b = (uint8_t)p; break;
        case 2: r = (uint8_t)p; g = v; b = (uint8_t)t; break;
        case 3: r = (uint8_t)p; g = (uint8_t)q; b = v; break;
        case 4: r = (uint8_t)t; g = (uint8_t)p; b = v; break;
        default: r = v; g = (uint8_t)p; b = (uint8_t)q; break;
    }

    uint16_t r5 = (uint16_t)(r * 31U + 127U) / 255U;
    uint16_t g6 = (uint16_t)(g * 63U + 127U) / 255U;
    uint16_t b5 = (uint16_t)(b * 31U + 127U) / 255U;
    return (uint16_t)((r5 << 11) | (g6 << 5) | b5);
}

// 功能: color_distance_hsv。
uint16_t color_distance_hsv(uint8_t h1, uint8_t s1, uint8_t h2, uint8_t s2) {
    int dh = abs((int)h1 - (int)h2);
    if (dh > 90) dh = 180 - dh;
    int ds = abs((int)s1 - (int)s2);
    return (uint16_t)(dh * dh * 4 + ds * ds);
}

// 功能: is_similar_hsv。
bool is_similar_hsv(uint8_t h1, uint8_t s1, uint8_t h2, uint8_t s2, uint16_t max_distance) {
    return color_distance_hsv(h1, s1, h2, s2) <= max_distance;
}

/*===========================================================================*/
/* 四边形内部主色提取 (HSV 直方图 + 投票)                                    */
/*===========================================================================*/

/**
 * @brief 从四边形区域内提取主色 (RGB565 图像)
 * @param quad 四边形四个顶点 (顺时针或逆时针)
 * @param img RGB565 图像缓冲区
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
) {
    unsigned long start_time = millis();
    
    enum { H_BINS = 60, S_BINS = 8 };
    int hist[H_BINS][S_BINS] = {0};
    int total_pixels = 0;
    uint32_t sum_r = 0, sum_g = 0, sum_b = 0, sum_v = 0;
    int debug_printed = 0;

    // 计算四边形包围盒
    int min_x = width, max_x = 0, min_y = height, max_y = 0;
    for (int i = 0; i < 4; i++) {
        if (quad[i].x < min_x) min_x = quad[i].x;
        if (quad[i].x > max_x) max_x = quad[i].x;
        if (quad[i].y < min_y) min_y = quad[i].y;
        if (quad[i].y > max_y) max_y = quad[i].y;
    }
    if (min_x < 0) min_x = 0;
    if (max_x >= width) max_x = width - 1;
    if (min_y < 0) min_y = 0;
    if (max_y >= height) max_y = height - 1;

    // 扫描线填充
    for (int y = min_y; y <= max_y; y++) {
        int x_intersects[8];
        int intersect_count = 0;

        // 计算当前扫描线与四边形的交点
        for (int i = 0; i < 4; i++) {
            int j = (i + 1) % 4;
            int y1 = quad[i].y;
            int y2 = quad[j].y;

            if ((y1 <= y && y <= y2) || (y2 <= y && y <= y1)) {
                if (y1 == y2) {
                    // 水平边，直接加入两端点
                    if (intersect_count <= 6) {
                        x_intersects[intersect_count++] = quad[i].x;
                        x_intersects[intersect_count++] = quad[j].x;
                    }
                } else if (intersect_count <= 7) {
                    float x = quad[i].x + (float)(quad[j].x - quad[i].x) * (float)(y - y1) / (float)(y2 - y1);
                    x_intersects[intersect_count++] = (int)(x + 0.5f);
                }
            }
        }

        if (intersect_count < 2) continue;
        sort_intersects(x_intersects, intersect_count);

        // 逐对交点填充像素（带采样）
        for (int i = 0; i + 1 < intersect_count; i += 2) {
            int start_x = x_intersects[i];
            int end_x = x_intersects[i + 1];
            if (start_x < 0) start_x = 0;
            if (end_x >= width) end_x = width - 1;

            // 像素采样：每隔SAMPLE_RATE个像素处理一个
            const int sample_rate = COLOR_DETECT_PIXEL_SAMPLE_RATE;
            int pixel_counter = 0;
            
            for (int x = start_x; x <= end_x; x++) {
                pixel_counter++;
                if (pixel_counter % sample_rate != 0) continue;
                
                int pixel_index = y * width + x;
                int byte_index = pixel_index * 2;
                uint8_t high = img_rgb565[byte_index];
                uint8_t low = img_rgb565[byte_index + 1];
                uint16_t pixel = (uint16_t)(((uint16_t)high << 8) | low);

                // 提取RGB分量用于平均模式
                uint8_t r5 = (uint8_t)((pixel >> 11) & 0x1F);
                uint8_t g6 = (uint8_t)((pixel >> 5) & 0x3F);
                uint8_t b5 = (uint8_t)(pixel & 0x1F);
                uint8_t r_approx = (uint8_t)(((uint16_t)r5 * 255 + 15) / 31);
                uint8_t g_approx = (uint8_t)(((uint16_t)g6 * 255 + 31) / 63);
                uint8_t b_approx = (uint8_t)(((uint16_t)b5 * 255 + 15) / 31);

                if (COLOR_DEBUG_RGB565 && debug_printed < 30) {
                    printf("RGB565 pixel[%d,%d] = 0x%04X\n", x, y, pixel);
                    debug_printed++;
                    if (debug_printed == 30) {
                        printf("RGB565 print limit reached for this quad.\n");
                    }
                }

                // 使用快速RGB565到HSV转换
                uint8_t h_val, s_val, v_val;
                fast_rgb565_to_hsv(pixel, &h_val, &s_val, &v_val);

                if (avg_mode) {
                    sum_r += r_approx;
                    sum_g += g_approx;
                    sum_b += b_approx;
                    sum_v += v_val;
                } else {
                    int h_bin = (h_val * H_BINS) / 180;
                    int s_bin = (s_val * S_BINS) / 256;
                    if (h_bin >= H_BINS) h_bin = H_BINS - 1;
                    if (s_bin >= S_BINS) s_bin = S_BINS - 1;
                    hist[h_bin][s_bin]++;
                    sum_v += v_val;
                }
                total_pixels++;
            }
        }
    }

    if (total_pixels == 0) {
        *h = *s = *v = *dominant_percentage = 0;
        return;
    }

    *v = (uint8_t)(sum_v / total_pixels);

    if (avg_mode) {
        sum_r /= total_pixels;
        sum_g /= total_pixels;
        sum_b /= total_pixels;
        *dominant_percentage = 100;
        rgb888_to_hsv((uint8_t)sum_r, (uint8_t)sum_g, (uint8_t)sum_b, h, s, v);
        return;
    }

    // 寻找前几个主要 bin (最多4个，累计超过 1/3 像素即停止)
    // 优化：使用计数排序的思想，只遍历一次找出最大的4个
    int top_values[4] = {0}, top_h[4] = {0}, top_s[4] = {0};
    int found = 0, cumulative = 0;
    int threshold = total_pixels / 3;

    for (int k = 0; k < 4; k++) {
        int max_val = 0, max_h = 0, max_s = 0;
        for (int i = 0; i < H_BINS; i++) {
            for (int j = 0; j < S_BINS; j++) {
                if (hist[i][j] > max_val) {
                    max_val = hist[i][j];
                    max_h = i;
                    max_s = j;
                }
            }
        }
        if (max_val == 0) break;
        top_values[found] = max_val;
        top_h[found] = max_h;
        top_s[found] = max_s;
        cumulative += max_val;
        found++;
        if (cumulative >= threshold) break;
        hist[max_h][max_s] = 0;  // 移除已选中的 bin
    }

    *dominant_percentage = (uint8_t)(cumulative * 100 / total_pixels);

    // 加权平均主色
    int total_weight = 0, weighted_h = 0, weighted_s = 0;
    for (int i = 0; i < found; i++) {
        total_weight += top_values[i];
        weighted_h += top_h[i] * top_values[i];
        weighted_s += top_s[i] * top_values[i];
    }

    if (total_weight > 0) {
        *h = (uint8_t)((weighted_h * 180 + total_weight * H_BINS / 2) / (total_weight * H_BINS));
        *s = (uint8_t)((weighted_s * 256 + total_weight * S_BINS / 2) / (total_weight * S_BINS));
    } else {
        *h = *s = 0;
    }
    
    unsigned long elapsed_time = millis() - start_time;
    
    // 只在第一次调用时打印详细信息，避免输出过多
    static int call_count = 0;
    static unsigned long total_time = 0;
    static int total_pixels_all = 0;
    
    call_count++;
    total_time += elapsed_time;
    total_pixels_all += total_pixels;
    
    if (call_count == 18) {
        printf("[耗时] extract_dominant_color_from_quad_rgb565 (18次平均): %lu ms/块 (采样率1/%d, 总像素: %d, 平均像素: %d)\n", 
              total_time / 18, COLOR_DETECT_PIXEL_SAMPLE_RATE, total_pixels_all, total_pixels_all / 18);
        call_count = 0;
        total_time = 0;
        total_pixels_all = 0;
    }
}

/*===========================================================================*/
/* 批量检测 18 个色块                                                        */
/*===========================================================================*/

int detect_colors_from_rgb565(
    const Point point_xy[6],
    const uint8_t *img_rgb565,
    int width,
    int height,
    uint8_t hsv_color[18][3],
    uint8_t dominant_percentage[18],
    Point output_quads[18][4]
) {
    unsigned long start_time = millis();
    
    if (get_2x3x3_quads(point_xy, output_quads) != 0) {
        return -1;
    }

    for (int i = 0; i < 18; i++) {
        extract_dominant_color_from_quad_rgb565(
            output_quads[i],
            img_rgb565, width, height,
            &hsv_color[i][0],
            &hsv_color[i][1],
            &hsv_color[i][2],
            &dominant_percentage[i],
            false
        );
    }
    
    unsigned long elapsed_time = millis() - start_time;
    printf("[耗时] detect_colors_from_rgb565: %lu ms (18个色块)\n", elapsed_time);
    
    return 0;
}

/*===========================================================================*/
/* 聚类与最终分类                                                            */
/*===========================================================================*/

/**
 * @brief 基于 54 个色块的 H,S 值进行 6 面聚类
 * @param hsv_color[54][2] 输入 H,S 值
 * @param cube_str[55] 输出 54 个面字母 ('U','R','F','D','L','B')，以 '\0' 结尾
 * @return 未分配色块数量 (理想为 0)
 */
int color_detect(const uint8_t hsv_color[54][2], char cube_str[55]) {
    unsigned long start_time = millis();
    
    int index[54];
    for (int i = 0; i < 54; i++) index[i] = i;

    // 按饱和度升序排序 (低饱和度多为白色)
    for (int i = 0; i < 9; i++) {
        for (int j = 0; j < 54 - i - 1; j++) {
            if (hsv_color[index[j]][1] < hsv_color[index[j + 1]][1]) {
                int tmp = index[j];
                index[j] = index[j + 1];
                index[j + 1] = tmp;
            }
        }
    }

    // 找出白色中心块 (饱和度最低的 9 块中的中心块)
    int white_center_index = -1;
    for (int i = 45; i < 54; i++) {
        if (index[i] % 9 == 4) {
            white_center_index = index[i];
            break;
        }
    }
    if (white_center_index == -1) {
        printf("Error: Can not find white center\n");
        return 54;
    }

    // 其余 5 个中心块索引
    int center_indices[5];
    int center_count = 0;
    for (int i = 0; i < 6; i++) {
        int idx = i * 9 + 4;
        if (idx != white_center_index) {
            center_indices[center_count++] = idx;
        }
    }

    // 初始化中心色相 (0~360)
    float h_center[5];
    for (int i = 0; i < 5; i++) {
        h_center[i] = hsv_color[center_indices[i]][0] * 2.0f;
    }

    int groups[5][45] = {{0}};
    int group_sizes[5] = {0};
    const int MAX_LOOP = 10;

    for (int loop = 0; loop < MAX_LOOP; loop++) {
        memset(group_sizes, 0, sizeof(group_sizes));

        // 将前 45 个低饱和度色块分配到 5 个组
        for (int i = 0; i < 45; i++) {
            int point_idx = index[i];
            float h_val = hsv_color[point_idx][0] * 2.0f;

            float min_dist = FLT_MAX;
            int best_group = -1;
            for (int g = 0; g < 5; g++) {
                float diff = fabsf(h_val - h_center[g]);
                float dist = (diff > 180.0f) ? 360.0f - diff : diff;
                if (dist < min_dist) {
                    min_dist = dist;
                    best_group = g;
                }
            }
            groups[best_group][group_sizes[best_group]++] = point_idx;
        }

        // 处理溢出组 (超过 9 个色块)
        int free_points[45] = {0};
        int free_count = 0;

        for (int g = 0; g < 5; g++) {
            if (group_sizes[g] <= 9) continue;

            // 计算组内每个点到中心的角度距离
            float distances[45];
            for (int i = 0; i < group_sizes[g]; i++) {
                int idx = groups[g][i];
                float h_val = hsv_color[idx][0] * 2.0f;
                float diff = fabsf(h_val - h_center[g]);
                distances[i] = (diff > 180.0f) ? 360.0f - diff : diff;
            }

            int remove_count = group_sizes[g] - 9;
            while (remove_count-- > 0) {
                int farthest_idx = -1;
                float max_dist = -1.0f;
                for (int i = 0; i < group_sizes[g]; i++) {
                    if (groups[g][i] == center_indices[g]) continue;
                    if (distances[i] > max_dist) {
                        max_dist = distances[i];
                        farthest_idx = i;
                    }
                }
                if (farthest_idx == -1) break;

                free_points[free_count++] = groups[g][farthest_idx];
                // 移除该点
                for (int j = farthest_idx; j < group_sizes[g] - 1; j++) {
                    groups[g][j] = groups[g][j + 1];
                    distances[j] = distances[j + 1];
                }
                group_sizes[g]--;
            }
        }

        // 重新分配自由点
        for (int i = 0; i < free_count; i++) {
            int point_idx = free_points[i];
            float h_val = hsv_color[point_idx][0] * 2.0f;

            float min_dist = FLT_MAX;
            int best_group = -1;
            for (int g = 0; g < 5; g++) {
                if (group_sizes[g] >= 9) continue;
                float diff = fabsf(h_val - h_center[g]);
                float dist = (diff > 180.0f) ? 360.0f - diff : diff;
                if (dist < min_dist) {
                    min_dist = dist;
                    best_group = g;
                }
            }
            if (best_group != -1) {
                groups[best_group][group_sizes[best_group]++] = point_idx;
            }
        }

        // 更新中心 (平均角度)
        int center_changed = 0;
        for (int g = 0; g < 5; g++) {
            float sum_cos = 0.0f, sum_sin = 0.0f;
            for (int i = 0; i < group_sizes[g]; i++) {
                float angle = hsv_color[groups[g][i]][0] * (float)(M_PI / 90.0f);
                sum_cos += cosf(angle);
                sum_sin += sinf(angle);
            }
            float new_center = atan2f(sum_sin, sum_cos) * (180.0f / (float)M_PI);
            if (new_center < 0) new_center += 360.0f;

            if (fabsf(new_center - h_center[g]) > 1.0f) {
                center_changed = 1;
                h_center[g] = new_center;
            }
        }

        if (!center_changed) break;
    }

    // 构建结果字符串
    const char URFDLB[6] = {'U', 'R', 'F', 'D', 'L', 'B'};
    for (int i = 0; i < 54; i++) cube_str[i] = '?';
    cube_str[54] = '\0';

    int white_face = white_center_index / 9;
    for (int i = 45; i < 54; i++) {
        cube_str[index[i]] = URFDLB[white_face];
    }

    for (int g = 0; g < 5; g++) {
        int center_idx = center_indices[g];
        int face = center_idx / 9;
        for (int i = 0; i < group_sizes[g]; i++) {
            cube_str[groups[g][i]] = URFDLB[face];
        }
    }

    int errors = 0;
    for (int i = 0; i < 54; i++) {
        if (cube_str[i] == '?') errors++;
    }
    
    unsigned long elapsed_time = millis() - start_time;
    printf("[耗时] color_detect: %lu ms (54个色块聚类, errors=%d)\n", elapsed_time, errors);
    
    return errors;
}

/*===========================================================================*/
/* 辅助函数                                                                  */
/*===========================================================================*/

char face_to_color_letter(char face_letter) {
    switch (face_letter) {
        case 'U': return 'W';
        case 'R': return 'R';
        case 'F': return 'G';
        case 'D': return 'Y';
        case 'L': return 'O';
        case 'B': return 'B';
        default: return '?';
    }
}

/**
 * @brief 基于硬编码阈值猜测颜色字母 (快速但需针对具体光照调整)
 */
char guess_color_letter(uint8_t h, uint8_t s, uint8_t v) {
    if (s < 40) return 'W';                     // 白色
    if (h >= 174) return 'R';
    if (h <= 7) {
        if (h >= 5 && v >= 170) return 'O';
        return 'R';
    }
    if (h <= 16) return 'O';                    // 橙色
    if (h <= 50) return 'Y';                    // 黄色
    if (h <= 95) return 'G';                    // 绿色
    if (h <= 145) return 'B';                   // 蓝色
    return 'R';
}

// 功能: print_2x3x3_quads。
void print_2x3x3_quads(const Point output_quads[18][4]) {
    for (int i = 0; i < 18; i++) {
        printf("%d %d\n", output_quads[i][0].x, output_quads[i][0].y);
        printf("%d %d\n", output_quads[i][1].x, output_quads[i][1].y);
        printf("%d %d\n", output_quads[i][2].x, output_quads[i][2].y);
        printf("%d %d\n", output_quads[i][3].x, output_quads[i][3].y);
        printf("\n");
    }
}
