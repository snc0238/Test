/*
 * 魔方视觉识别调试工具 - ESP32-S3 + OV3660
 * 功能：
 * - 通过 Web 界面标定 6 个顶点，透视分割出 18 个色块
 * - 实时显示 HSV 值和识别结果
 * - 支持分三组采集 UR/FD/LB 共 54 个色块
 * - 提供摄像头参数（亮度、对比度、曝光等）在线调节
 */

#ifndef ESP32_CAM_AS_MODULE
#define ESP32_CAM_AS_MODULE 0
#endif

#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <WebSocketsServer.h>

#include "esp_camera.h"
#include "img_converters.h"

#include "color_detect.h"
#include "index_html.h"

#include "../log_config.h"

#if ESP32_CAM_AS_MODULE
// 由主控程序提供：执行中层转体命令（例如 "exec ZC YA"）。
bool integration_execute_motion_sequence(const char *cmd);
// 由主控程序提供：处理识别后的 54 位状态（求解+执行）。
bool integration_handle_cube54_result(const char *cube54);
#endif

// ---------- 摄像头引脚定义 (ESP32-S3 + OV3660 常见接线) ----------
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5

#define Y2_GPIO_NUM     11
#define Y3_GPIO_NUM     9
#define Y4_GPIO_NUM     8
#define Y5_GPIO_NUM     10
#define Y6_GPIO_NUM     12
#define Y7_GPIO_NUM     18
#define Y8_GPIO_NUM     17
#define Y9_GPIO_NUM     16

#define VSYNC_GPIO_NUM  6
#define HREF_GPIO_NUM   7
#define PCLK_GPIO_NUM   13

// ---------- 配置常量 ----------
static const char *kWifiSsid = "MyComputer";
static const char *kWifiPassword = "password***";
static const uint32_t kWifiConnectTimeoutMs = 20000;
static const uint8_t kHttpPort = 80;
static const uint16_t kWsPort = 81;
static const framesize_t kFrameSize = FRAMESIZE_QVGA;  // 320x240
static const uint32_t kPreviewIntervalMs = 250;
static const uint8_t kJpegQuality = 16;
static const uint16_t kRestoreStepDelayMs = 40;
static const char *kRestoreRotateCmd = "exec ZC YA";

// 默认标定点 (在 320x240 下的初始位置)
static const Point kDefaultPoints[6] = {
    {52, 184}, {143, 174}, {245, 164},
    {68, 82},  {155, 72},  {260, 62}
};

// 三组采集对应的 54 个全局索引映射
static const char *kGroupNames[3] = {"UR", "FD", "LB"};
static const uint8_t kGroupCubeIndices[3][18] = {
    // 第一次 (UR): 第1面左上起始(不变); 第2面左下起始列优先
    {0, 1, 2, 3, 4, 5, 6, 7, 8, 11, 14, 17, 10, 13, 16, 9, 12, 15},
    // 第二次 (FD): 第1/2面均左下起始列优先
    {20, 23, 26, 19, 22, 25, 18, 21, 24, 29, 32, 35, 28, 31, 34, 27, 30, 33},
    // 第三次 (LB): 第1/2面均右下起始行优先
    {44, 43, 42, 41, 40, 39, 38, 37, 36, 53, 52, 51, 50, 49, 48, 47, 46, 45}
};

// ---------- 全局变量 ----------
WebServer server(kHttpPort);
WebSocketsServer webSocket = WebSocketsServer(kWsPort);
Preferences preferences;

Point gPoints[6];                       // 当前标定点
Point gLastQuads[18][4];                // 最近一次分割出的 18 个小四边形
char gCubeColors[55];                   // 54 个色块的直接识别颜色字母
char gFinalCubeResult[55];              // 按中心块映射后的最终结果 (URFDLB)
uint8_t gLastDetectHsv[18][3];          // 最近 18 个色块的 HSV
uint8_t gLastDetectConfidence[18];      // 置信度
uint8_t gLastDetectCubeIndex[18];       // 每个色块对应的全局索引
char gLastDetectLetters[18];            // 每个色块的颜色字母
char gLastGroup[8] = "--";              // 当前采集组名称
uint8_t gCaptureMask = 0;               // 已采集组掩码 (bit0=UR, bit1=FD, bit2=LB)
bool gHasDetection = false;             // 是否有有效的检测数据
uint16_t gFrameWidth = 320;                                                                                                                        
uint16_t gFrameHeight = 240;
uint8_t gConnectedClients = 0;
unsigned long gLastPreviewAt = 0;
// 识别计时：从本轮首组采集开始，到 54 块结果产出结束。
uint32_t gDetectStartMs = 0;
uint32_t gDetectElapsedMs = 0;
bool gDetectTimingActive = false;

// 摄像头参数结构体（可在 Web 端调节）
struct CameraParams {
    int brightness = 0;      // -2..2
    int contrast = 1;        // -2..2
    int saturation = 0;      // -2..2
    int exposure = 300;      // 手动曝光值 (0~1200)
    int gain = 0;            // 手动增益 (0~30)
    bool awb = true;        // 自动白平衡
    bool aec = false;        // 自动曝光
} gCameraParams;

// ---------- 函数声明 ----------
void applyCameraParams();
String buildStateJson(const char *type, const String &message);
void broadcastState(const char *type, const String &message);
void sendStateToClient(uint8_t clientNum, const char *type, const String &message);
bool analyzeFrame(const uint8_t *cubeIndexMap, const char *groupLabel, bool storeCube, String &message);
void emitControlCommand(const char *cmd);
bool captureGroupForRestore(int groupIndex, String &message);
bool runStartRestoreFlow(String &message);
bool startStationWifi();
bool calibrateRgb565WithJpeg(String &message);
void rebuildFinalCubeResult();
void resetCubeBuffers();

// 功能: decodeRgb565Candidate。
static void decodeRgb565Candidate(uint8_t low, uint8_t high, int method, uint8_t &r, uint8_t &g, uint8_t &b) {
    uint8_t rr = 0;
    uint8_t gg = 0;
    uint8_t bb = 0;

    switch (method) {
        case 0:  // 低字节在前 (OV3660 RGB565)
            rgb565_bytes_to_rgb888(low, high, &rr, &gg, &bb);
            break;
        case 1:  // 高字节在前
            rgb565_bytes_to_rgb888(high, low, &rr, &gg, &bb);
            break;
        case 2:  // 低字节在前 + BGR 通道
            rgb565_bytes_to_rgb888(low, high, &rr, &gg, &bb);
            {
                uint8_t t = rr;
                rr = bb;
                bb = t;
            }
            break;
        default: // 高字节在前 + BGR 通道
            rgb565_bytes_to_rgb888(high, low, &rr, &gg, &bb);
            {
                uint8_t t = rr;
                rr = bb;
                bb = t;
            }
            break;
    }

    r = rr;
    g = gg;
    b = bb;
}

// ---------- 辅助函数：JSON 字符串转义 ----------
String jsonEscape(const String &input) {
    String out;
    out.reserve(input.length() + 8);
    for (size_t i = 0; i < input.length(); i++) {
        char c = input[i];
        if (c == '\\' || c == '"') out += '\\';
        if (c == '\n') out += "\\n";
        else if (c != '\r') out += c;
    }
    return out;
}

// ---------- 摄像头参数应用 ----------
void applyCameraParams() {
    sensor_t *s = esp_camera_sensor_get();
    if (!s) return;

    s->set_brightness(s, gCameraParams.brightness);
    s->set_contrast(s, gCameraParams.contrast);
    s->set_saturation(s, gCameraParams.saturation);
    s->set_whitebal(s, gCameraParams.awb);
    s->set_awb_gain(s, gCameraParams.awb);
    s->set_exposure_ctrl(s, gCameraParams.aec);
    s->set_gain_ctrl(s, gCameraParams.aec);
    if (!gCameraParams.aec) {
        s->set_aec_value(s, gCameraParams.exposure);
        s->set_agc_gain(s, gCameraParams.gain);
    }
}

// ---------- 重置全局缓冲区 ----------
void resetCubeBuffers() {
    memset(gLastDetectHsv, 0, sizeof(gLastDetectHsv));
    memset(gLastDetectConfidence, 0, sizeof(gLastDetectConfidence));
    memset(gLastDetectCubeIndex, 0, sizeof(gLastDetectCubeIndex));
    memset(gLastDetectLetters, '?', sizeof(gLastDetectLetters));
    memset(gLastQuads, 0, sizeof(gLastQuads));
    memset(gCubeColors, '?', 54);
    gCubeColors[54] = '\0';
    memset(gFinalCubeResult, '?', 54);
    gFinalCubeResult[54] = '\0';
    strcpy(gLastGroup, "--");
    gCaptureMask = 0;
    gHasDetection = false;
    gDetectStartMs = 0;
    gDetectElapsedMs = 0;
    gDetectTimingActive = false;
}

// 功能: rebuildFinalCubeResult。
void rebuildFinalCubeResult() {
    static const uint8_t kCenterIndices[6] = {4, 13, 22, 31, 40, 49};
    static const char kFaceLetters[6] = {'U', 'R', 'F', 'D', 'L', 'B'};
    char colorToFace[91];

    memset(colorToFace, 0, sizeof(colorToFace));
    memset(gFinalCubeResult, '?', 54);
    gFinalCubeResult[54] = '\0';

    for (int i = 0; i < 6; i++) {
        char colorLetter = gCubeColors[kCenterIndices[i]];
        if (colorLetter == '?' || colorLetter < 0 || colorLetter >= (int)sizeof(colorToFace)) {
            continue;
        }
        colorToFace[(uint8_t)colorLetter] = kFaceLetters[i];
    }

    for (int i = 0; i < 54; i++) {
        char colorLetter = gCubeColors[i];
        if (colorLetter == '?' || colorLetter < 0 || colorLetter >= (int)sizeof(colorToFace)) {
            continue;
        }
        char faceLetter = colorToFace[(uint8_t)colorLetter];
        if (faceLetter != '\0') {
            gFinalCubeResult[i] = faceLetter;
        }
    }
}

// ---------- 标定点存取 ----------
void loadDefaultPoints() {
    memcpy(gPoints, kDefaultPoints, sizeof(gPoints));
}

// 功能: loadPointsFromNvs。
void loadPointsFromNvs() {
    loadDefaultPoints();
    preferences.begin("rubikcam", true);
    size_t len = preferences.getBytesLength("points");
    if (len == sizeof(gPoints)) {
        preferences.getBytes("points", gPoints, sizeof(gPoints));
    }
    preferences.end();
}

// 功能: savePointsToNvs。
void savePointsToNvs() {
    preferences.begin("rubikcam", false);
    preferences.putBytes("points", gPoints, sizeof(gPoints));
    preferences.end();
}

// ---------- JSON 构造 ----------
String buildPointsJson() {
    String json = "[";
    for (int i = 0; i < 6; i++) {
        if (i) json += ',';
        json += "{\"x\":";
        json += gPoints[i].x;
        json += ",\"y\":";
        json += gPoints[i].y;
        json += '}';
    }
    json += ']';
    return json;
}

// 功能: buildItemsJson。
String buildItemsJson() {
    String json = "[";
    for (int i = 0; i < 18; i++) {
        if (i) json += ',';
        json += "{\"slot\":";
        json += i;
        json += ",\"cubeIndex\":";
        json += gLastDetectCubeIndex[i];
        json += ",\"h\":";
        json += gLastDetectHsv[i][0];
        json += ",\"s\":";
        json += gLastDetectHsv[i][1];
        json += ",\"v\":";
        json += gLastDetectHsv[i][2];
        json += ",\"p\":";
        json += gLastDetectConfidence[i];
        json += ",\"c\":\"";
        json += gLastDetectLetters[i];
        json += "\"}";
    }
    json += ']';
    return json;
}

// 组装发送给前端的状态快照，前端据此刷新徽章、网格与日志。
String buildStateJson(const char *type, const String &message) {
    String json;
    json.reserve(3000);
    json = "{\"type\":\"";
    json += type;
    json += "\",\"message\":\"";
    json += jsonEscape(message);
    json += "\",\"apName\":\"";
    json += kWifiSsid;
    json += "\",\"wifiName\":\"";
    json += kWifiSsid;
    json += "\",\"ip\":\"";
    json += WiFi.localIP().toString();
    json += "\",\"wsPort\":";
    json += kWsPort;
    json += ",\"frameWidth\":";
    json += gFrameWidth;
    json += ",\"frameHeight\":";
    json += gFrameHeight;
    json += ",\"captureMask\":";
    json += gCaptureMask;
    json += ",\"lastGroup\":\"";
    json += gLastGroup;
    json += "\",\"cubeColors\":\"";
    json += gCubeColors;
    json += "\",\"finalResult\":\"";
    json += gFinalCubeResult;
    json += "\",\"detectStartMs\":";
    json += gDetectStartMs;
    json += ",\"detectElapsedMs\":";
    json += gDetectElapsedMs;
    json += ",\"detectTimingActive\":";
    json += (gDetectTimingActive ? "true" : "false");
    json += ",\"points\":";
    json += buildPointsJson();
    json += ",\"items\":";
    json += buildItemsJson();

    // 四边形网格数据 (用于前端绘制)
    json += ",\"quads\":[";
    if (gHasDetection) {
        for (int i = 0; i < 18; i++) {
            if (i) json += ',';
            json += '[';
            for (int j = 0; j < 4; j++) {
                if (j) json += ',';
                json += gLastQuads[i][j].x;
                json += ',';
                json += gLastQuads[i][j].y;
            }
            json += ']';
        }
    }
    json += ']';

    // 摄像头参数
    json += ",\"cameraParams\":{";
    json += "\"brightness\":" + String(gCameraParams.brightness) + ",";
    json += "\"contrast\":" + String(gCameraParams.contrast) + ",";
    json += "\"saturation\":" + String(gCameraParams.saturation) + ",";
    json += "\"exposure\":" + String(gCameraParams.exposure) + ",";
    json += "\"gain\":" + String(gCameraParams.gain) + ",";
    json += "\"awb\":" + String(gCameraParams.awb ? "true" : "false") + ",";
    json += "\"aec\":" + String(gCameraParams.aec ? "true" : "false");
    json += "}}";

    return json;
}

// ---------- WebSocket 通信 ----------
void sendStateToClient(uint8_t clientNum, const char *type, const String &message) {
    String payload = buildStateJson(type, message);
    webSocket.sendTXT(clientNum, payload);
}

// 功能: broadcastState。
void broadcastState(const char *type, const String &message) {
    String payload = buildStateJson(type, message);
    webSocket.broadcastTXT(payload);
}

// 功能: startStationWifi。
bool startStationWifi() {
    // 站点模式接入现有路由器，Web 页通过局域网 IP 访问。
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(kWifiSsid, kWifiPassword);

    LOG_PRINT("Connecting to WiFi: ");
    LOG_PRINTLN(kWifiSsid);
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - t0) < kWifiConnectTimeoutMs) {
        delay(250);
        LOG_PRINT('.');
    }
    LOG_PRINTLN();

    if (WiFi.status() == WL_CONNECTED) {
        LOG_PRINT("WiFi connected, IP: ");
        LOG_PRINTLN(WiFi.localIP());
        return true;
    }

    LOG_PRINTLN("WiFi connect timeout, LAN access unavailable.");
    return false;
}

// 功能: emitControlCommand。
void emitControlCommand(const char *cmd) {
#if ESP32_CAM_AS_MODULE
    if (!integration_execute_motion_sequence(cmd)) {
        LOG_PRINT("[start_restore] motion command failed: ");
        LOG_PRINTLN(cmd);
    }
#else
    // 输出到串口，便于主控通过串口桥接直接接收执行命令。
    Serial.println(cmd);
#endif
}

// 功能: captureGroupForRestore。
bool captureGroupForRestore(int groupIndex, String &message) {
    if (groupIndex < 0 || groupIndex > 2) {
        message = "Invalid capture group index.";
        return false;
    }

    String detectMessage;
    if (!analyzeFrame(kGroupCubeIndices[groupIndex], kGroupNames[groupIndex], true, detectMessage)) {
        message = "采集 ";
        message += kGroupNames[groupIndex];
        message += " 失败: ";
        message += detectMessage;
        return false;
    }

    broadcastState("cube", detectMessage);
    return true;
}

// 功能: runStartRestoreFlow。
bool runStartRestoreFlow(String &message) {
    resetCubeBuffers();

    broadcastState("state", "开始还原: 采集 UR...");
    if (!captureGroupForRestore(0, message)) {
        return false;
    }

    delay(kRestoreStepDelayMs);
    broadcastState("state", "开始还原: 执行 ZC,YA");
    emitControlCommand(kRestoreRotateCmd);

    delay(kRestoreStepDelayMs);
    broadcastState("state", "开始还原: 采集 FD...");
    if (!captureGroupForRestore(1, message)) {
        return false;
    }

    delay(kRestoreStepDelayMs);
    broadcastState("state", "开始还原: 执行 ZC,YA");
    emitControlCommand(kRestoreRotateCmd);

    delay(kRestoreStepDelayMs);
    broadcastState("state", "开始还原: 采集 LB...");
    if (!captureGroupForRestore(2, message)) {
        return false;
    }

    message = "开始还原流程完成。最终结果: ";
    message += gFinalCubeResult;
    return true;
}

// ---------- 命令解析与处理 ----------
bool parsePointsPayload(const String &payload) {
    Point parsed[6];
    int start = 0;
    for (int i = 0; i < 6; i++) {
        int next = payload.indexOf(';', start);
        String pair = (next >= 0) ? payload.substring(start, next) : payload.substring(start);
        int comma = pair.indexOf(',');
        if (comma <= 0) return false;
        parsed[i].x = (int16_t)pair.substring(0, comma).toInt();
        parsed[i].y = (int16_t)pair.substring(comma + 1).toInt();
        start = next + 1;
        if (pair.length() == 0) return false;
    }

    for (int i = 0; i < 6; i++) {
        parsed[i].x = constrain(parsed[i].x, 0, (int)gFrameWidth - 1);
        parsed[i].y = constrain(parsed[i].y, 0, (int)gFrameHeight - 1);
    }
    memcpy(gPoints, parsed, sizeof(gPoints));
    return true;
}

// 功能: lookupGroup。
bool lookupGroup(const String &groupName, int &groupIndex) {
    for (int i = 0; i < 3; i++) {
        if (groupName.equalsIgnoreCase(kGroupNames[i])) {
            groupIndex = i;
            return true;
        }
    }
    return false;
}

// 功能: calibrateRgb565WithJpeg。
bool calibrateRgb565WithJpeg(String &message) {
    static const int kMethodCount = 4;
    static const char *kMethodNames[kMethodCount] = {
        "LowHigh RGB565",
        "HighLow RGB565",
        "LowHigh BGR565",
        "HighLow BGR565"
    };

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        message = "Camera capture failed.";
        return false;
    }
    if (fb->format != PIXFORMAT_RGB565) {
        esp_camera_fb_return(fb);
        message = "Camera is not in RGB565 mode.";
        return false;
    }

    const int width = fb->width;
    const int height = fb->height;
    const int cx = width / 2;
    const int cy = height / 2;

    LOG_PRINTLN("=== RGB565 raw bytes around center (5x5) ===");
    for (int y = max(0, cy - 2); y <= min(height - 1, cy + 2); y++) {
        for (int x = max(0, cx - 2); x <= min(width - 1, cx + 2); x++) {
            const int pi = y * width + x;
            const uint8_t high = fb->buf[pi * 2];
            const uint8_t low = fb->buf[pi * 2 + 1];
            LOG_PRINTF("[%02X %02X] ", high, low);
        }
        LOG_PRINTLN();
    }

    uint8_t *jpgBuf = nullptr;
    size_t jpgLen = 0;
    if (!frame2jpg(fb, 95, &jpgBuf, &jpgLen) || !jpgBuf || jpgLen == 0) {
        esp_camera_fb_return(fb);
        message = "frame2jpg failed.";
        return false;
    }

    size_t pixelCount = (size_t)width * (size_t)height;
    size_t rgbLen = pixelCount * 3;
    uint8_t *rgb888 = (uint8_t*)malloc(rgbLen);
    if (!rgb888) {
        free(jpgBuf);
        esp_camera_fb_return(fb);
        message = "No memory for JPEG decode buffer.";
        return false;
    }

    if (!fmt2rgb888(jpgBuf, jpgLen, PIXFORMAT_JPEG, rgb888)) {
        free(rgb888);
        free(jpgBuf);
        esp_camera_fb_return(fb);
        message = "JPEG decode failed (fmt2rgb888).";
        return false;
    }

    uint64_t errSum[kMethodCount] = {0, 0, 0, 0};
    int sampleCount = 0;

    const int x0 = max(0, cx - 32);
    const int x1 = min(width - 1, cx + 32);
    const int y0 = max(0, cy - 32);
    const int y1 = min(height - 1, cy + 32);

    for (int y = y0; y <= y1; y += 3) {
        for (int x = x0; x <= x1; x += 3) {
            const int pi = y * width + x;
            const int bi = pi * 2;
            const int ri = pi * 3;
            const uint8_t high = fb->buf[bi];
            const uint8_t low = fb->buf[bi + 1];
            const uint8_t expR = rgb888[ri];
            const uint8_t expG = rgb888[ri + 1];
            const uint8_t expB = rgb888[ri + 2];

            for (int m = 0; m < kMethodCount; m++) {
                uint8_t r, g, b;
                decodeRgb565Candidate(low, high, m, r, g, b);
                errSum[m] += (uint64_t)abs((int)r - (int)expR);
                errSum[m] += (uint64_t)abs((int)g - (int)expG);
                errSum[m] += (uint64_t)abs((int)b - (int)expB);
            }
            sampleCount++;
        }
    }

    int centerIndex = cy * width + cx;
    uint8_t cHigh = fb->buf[centerIndex * 2];
    uint8_t cLow = fb->buf[centerIndex * 2 + 1];
    int cRgb = centerIndex * 3;
    LOG_PRINTF("Center JPEG RGB=(%d,%d,%d)\n", rgb888[cRgb], rgb888[cRgb + 1], rgb888[cRgb + 2]);

    LOG_PRINTLN("=== RGB565 parse candidates ===");
    int bestMethod = 0;
    uint64_t bestErr = errSum[0];
    for (int m = 0; m < kMethodCount; m++) {
        uint8_t r, g, b;
        decodeRgb565Candidate(cLow, cHigh, m, r, g, b);
        float mae = (sampleCount > 0) ? ((float)errSum[m] / (float)(sampleCount * 3)) : 9999.0f;
        LOG_PRINTF("%s: center=(%d,%d,%d), MAE=%.2f\n", kMethodNames[m], r, g, b, mae);
        if (errSum[m] < bestErr) {
            bestErr = errSum[m];
            bestMethod = m;
        }
    }

    float bestMae = (sampleCount > 0) ? ((float)bestErr / (float)(sampleCount * 3)) : 9999.0f;
    LOG_PRINTF("Best parser: %s (MAE=%.2f, samples=%d)\n", kMethodNames[bestMethod], bestMae, sampleCount);

    set_rgb565_decode_method(bestMethod);
    preferences.begin("rubikcam", false);
    preferences.putUChar("rgb565_method", (uint8_t)bestMethod);
    preferences.end();

    message = "RGB565 calibration done. Best parser: ";
    message += kMethodNames[bestMethod];
    message += " (MAE=";
    message += String(bestMae, 2);
    message += ", samples=";
    message += String(sampleCount);
    message += ", method=";
    message += String(bestMethod);
    message += ").";

    free(rgb888);
    free(jpgBuf);
    esp_camera_fb_return(fb);
    return true;
}

// 功能: handleTextCommand。
void handleTextCommand(uint8_t clientNum, const String &payload) {
    // 统一处理前端文本命令：状态加载、采集、还原与相机参数设置。
    if (payload == "hello" || payload == "load") {
        sendStateToClient(clientNum, "state", "Device is online.");
        return;
    }

    if (payload.startsWith("save_points:")) {
        String raw = payload.substring(12);
        if (!parsePointsPayload(raw)) {
            sendStateToClient(clientNum, "state", "Invalid point payload.");
            return;
        }
        savePointsToNvs();
        broadcastState("state", "Calibration points saved.");
        return;
    }

    if (payload == "detect") {
        String message;
        if (analyzeFrame(nullptr, "Preview18", false, message)) {
            broadcastState("detect", message);
        } else {
            sendStateToClient(clientNum, "state", message);
        }
        return;
    }

    if (payload == "start_restore") {
        String message;
        if (runStartRestoreFlow(message)) {
            broadcastState("cube", message);
        } else {
            sendStateToClient(clientNum, "state", message);
        }
        return;
    }

    if (payload.startsWith("capture:")) {
        String group = payload.substring(8);
        int groupIndex = -1;
        if (!lookupGroup(group, groupIndex)) {
            sendStateToClient(clientNum, "state", "Unknown group name.");
            return;
        }
        String message;
        if (analyzeFrame(kGroupCubeIndices[groupIndex], kGroupNames[groupIndex], true, message)) {
            broadcastState("cube", message);
        } else {
            sendStateToClient(clientNum, "state", message);
        }
        return;
    }

    if (payload == "reset_cube") {
        resetCubeBuffers();
        broadcastState("cube", "Cube buffers cleared.");
        return;
    }

    if (payload == "calibrate_rgb565") {
        String message;
        if (calibrateRgb565WithJpeg(message)) {
            sendStateToClient(clientNum, "calibrate", message);
        } else {
            sendStateToClient(clientNum, "state", message);
        }
        return;
    }

    // 摄像头参数设置命令: set_camera:brightness=1,contrast=0,...
    if (payload.startsWith("set_camera:")) {
        String paramStr = payload.substring(11);
        int start = 0;
        while (start < paramStr.length()) {
            int comma = paramStr.indexOf(',', start);
            if (comma == -1) comma = paramStr.length();
            String kv = paramStr.substring(start, comma);
            int eq = kv.indexOf('=');
            if (eq != -1) {
                String key = kv.substring(0, eq);
                int value = kv.substring(eq + 1).toInt();
                if (key == "brightness") gCameraParams.brightness = constrain(value, -2, 2);
                else if (key == "contrast") gCameraParams.contrast = constrain(value, -2, 2);
                else if (key == "saturation") gCameraParams.saturation = constrain(value, -2, 2);
                else if (key == "exposure") gCameraParams.exposure = constrain(value, 0, 1200);
                else if (key == "gain") gCameraParams.gain = constrain(value, 0, 30);
                else if (key == "awb") gCameraParams.awb = (value != 0);
                else if (key == "aec") gCameraParams.aec = (value != 0);
            }
            start = comma + 1;
        }
        applyCameraParams();
        broadcastState("camera_updated", "Camera parameters updated.");
        return;
    }

    sendStateToClient(clientNum, "state", "Unknown command.");
}

// 功能: onWebSocketEvent。
void onWebSocketEvent(uint8_t clientNum, WStype_t type, uint8_t *payload, size_t length) {
    switch (type) {
        case WStype_CONNECTED:
            gConnectedClients++;
            sendStateToClient(clientNum, "hello", "WebSocket connected.");
            break;
        case WStype_DISCONNECTED:
            if (gConnectedClients > 0) gConnectedClients--;
            break;
        case WStype_TEXT:
            handleTextCommand(clientNum, String((char*)payload, length));
            break;
        default: break;
    }
}

// ---------- 图像分析核心 ----------
bool analyzeFrame(const uint8_t *cubeIndexMap, const char *groupLabel, bool storeCube, String &message) {
    // 单帧识别流程：抓帧 -> RGB565 解码 -> 透视分割 -> 颜色判定 -> 可选写入 54 块缓存。
    unsigned long frame_start_time = millis();
    
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        message = "Camera capture failed.";
        return false;
    }

    gFrameWidth = fb->width;
    gFrameHeight = fb->height;

    if (fb->format != PIXFORMAT_RGB565) {
        esp_camera_fb_return(fb);
        message = "Camera is not in RGB565 mode.";
        return false;
    }

    uint8_t hsv18[18][3];
    uint8_t percentage18[18];
    Point quads18[18][4];

    unsigned long detect_start = millis();
    int rc = detect_colors_from_rgb565(
        gPoints,
        fb->buf,
        fb->width,
        fb->height,
        hsv18,
        percentage18,
        quads18
    );
    unsigned long detect_elapsed = millis() - detect_start;

    esp_camera_fb_return(fb);

    if (rc != 0) {
        message = "Perspective split failed. Check the 6 markers.";
        return false;
    }

    memcpy(gLastQuads, quads18, sizeof(gLastQuads));
    gHasDetection = true;
    strncpy(gLastGroup, groupLabel, sizeof(gLastGroup) - 1);
    gLastGroup[sizeof(gLastGroup) - 1] = '\0';

    // 首次采集触发计时，期间持续保持 active 状态。
    if (storeCube && cubeIndexMap && !gDetectTimingActive && gCaptureMask == 0) {
        gDetectStartMs = millis();
        gDetectElapsedMs = 0;
        gDetectTimingActive = true;
        LOG_PRINTF("[识别计时] start=%lu ms\n", (unsigned long)gDetectStartMs);
    }

    for (int i = 0; i < 18; i++) {
        uint8_t cubeIndex = cubeIndexMap ? cubeIndexMap[i] : (uint8_t)i;
        char letter = guess_color_letter(hsv18[i][0], hsv18[i][1], hsv18[i][2]);

        gLastDetectCubeIndex[i] = cubeIndex;
        gLastDetectHsv[i][0] = hsv18[i][0];
        gLastDetectHsv[i][1] = hsv18[i][1];
        gLastDetectHsv[i][2] = hsv18[i][2];
        gLastDetectConfidence[i] = percentage18[i];
        gLastDetectLetters[i] = letter;

        if (storeCube && cubeIndexMap) {
            gCubeColors[cubeIndex] = letter;
        }
    }

    if (storeCube && cubeIndexMap) {
        int groupIndex = -1;
        String groupStr(groupLabel);
        if (lookupGroup(groupStr, groupIndex)) {
            gCaptureMask |= (1U << groupIndex);
        }
        if (gCaptureMask == 0x07) {
            // 三组数据齐全后停止计时，附带耗时到返回消息。
            rebuildFinalCubeResult();
            uint32_t endMs = millis();
            if (gDetectTimingActive) {
                gDetectElapsedMs = endMs - gDetectStartMs;
                gDetectTimingActive = false;
            }
            message = "54 stickers captured. Final result: ";
            message += gFinalCubeResult;
            message += " | elapsed=";
            message += String(gDetectElapsedMs);
            message += "ms";
#if ESP32_CAM_AS_MODULE
            // 同板模式：直接交给主控求解-执行流程。
            bool ok = integration_handle_cube54_result(gFinalCubeResult);
            if (!ok) {
                message += " | solve/execute failed";
            }
#endif
            // 保留串口标准输出，便于调试或外部桥接。
            Serial.print("CUBE54:");
            Serial.println(gFinalCubeResult);
            LOG_PRINTF("[识别计时] start=%lu ms, end=%lu ms, elapsed=%lu ms\n",
                       (unsigned long)gDetectStartMs,
                       (unsigned long)endMs,
                       (unsigned long)gDetectElapsedMs);
        } else {
            message = "Group ";
            message += groupLabel;
            message += " captured. Mask: ";
            message += String(gCaptureMask, HEX);
        }
    } else {
        message = "Frame analyzed. Group: ";
        message += groupLabel;
    }
    
    unsigned long frame_total_time = millis() - frame_start_time;
    LOG_PRINTF("[耗时] analyzeFrame总耗时: %lu ms (detect_colors_from_rgb565: %lu ms)\n", 
               frame_total_time, detect_elapsed);
    
    return true;
}

// ---------- 预览流推送 ----------
void pushPreviewFrame() {
    if (gConnectedClients == 0) return;
    if (millis() - gLastPreviewAt < kPreviewIntervalMs) return;
    gLastPreviewAt = millis();

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return;

    gFrameWidth = fb->width;
    gFrameHeight = fb->height;

    uint8_t *jpgBuf = nullptr;
    size_t jpgLen = 0;
    bool ok = frame2jpg(fb, kJpegQuality, &jpgBuf, &jpgLen);
    esp_camera_fb_return(fb);

    if (ok && jpgBuf && jpgLen > 0) {
        webSocket.broadcastBIN(jpgBuf, jpgLen);
        free(jpgBuf);
    }
}

// ---------- HTTP 路由 ----------
void handleRoot() {
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

// 功能: handleHealth。
void handleHealth() {
    server.send(200, "application/json", "{\"ok\":true}");
}

// 功能: configureRoutes。
void configureRoutes() {
    server.on("/", HTTP_GET, handleRoot);
    server.on("/health", HTTP_GET, handleHealth);
    server.begin();
}

// ---------- 摄像头初始化 ----------
bool initCamera() {
    camera_config_t config;
    memset(&config, 0, sizeof(config));

    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_RGB565;
    config.frame_size = FRAMESIZE_SVGA;
    config.jpeg_quality = 12;
    config.fb_count = psramFound() ? 2 : 1;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        LOG_PRINTF("Camera init failed: 0x%x\n", err);
        return false;
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
        // 基础设置
        sensor->set_brightness(sensor, gCameraParams.brightness);
        sensor->set_contrast(sensor, gCameraParams.contrast);
        sensor->set_saturation(sensor, gCameraParams.saturation);

        // OV3660 特殊处理
        if (sensor->id.PID == OV3660_PID) {
            sensor->set_vflip(sensor, 1);
            sensor->set_brightness(sensor, 1);
            sensor->set_saturation(sensor, -2);
        }

        // 应用自动控制开关
        applyCameraParams();
    }

    return true;
}

// ---------- Arduino 主入口 ----------
void esp32_cam_setup() {
#if !ESP32_CAM_AS_MODULE
    Serial.begin(115200);
    delay(1200);
#endif

    resetCubeBuffers();
    loadPointsFromNvs();
    preferences.begin("rubikcam", true);
    uint8_t rgb565Method = preferences.getUChar("rgb565_method", 0);
    preferences.end();
    set_rgb565_decode_method((int)rgb565Method);
    startStationWifi();

    if (!initCamera()) {
        LOG_PRINTLN("Camera init failed. Check pin mapping.");
        return;
    }

    configureRoutes();
    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);

    LOG_PRINTLN("HTTP server started on port 80");
    LOG_PRINTLN("WebSocket server started on port 81");
    LOG_PRINT("Open http://");
    LOG_PRINT(WiFi.localIP());
    LOG_PRINTLN("/ on your LAN.");
}

// 功能: esp32_cam_loop。
void esp32_cam_loop() {
    server.handleClient();
    webSocket.loop();
    pushPreviewFrame();
}

#if !ESP32_CAM_AS_MODULE
// 功能: setup。
void setup() {
    esp32_cam_setup();
}

// 功能: loop。
void loop() {
    esp32_cam_loop();
}
#endif
