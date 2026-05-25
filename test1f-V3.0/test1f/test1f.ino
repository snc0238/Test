#include <Arduino.h>

#include "log_config.h"
#include "cube_control.h"
#include "cube_solver_esp32.h"
#include "esp32_cam/esp32_cam_module.h"
#include "v33_robot.h"

// test1f 的主入口文件。
//
// 这版工程明确分为三层：
// 1. 求解层：cube_solver_esp32 + solve/table
//    输入 54 位状态，输出标准魔方动作字符串，如 "R U R' U'"。
// 2. control 层：cube_control.cpp
//    把标准魔方动作或 control 原语翻译为一系列底层调用。
// 3. V3.3 底层：v33_robot.cpp
//    负责驱动器通信、单侧机械臂手指动作与耦合补偿。
//
// 主入口只负责串口交互和三层之间的串接，不直接参与具体动作映射。

static const char TEST_CUBE[] =
  "DUUBULDBFRBFRRULLLBRDFFFBLURDBFDFDRFRULBLUFDURRBLBDUDL";

// 记录 control 层是否初始化成功，避免在底层未就绪时直接执行动作。
static bool g_control_ready = false;

// 统一封装底层直控命令，便于串口单独测试 V3.3 底层模块。
// 支持的命令格式：
// - raw lf open
// - raw lf close
// - raw rf open
// - raw rf close
// - raw la 90
// - raw la -90
// - raw ra 90
// - raw ra -90
static bool handleRawCommand(const String& line) {
  if (!line.startsWith("raw ")) {
    return false;
  }

  if (!g_control_ready) {
    LOG_PRINTLN("[提示] control 层未就绪，继续执行 raw 直控用于诊断");
  }

  String body = line.substring(4);
  body.trim();

  if (body == "lf open") {
    v33_left_finger(false);
    LOG_PRINTLN("[底层直控] 左手指松开");
    return true;
  }
  if (body == "lf close") {
    v33_left_finger(true);
    LOG_PRINTLN("[底层直控] 左手指夹紧");
    return true;
  }
  if (body == "rf open") {
    v33_right_finger(false);
    LOG_PRINTLN("[底层直控] 右手指松开");
    return true;
  }
  if (body == "rf close") {
    v33_right_finger(true);
    LOG_PRINTLN("[底层直控] 右手指夹紧");
    return true;
  }
  if (body == "la 90") {
    v33_left_arm_rotate(false, 90.0f);
    LOG_PRINTLN("[底层直控] 左臂逻辑顺时针 90 度");
    return true;
  }
  if (body == "la -90") {
    v33_left_arm_rotate(true, 90.0f);
    LOG_PRINTLN("[底层直控] 左臂逻辑逆时针 90 度");
    return true;
  }
  if (body == "ra 90") {
    v33_right_arm_rotate(false, 90.0f);
    LOG_PRINTLN("[底层直控] 右臂逻辑顺时针 90 度");
    return true;
  }
  if (body == "ra -90") {
    v33_right_arm_rotate(true, 90.0f);
    LOG_PRINTLN("[底层直控] 右臂逻辑逆时针 90 度");
    return true;
  }

  LOG_PRINTLN("[未知底层命令] 支持: raw lf/rf open/close, raw la/ra 90/-90");
  return true;
}

// 这里只做一个快速输入筛选：
// - 长度必须是 54
// - 字符必须是大写字母
// 真正的魔方合法性校验仍然由求解器完成。
static bool isFaceletString(const String& text) {
  if (text.length() != 54) {
    return false;
  }

  for (int i = 0; i < 54; ++i) {
    char c = text[i];
    if (c < 'A' || c > 'Z') {
      return false;
    }
  }
  return true;
}

// 识别模块输出对接：支持 CUBE54:UU... 或 cube54:UU...。
static bool handleVisionResult(const String& line) {
  if (!line.startsWith("CUBE54:") && !line.startsWith("cube54:")) {
    return false;
  }

  String state = line.substring(7);
  state.trim();
  if (!isFaceletString(state)) {
    LOG_PRINTLN("[视觉输入无效] 需要 54 位大写字母状态串");
    return true;
  }

  char solution[128] = {0};
  solveCube(state.c_str(), solution, true);
  return true;
}

// 打印串口帮助。
// 交接时如果要增加新命令，优先在这里补说明，再去 handleLine() 加逻辑。
static void printHelp() {
  LOG_PRINTLN("========================================");
  LOG_PRINTLN("test1f 魔方求解 + V3.3 直接调用版");
  LOG_PRINTLN("========================================");
  LOG_PRINTLN("支持命令:");
  LOG_PRINTLN("  help");
  LOG_PRINTLN("  init");
  LOG_PRINTLN("  diag");
  LOG_PRINTLN("  test");
  LOG_PRINTLN("  solve <54位状态>");
  LOG_PRINTLN("  run <54位状态>");
  LOG_PRINTLN("  exec <动作序列>");
  LOG_PRINTLN("  CUBE54:<54位状态>");
  LOG_PRINTLN("  raw lf open|close");
  LOG_PRINTLN("  raw rf open|close");
  LOG_PRINTLN("  raw la 90|-90");
  LOG_PRINTLN("  raw ra 90|-90");
  LOG_PRINTLN("  直接输入 54 位状态");
#if TEST1F_LOG_ENABLE
  control_print_help(Serial);
#endif
  LOG_PRINTLN("========================================");
}

// 统一封装“求解”和“求解后执行”两种路径。
// executeMoves=false：只输出解法，不调机械臂；
// executeMoves=true ：求解后立刻把动作串交给 control 层执行。
static bool solveCube(const char* facelets, char* solution, bool executeMoves) {
  unsigned long startTime = millis();
  int len = cube_solve(facelets, solution);
  unsigned long elapsed = millis() - startTime;

  LOG_PRINT("[输入状态] ");
  LOG_PRINTLN(facelets);

  if (len < 0) {
    LOG_PRINT("[求解失败] 错误码: ");
    LOG_PRINTLN(len);
    return false;
  }

  LOG_PRINT("[求解成功] 步数: ");
  LOG_PRINTLN(len);
  LOG_PRINT("[求解成功] 耗时: ");
  LOG_PRINT(elapsed);
  LOG_PRINTLN(" ms");
  LOG_PRINT("[求解结果] ");
  LOG_PRINTLN(solution);

  if (!executeMoves) {
    return true;
  }

  if (!g_control_ready) {
    LOG_PRINTLN("[执行失败] control 层未初始化成功");
    return false;
  }

  control_reset_state();
  LOG_PRINTLN("[开始执行] 正在发送动作到机械臂...");
  bool ok = control_execute_sequence(solution);
  LOG_PRINTF("[执行结果] %s\n", ok ? "成功" : "存在失败动作");
  return ok;
}

// 相机模块回调：执行中层转体命令（例如 "exec ZC YA"）。
bool integration_execute_motion_sequence(const char *cmd) {
  if (cmd == nullptr || cmd[0] == '\0') {
    return false;
  }

  const char *seq = cmd;
  if ((cmd[0] == 'e' || cmd[0] == 'E') &&
      (cmd[1] == 'x' || cmd[1] == 'X') &&
      (cmd[2] == 'e' || cmd[2] == 'E') &&
      (cmd[3] == 'c' || cmd[3] == 'C') &&
      cmd[4] == ' ') {
    seq = cmd + 5;
  }
  while (*seq == ' ') {
    ++seq;
  }

  if (!g_control_ready) {
    LOG_PRINTLN("[相机联动] control 层未初始化成功，无法执行转体命令");
    return false;
  }

  bool ok = control_execute_sequence(seq);
  LOG_PRINTF("[相机联动] 执行 %s : %s\n", seq, ok ? "OK" : "FAIL");
  return ok;
}

// 相机模块回调：识别满 54 块后直接进入现有求解-执行流程。
bool integration_handle_cube54_result(const char *cube54) {
  if (cube54 == nullptr || cube54[0] == '\0') {
    return false;
  }

  LOG_PRINTLN("[相机联动] 收到 54 位状态，开始求解并执行...");
  char solution[128] = {0};
  return solveCube(cube54, solution, true);
}

// 串口一行对应一条命令。
// 支持三类输入：
// 1. 控制命令，如 help / init / test；
// 2. 带参数命令，如 solve/run/exec；
// 3. 直接输入 54 位状态串，默认按 run 处理。
static void handleLine(const String& line) {
  if (line.length() == 0) {
    return;
  }

  if (line == "help") {
    printHelp();
    return;
  }

  if (handleRawCommand(line)) {
    return;
  }

  if (handleVisionResult(line)) {
    return;
  }

  if (line == "init") {
    // 允许在启动失败后通过串口反复重试初始化，
    // 便于排查供电/接线/串口占用问题，而无需重启整板。
    g_control_ready = control_begin();
    LOG_PRINTF("[初始化] control 层: %s\n", g_control_ready ? "成功" : "失败");
    return;
  }

  if (line == "diag") {
    v33_print_diag();
    return;
  }

  if (line == "test") {
    char solution[128] = {0};
    solveCube(TEST_CUBE, solution, true);
    return;
  }

  if (line.startsWith("solve ")) {
    String state = line.substring(6);
    state.trim();
    char solution[128] = {0};
    solveCube(state.c_str(), solution, false);
    return;
  }

  if (line.startsWith("run ")) {
    String state = line.substring(4);
    state.trim();
    char solution[128] = {0};
    solveCube(state.c_str(), solution, true);
    return;
  }

  if (line.startsWith("exec ")) {
    if (!g_control_ready) {
      LOG_PRINTLN("[执行失败] control 层未初始化成功");
      return;
    }
    String sequence = line.substring(5);
    sequence.trim();
    bool ok = control_execute_sequence(sequence.c_str());
    LOG_PRINTF("[执行结果] %s\n", ok ? "成功" : "存在失败动作");
    return;
  }

  if (isFaceletString(line)) {
    char solution[128] = {0};
    solveCube(line.c_str(), solution, true);
    return;
  }

  LOG_PRINTLN("[未知命令] 输入 help 查看帮助");
}

// 功能: setup。
void setup() {
  // USB 串口用于调试输出和用户输入。
  Serial.begin(115200);
  delay(2000);

  while (!Serial) {
    delay(10);
  }

  LOG_PRINTLN();
  LOG_PRINTLN("========================================");
  LOG_PRINTLN("test1f 一体化程序启动");
  LOG_PRINTLN("========================================");
  LOG_PRINTLN(cube_build_info());

  // 求解器层初始化。
  cube_solver_init();
  LOG_PRINTLN("[初始化] 求解器已就绪");

  // control 层初始化会继续调用 V3.3 底层初始化。
  g_control_ready = control_begin();
  LOG_PRINTF("[初始化] control 层: %s\n", g_control_ready ? "成功" : "失败");

  // 启动相机识别模块（Web + WS）。
  esp32_cam_setup();

  printHelp();
}

// 功能: loop。
void loop() {
  esp32_cam_loop();

  // 用 readStringUntil('\n') 保证整行命令一次性进入解析流程。
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    handleLine(input);
    LOG_PRINTLN();
  }
}
