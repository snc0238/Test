#include "v33_robot.h"

#include <HardwareSerial.h>
#include <SoftwareSerial.h>
#include <string.h>

#include "log_config.h"
// 这一层尽量保持 V3.3 的职责：
// 只负责驱动器协议、单侧机械臂耦合补偿、手指初始化与手臂旋转。
//
// 交接建议：
// - 如果需要核对协议帧、地址、返回值判定，先看 MotorDriver；
// - 如果需要核对“手指动作会不会把手臂带偏”，先看 ArmUnit::setFinger()；
// - 如果需要核对“手臂为什么会把 90° 转成 270°”，先看 ArmUnit::armRotate()；
// - 如果只是魔方动作顺序不对，不要在这里改，去 cube_control.cpp。

#define DEBUG_COMM 0   // 设为1可打印底层通信数据

// 四个驱动器串口引脚。
// 已避开 esp32_cam.ino 当前占用的摄像头引脚：4/5/6/7/8/9/10/11/12/13/15/16/17/18。
// 若开发板未引出 38~41，请按实际可用 GPIO 调整。
#define M1_TX 1
#define M1_RX 2
#define M2_TX 14
#define M2_RX 21
#define M3_TX 38
#define M3_RX 39
#define M4_TX 40
#define M4_RX 41

static const uint8_t ADDR_ARM1 = 1;
static const uint8_t ADDR_FINGER1 = 2;
static const uint8_t ADDR_ARM2 = 3;
static const uint8_t ADDR_FINGER2 = 4;

static const uint16_t GRIP_TORQUE = 330;
static const uint16_t RELEASE_TORQUE = 300;
static const uint16_t STALL_CURRENT = 3000;
static const bool STALL_PROTECT_EN = false;
static const int32_t POS_COMP_THRESHOLD = 50;
static const uint32_t ARM_PID_P = 1200;
static const uint32_t ARM_PID_I = 50;
static const uint32_t ARM_PID_D = 300;
static const float FINGER_INIT_OPEN_ANGLE = 20.0f;
static const uint32_t ARM_MOVE_WAIT_MS = 260;

// 误差补偿参数
const int      MAX_COMPENSATE_ATTEMPTS = 2;      // 最大补偿次数
const uint16_t COMPENSATE_SPEED = 400;            // 补偿时较低速度（RPM）
const uint8_t  COMPENSATE_ACCEL = 200;            // 补偿时加速度

static HardwareSerial serialM1(2);
static HardwareSerial serialM2(1);
static SoftwareSerial serialM3(M3_RX, M3_TX);
static SoftwareSerial serialM4(M4_RX, M4_TX);

class MotorDriver {
private:
  uint8_t _addr;
  Stream* _serial;
  uint8_t _lastError;   // 存储最后一次通信的错误码（便于调试）

  // 功能: calcChecksum。
  uint8_t calcChecksum(uint8_t* buf, uint8_t len) {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < len; ++i) {
      sum += buf[i];
    }
    return (uint8_t)(sum & 0xFF);
  }

  // 功能: uint16ToBigEndian。
  void uint16ToBigEndian(uint16_t value, uint8_t* out) {
    out[0] = (value >> 8) & 0xFF;
    out[1] = value & 0xFF;
  }

  // 功能: uint32ToBigEndian。
  void uint32ToBigEndian(uint32_t value, uint8_t* out) {
    out[0] = (value >> 24) & 0xFF;
    out[1] = (value >> 16) & 0xFF;
    out[2] = (value >> 8) & 0xFF;
    out[3] = value & 0xFF;
  }

  // 最底层收发函数：
  // - 清空串口缓存
  // - 组协议帧
  // - 发送后尽量读取应答
  // 这一层不解释“动作语义”，只关心协议是否发对、应答是否读到。
  int sendCommandRaw(uint8_t func, uint8_t* data, uint8_t dataLen,
                     uint8_t* respBuf, uint8_t maxRespLen) {
    while (_serial->available()) {
      _serial->read();
    }

    uint8_t buf[256];
    uint8_t idx = 0;
    buf[idx++] = 0xC5;
    buf[idx++] = _addr;
    buf[idx++] = func;

    if (data != nullptr && dataLen > 0) {
      memcpy(&buf[idx], data, dataLen);
      idx += dataLen;
    }

    buf[idx++] = calcChecksum(buf, idx);
    buf[idx++] = 0x5C;

#if DEBUG_COMM
    LOG_PRINT("TX: ");
    for (uint8_t i = 0; i < idx; ++i) {
      LOG_PRINTF("%02X ", buf[i]);
    }
    LOG_PRINTLN();
#endif

    _serial->write(buf, idx);

    uint8_t respLen = 0;
    unsigned long start = millis();
    while (millis() - start < 300) {
      while (_serial->available()) {
        if (respLen < maxRespLen) {
          respBuf[respLen++] = _serial->read();
        } else {
          _serial->read();
        }
      }

      if (respLen >= 4 &&
          respBuf[0] == 0xC5 &&
          respBuf[1] == _addr &&
          respBuf[2] == func) {
        break;
      }
    }

#if DEBUG_COMM
    if (respLen > 0) {
      LOG_PRINT("RX: ");
      for (uint8_t i = 0; i < respLen; ++i) {
        LOG_PRINTF("%02X ", respBuf[i]);
      }
      LOG_PRINTLN();
    }
#endif
    return respLen;
  }

  // 用于需要简单 ACK 判定的命令。
  // 当前策略是：收到匹配地址和功能码，且状态字节 resp[3] == 0x01 才算成功。
  bool sendCommand(uint8_t func, uint8_t* data, uint8_t dataLen) {
    uint8_t resp[32];
    int len = sendCommandRaw(func, data, dataLen, resp, sizeof(resp));
    if (len >= 4 &&
        resp[0] == 0xC5 &&
        resp[1] == _addr &&
        resp[2] == func) {
      _lastError = resp[3];
      return resp[3] == 0x01;
    }
    _lastError = 0xFF;
    return false;
  }

  // 优化：带重试机制的命令发送
  // maxRetries: 最大重试次数（包括第一次尝试）
  bool sendCommandWithRetry(uint8_t func, uint8_t* data, uint8_t dataLen, uint8_t maxRetries = 2) {
    for (uint8_t i = 0; i <= maxRetries; i++) {
      uint8_t resp[32];
      int len = sendCommandRaw(func, data, dataLen, resp, sizeof(resp));
      if (len >= 4 &&
          resp[0] == 0xC5 &&
          resp[1] == _addr &&
          resp[2] == func) {
        _lastError = resp[3];
        if (resp[3] == 0x01) {
          return true;  // 成功
        }
        // 如果是临时错误，可以重试
        if (resp[3] == 0xE4 || resp[3] == 0xE1) {  // 校验和错误或帧长度错误
          delay(10);
          continue;
        }
        return false;  // 其他错误不重试
      }
      _lastError = 0xFF;
      if (i < maxRetries) {
        delay(20);  // 重试前等待
      }
    }
    return false;
  }

public:
  MotorDriver(uint8_t addr, Stream* serial) : _addr(addr), _serial(serial), _lastError(0) {}

  // 获取最后一次通信的错误码（可用于调试）
  uint8_t getLastError() const { return _lastError; }

  // 0x00=位置模式，0x02=力矩模式。
  bool setWorkMode(uint8_t mode) {
    return sendCommand(0x62, &mode, 1);
  }

  // 只有驱动器处于使能态时，后续位置/力矩命令才会生效。
  bool enable() {
    uint8_t data = 0x00;
    return sendCommand(0xFA, &data, 1);
  }

  // 功能: stop。
  bool stop() {
    return sendCommand(0xFC, nullptr, 0);
  }

  // 功能: clearFault。
  bool clearFault() {
    return sendCommand(0xF9, nullptr, 0);
  }

  // 功能: setStallProtect。
  bool setStallProtect(bool enable) {
    uint8_t data = enable ? 1 : 0;
    return sendCommand(0x6A, &data, 1);
  }

  // 功能: setStallCurrent。
  bool setStallCurrent(uint16_t current) {
    uint8_t data[2];
    uint16ToBigEndian(current, data);
    return sendCommand(0x6B, data, 2);
  }

  // 功能: setPositionPID。
  bool setPositionPID(uint32_t p, uint32_t i, uint32_t d) {
    uint8_t data[12];
    uint32ToBigEndian(p, &data[0]);
    uint32ToBigEndian(i, &data[4]);
    uint32ToBigEndian(d, &data[8]);
    return sendCommand(0x63, data, 12);
  }

  // V3.3 中 rotateForward = 协议 0x00 = 逆时针。
  // 这里沿用 V3.3 命名，不额外改名，避免和原始实现语义脱节。
  bool rotateForward(float angle, uint16_t speed, uint8_t accel) {
    uint32_t pos = (uint32_t)(angle / 360.0f * 51200.0f + 0.5f);
    if (pos == 0) {
      return false;
    }
    uint8_t data[8];
    data[0] = 0x00;
    data[1] = accel;
    uint16ToBigEndian(speed, &data[2]);
    uint32ToBigEndian(pos, &data[4]);
    return sendCommand(0xF3, data, 8);
  }

  // V3.3 中 rotateBackward = 协议 0x01 = 顺时针。
  bool rotateBackward(float angle, uint16_t speed, uint8_t accel) {
    uint32_t pos = (uint32_t)(angle / 360.0f * 51200.0f + 0.5f);
    if (pos == 0) {
      return false;
    }
    uint8_t data[8];
    data[0] = 0x01;
    data[1] = accel;
    uint16ToBigEndian(speed, &data[2]);
    uint32ToBigEndian(pos, &data[4]);
    return sendCommand(0xF3, data, 8);
  }

  // 力矩模式主要用于手指开合。
  // direction 与机械实际夹紧/松开方向的对应关系由 ArmUnit 解释。
  bool torqueControl(uint8_t direction, uint16_t current) {
    if (current > 3000) {
      current = 3000;
    }
    uint8_t data[3];
    data[0] = direction;
    uint16ToBigEndian(current, &data[1]);
    return sendCommand(0xF0, data, 3);
  }

  // 读取实时位置（返回脉冲数，51200/圈）
  int32_t readPosition() {
    uint8_t resp[16];
    int len = sendCommandRaw(0x2A, nullptr, 0, resp, sizeof(resp));
    if (len >= 9 &&
        resp[0] == 0xC5 &&
        resp[1] == _addr &&
        resp[2] == 0x2A &&
        resp[3] == 0x01) {
      return (int32_t)((resp[4] << 24) | (resp[5] << 16) |
                       (resp[6] << 8) | resp[7]);
    }
    return 0;
  }

  // 到位标志 (0x30)
  bool isTargetReached() {
    uint8_t resp[16];
    int len = sendCommandRaw(0x30, nullptr, 0, resp, sizeof(resp));
    if (len >= 5 &&
        resp[0] == 0xC5 &&
        resp[1] == _addr &&
        resp[2] == 0x30 &&
        resp[3] == 0x01) {
      return resp[4] == 0x01;
    }
    return false;
  }

  // 功能: waitForArrival。
  bool waitForArrival(uint32_t timeoutMs = 3000) {
    unsigned long start = millis();
    unsigned long lastCheck = start;
    
    while (millis() - start < timeoutMs) {
      // 优化：减少轮询频率，从10ms改为50ms
      if (millis() - lastCheck >= 20) {
        if (isTargetReached()) {
          return true;
        }
        lastCheck = millis();
      }
      delay(5);  // 减少延迟，提高响应性
    }
    return false;
  }

  // 读取使能状态 (0x2F) —— 调试用
  bool readEnableState() {
    uint8_t resp[16];
    int len = sendCommandRaw(0x2F, nullptr, 0, resp, sizeof(resp));
    if (len >= 5 &&
        resp[0] == 0xC5 &&
        resp[1] == _addr &&
        resp[2] == 0x2F &&
        resp[3] == 0x01) {
      // 根据手册：0x00 表示使能电机，0x01 表示失能电机
      return (resp[4] == 0x00);
    }
    return false;
  }

  // 读取堵转标志 (0x2D) —— 调试用
  bool readStallFlag() {
    uint8_t resp[16];
    int len = sendCommandRaw(0x2D, nullptr, 0, resp, sizeof(resp));
    if (len >= 5 &&
        resp[0] == 0xC5 &&
        resp[1] == _addr &&
        resp[2] == 0x2D &&
        resp[3] == 0x01) {
      return (resp[4] == 0x01);
    }
    return false;
  }

  // 读取运行状态 (0x2C) —— 调试用
  uint8_t readRunState() {
    uint8_t resp[16];
    int len = sendCommandRaw(0x2C, nullptr, 0, resp, sizeof(resp));
    if (len >= 5 &&
        resp[0] == 0xC5 &&
        resp[1] == _addr &&
        resp[2] == 0x2C &&
        resp[3] == 0x01) {
      return resp[4];
    }
    return 0xFF;
  }
};

class ArmUnit {
private:
  MotorDriver* _arm;
  MotorDriver* _finger;
  bool _fingerGripState;
  uint16_t _gripTorque;
  uint16_t _releaseTorque;

public:
  ArmUnit(MotorDriver* arm, MotorDriver* finger,
          uint16_t gripTorque, uint16_t releaseTorque)
    : _arm(arm),
      _finger(finger),
      _fingerGripState(false),
      _gripTorque(gripTorque),
      _releaseTorque(releaseTorque) {}

  // 初始化单侧机构：
  // - 手臂工作在位置模式
  // - 手指工作在力矩模式
  // - 使能两台驱动器
  // - 按 V3.3 的思路设置堵转参数和 PID
  bool begin() {
    bool armModeOk = _arm->setWorkMode(0x00);
    uint8_t armModeErr = _arm->getLastError();
    bool fingerModeOk = _finger->setWorkMode(0x02);
    uint8_t fingerModeErr = _finger->getLastError();
    bool armEnableOk = _arm->enable();
    uint8_t armEnableErr = _arm->getLastError();
    bool fingerEnableOk = _finger->enable();
    uint8_t fingerEnableErr = _finger->getLastError();

    // 这三项在部分驱动固件上可能返回失败，但不应阻断基础动作。
    bool stallProtectOk = _finger->setStallProtect(STALL_PROTECT_EN);
    uint8_t stallProtectErr = _finger->getLastError();
    bool stallCurrentOk = _finger->setStallCurrent(STALL_CURRENT);
    uint8_t stallCurrentErr = _finger->getLastError();
    bool pidOk = _arm->setPositionPID(ARM_PID_P, ARM_PID_I, ARM_PID_D);
    uint8_t pidErr = _arm->getLastError();

    LOG_PRINTF("[V33:init] armMode=%d fingerMode=%d armEnable=%d fingerEnable=%d\n",
           armModeOk, fingerModeOk, armEnableOk, fingerEnableOk);
    LOG_PRINTF("[V33:init] armErr mode=0x%02X enable=0x%02X | fingerErr mode=0x%02X enable=0x%02X\n",
           armModeErr, armEnableErr, fingerModeErr, fingerEnableErr);
    LOG_PRINTF("[V33:init] optional stallProtect=%d stallCurrent=%d pid=%d\n",
           stallProtectOk, stallCurrentOk, pidOk);
    LOG_PRINTF("[V33:init] optionalErr stallProtect=0x%02X stallCurrent=0x%02X pid=0x%02X\n",
           stallProtectErr, stallCurrentErr, pidErr);

    return armModeOk && fingerModeOk && armEnableOk && fingerEnableOk;
  }

  // 直接复用 V3.3 的手指初始化动作：
  // 1. 先夹紧建立机械参考
  // 2. 切位置模式张开一个固定角度
  // 3. 回到力矩模式并将力矩归零
  // 这一步之后，软件把手指状态记录为“张开”。
  void fingerInit() {
    _finger->clearFault();
    // _finger->torqueControl(0, _gripTorque);
    setFinger(true);
    delay(200);

    _finger->setWorkMode(0x00);
    delay(50);
    _finger->rotateBackward(FINGER_INIT_OPEN_ANGLE, 30, 30);
    //_finger->waitForArrival(2000);

    _finger->setWorkMode(0x02);
    //delay(50);
    _finger->torqueControl(0, 0);
    _fingerGripState = false;
    delay(200);
  }

  // 手指开合不是一个“独立事件”：
  // 由于机械耦合，手指施加力矩后，手臂可能会被带偏一点点。
  // 所以这里会：
  // 1. 先读手臂初始位置；
  // 2. 发手指力矩；
  // 3. 再读手臂当前位置；
  // 4. 如果偏移超过阈值，则对手臂做反向补偿。
  void setFinger(bool grip) {
    int32_t initArmPos = _arm->readPosition();
    _finger->clearFault();
    delay(10);  // 恢复：给软件串口足够的响应时间
    
    uint8_t dir = grip ? 0 : 1;
    uint16_t current = grip ? _gripTorque : _releaseTorque;
    if (!_finger->torqueControl(dir, current)) {
      return;
    }
    
    _fingerGripState = grip;
    
    // 优化：动态等待时间，根据力矩大小调整
    // 增加最小等待时间，确保夹紧动作完成
    uint16_t waitTime = (current > 200) ? 80 : 50;
    delay(waitTime);
    
    int32_t currentArmPos = _arm->readPosition();
    int32_t error = currentArmPos - initArmPos;
    
    //优化：提高补偿阈值，减少不必要的补偿
    if (abs(error) > POS_COMP_THRESHOLD * 2) {
      float compAngle = (float)abs(error) / 51200.0f * 360.0f;
      if (error > 0) {
        _arm->rotateBackward(compAngle, 200, 100);
      } else {
        _arm->rotateForward(compAngle, 200, 100);
      }
      _arm->waitForArrival(70);  // 恢复：增加补偿等待时间
    }
    delay(20);  // 恢复：最后添加短延迟，确保动作稳定
  }

  // 这里只记录“软件认为当前是否夹紧”，
  // 便于上层决定接下来手臂允许采用哪种物理方向。
  bool isGripping() const {
    return _fingerGripState;
  }

  // direction=true 表示逻辑逆时针，false 表示逻辑顺时针。
  // 但真正发给驱动器的方向，必须结合当前手指状态决定：
  // - 夹紧时：只允许一类物理方向；
  // - 松开时：只允许另一类物理方向。
  // 因此这里可能把 90° 转成 270°，以得到同样的逻辑姿态变化。
  // 手臂旋转（带方向约束 + 位置闭环补偿）
  void armRotate(float angle, bool direction, uint16_t speed = 4000, uint8_t accel = 1000) {
    if (angle < 0.1f) return;

    // 根据手指状态确定允许方向，若冲突则转换
    bool actualDir = direction;
    float actualAngle = angle;
    const char* dirStr;

    if (_fingerGripState) {
      // 夹紧状态：只允许顺时针
      if (direction == false) { // 请求逆时针 → 转为顺时针 (360-angle)
        actualDir = true;
        actualAngle = 360.0f - angle;
        dirStr = "顺时针(转换)";
      } else {
        actualDir = true;   // 保持顺时针
        dirStr = "顺时针";
      }
    } else {
      // 张开状态：只允许逆时针
      if (direction == true) { // 请求顺时针 → 转为逆时针 (360-angle)
        actualDir = false;
        actualAngle = 360.0f - angle;
        dirStr = "逆时针(转换)";
      } else {
        actualDir = false;  // 保持逆时针
        dirStr = "逆时针";
      }
    }

    // 优化：计算期望完成时间（基于速度）
    // 时间(ms) = (角度 / 360) * (60000 / RPM) + 加速时间
    uint32_t waitTime = (uint32_t)((actualAngle / 360.0f) * (60000.0f / speed) + 50);

    // 执行手臂旋转
    bool ok;
    if (actualDir) {
      ok = _arm->rotateForward(actualAngle, speed, accel);
    } else {
      ok = _arm->rotateBackward(actualAngle, speed, accel);
    }
    
    if (!ok) {
      LOG_PRINTF("  手臂旋转指令发送失败！错误码: 0x%02X\n", _arm->getLastError());
      // 若堵转则尝试清除故障
      if (_arm->readStallFlag()) {
        LOG_PRINTLN("  检测到堵转标志，尝试清除...");
        _arm->clearFault();
      }
      return;
    }

    // 优化：使用动态等待时间
    if (!_arm->waitForArrival(waitTime)) {
      LOG_PRINTF("  手臂旋转未在 %lu ms 内到位，继续读取位置\n", waitTime);
    }
  }
};

// ========== 全局对象定义（必须在类定义之后） ==========
static MotorDriver motor1(ADDR_ARM1, &serialM1);
static MotorDriver motor2(ADDR_FINGER1, &serialM2);
static MotorDriver motor3(ADDR_ARM2, &serialM3);
static MotorDriver motor4(ADDR_FINGER2, &serialM4);

static ArmUnit leftArm(&motor1, &motor2, GRIP_TORQUE, RELEASE_TORQUE);
static ArmUnit rightArm(&motor3, &motor4, GRIP_TORQUE, RELEASE_TORQUE);
static bool g_left_online = false;
static bool g_right_online = false;

// 对外暴露的初始化入口。
bool v33_begin() {
  LOG_PRINTLN("[V33:init] start");
  serialM1.begin(115200, SERIAL_8N1, M1_RX, M1_TX);
  serialM2.begin(115200, SERIAL_8N1, M2_RX, M2_TX);
  serialM3.begin(9600);
  serialM4.begin(9600);
  delay(500);

  LOG_PRINTLN("[V33:init] left arm begin...");
  bool okLeft = leftArm.begin();
  g_left_online = okLeft;
  LOG_PRINTF("[V33:init] left result=%d\n", okLeft);

  LOG_PRINTLN("[V33:init] right arm begin...");
  bool okRight = rightArm.begin();
  g_right_online = okRight;
  LOG_PRINTF("[V33:init] right result=%d\n", okRight);

  // 直接读取一次使能状态，辅助判断是通信失败还是配置命令不兼容。
  bool m1Enabled = motor1.readEnableState();
  bool m2Enabled = motor2.readEnableState();
  bool m3Enabled = motor3.readEnableState();
  bool m4Enabled = motor4.readEnableState();
  LOG_PRINTF("[V33:init] enable state m1=%d m2=%d m3=%d m4=%d\n",
             m1Enabled, m2Enabled, m3Enabled, m4Enabled);

  // 启动阶段不做额外转动测试，避免在初始化阶段引入机械干扰。

  return okLeft && okRight;
}

// 以下函数是供 control 层直接调用的“最小接口集”。
void v33_left_finger_init() {
  leftArm.fingerInit();
}

// 功能: v33_right_finger_init。
void v33_right_finger_init() {
  rightArm.fingerInit();
}

// 功能: v33_left_finger。
void v33_left_finger(bool grip) {
  leftArm.setFinger(grip);
}

// 功能: v33_right_finger。
void v33_right_finger(bool grip) {
  rightArm.setFinger(grip);
}

// 功能: v33_left_arm_rotate。
void v33_left_arm_rotate(bool anticlockwise, float angle, uint16_t speed, uint8_t accel) {
  leftArm.armRotate(angle, anticlockwise, speed, accel);
}

// 功能: v33_right_arm_rotate。
void v33_right_arm_rotate(bool anticlockwise, float angle, uint16_t speed, uint8_t accel) {
  rightArm.armRotate(angle, anticlockwise, speed, accel);
}

// 功能: v33_print_diag。
void v33_print_diag() {
  bool m1Enabled = motor1.readEnableState();
  bool m2Enabled = motor2.readEnableState();
  bool m3Enabled = motor3.readEnableState();
  bool m4Enabled = motor4.readEnableState();
  LOG_PRINTF("[V33:diag] online left=%d right=%d\n", g_left_online, g_right_online);
  LOG_PRINTF("[V33:diag] enable m1=%d m2=%d m3=%d m4=%d\n",
             m1Enabled, m2Enabled, m3Enabled, m4Enabled);
}

// 功能: v33_left_online。
bool v33_left_online() {
  return g_left_online;
}

// 功能: v33_right_online。
bool v33_right_online() {
  return g_right_online;
}
