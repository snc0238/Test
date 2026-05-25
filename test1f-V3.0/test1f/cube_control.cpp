#include "cube_control.h"

#include <ctype.h>
#include <string.h>

#include "log_config.h"
#include "v33_robot.h"

// 这一层严格按照 control.txt 的顺序直接调用 V3.3 底层函数。
// 不再把动作映射塞回 V3.3 中间层。
//
// 交接说明：
// - 如果底层串口、协议、补偿逻辑有问题，去看 v33_robot.cpp；
// - 如果某个原语 ZC/YAO/Y2O 顺序不对，优先看本文件；
// - 如果求解字符串本身不对，去看 cube_solver_esp32 / solve.c。
//
// 这里故意把每个原语写成“展开后的步骤”，而不是再抽象成状态机，
// 是为了让后续调试时能一眼对照 control.txt 逐步检查。

struct Vec3 {
  int x;
  int y;
  int z;

  bool operator==(const Vec3& o) const {
    return x == o.x && y == o.y && z == o.z;
  }

  Vec3 operator-() const { return {-x, -y, -z}; }
};

static const Vec3 V_U = {0, 0, 1};
static const Vec3 V_D = {0, 0, -1};
static const Vec3 V_F = {1, 0, 0};
static const Vec3 V_B = {-1, 0, 0};
static const Vec3 V_L = {0, -1, 0};
static const Vec3 V_R = {0, 1, 0};

struct ArmState {
  Vec3 left;
  Vec3 right;

  // 功能: init。
  void init() {
    left = V_F;
    right = V_R;
  }

  Vec3 cross() const {
    return {
      left.y * right.z - left.z * right.y,
      left.z * right.x - left.x * right.z,
      left.x * right.y - left.y * right.x
    };
  }
};

static ArmState g_state;

// 功能: dot。
static int dot(const Vec3& a, const Vec3& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

// 功能: cross_vec。
static Vec3 cross_vec(const Vec3& a, const Vec3& b) {
  return {
    a.y * b.z - a.z * b.y,
    a.z * b.x - a.x * b.z,
    a.x * b.y - a.y * b.x
  };
}

// 功能: rotate_about_axis。
static void rotate_about_axis(Vec3& v, const Vec3& axis, int deg) {
  const int axisDot = dot(axis, v);
  const Vec3 axv = cross_vec(axis, v);

  switch (deg) {
    case 90:
      v = {
        axv.x + axis.x * axisDot,
        axv.y + axis.y * axisDot,
        axv.z + axis.z * axisDot
      };
      break;
    case -90:
      v = {
        -axv.x + axis.x * axisDot,
        -axv.y + axis.y * axisDot,
        -axv.z + axis.z * axisDot
      };
      break;
    case 180:
    case -180:
      v = {
        -v.x + 2 * axis.x * axisDot,
        -v.y + 2 * axis.y * axisDot,
        -v.z + 2 * axis.z * axisDot
      };
      break;
    default:
      break;
  }
}

// 功能: rotateX。
static void rotateX(Vec3& v, int deg) {
  int x = v.x;
  int y = v.y;
  int z = v.z;

  switch (deg) {
    case 90:
      v = {x, -z, y};
      break;
    case -90:
      v = {x, z, -y};
      break;
    case 180:
    case -180:
      v = {x, -y, -z};
      break;
    default:
      break;
  }
}

// 功能: rotateY。
static void rotateY(Vec3& v, int deg) {
  int x = v.x;
  int y = v.y;
  int z = v.z;

  switch (deg) {
    case 90:
      v = {z, y, -x};
      break;
    case -90:
      v = {-z, y, x};
      break;
    case 180:
    case -180:
      v = {-x, y, -z};
      break;
    default:
      break;
  }
}

// 功能: rotateZ。
static void rotateZ(Vec3& v, int deg) {
  int x = v.x;
  int y = v.y;
  int z = v.z;

  switch (deg) {
    case 90:
      v = {-y, x, z};
      break;
    case -90:
      v = {y, -x, z};
      break;
    case 180:
    case -180:
      v = {-x, -y, z};
      break;
    default:
      break;
  }
}

enum PrimitiveId {
  PR_ZC,
  PR_ZA,
  PR_Z2,
  PR_ZCO,
  PR_ZAO,
  PR_Z2O,
  PR_YC,
  PR_YA,
  PR_Y2,
  PR_YCO,
  PR_YAO,
  PR_Y2O,
  PR_INVALID
};

enum StepTag {
  STEP_NONE,
  STEP_LEFT_OPEN,
  STEP_LEFT_CLOSE,
  STEP_RIGHT_OPEN,
  STEP_RIGHT_CLOSE,
  STEP_LEFT_ARM_CW_90,
  STEP_LEFT_ARM_CCW_90,
  STEP_LEFT_ARM_CW_180,
  STEP_RIGHT_ARM_CW_90,
  STEP_RIGHT_ARM_CCW_90,
  STEP_RIGHT_ARM_CW_180
};

struct Step {
  StepTag tag;
  void (*fn)();
};

struct PrimitiveDef {
  const char* name;
  const Step* steps;
  uint8_t stepCount;
  bool updatesOrientation;
  int16_t orientDeg;
};

static bool g_left_open = true;
static bool g_right_open = true;

static void leftFingerCW();
static void leftFingerCCW();
static void rightFingerCW();
static void rightFingerCCW();
static void leftArmCW(float angle);
static void leftArmCCW(float angle);
static void rightArmCW(float angle);
static void rightArmCCW(float angle);

static void do_left_open() { leftFingerCW(); }
static void do_left_close() { leftFingerCCW(); }
static void do_right_open() { rightFingerCW(); }
static void do_right_close() { rightFingerCCW(); }
static void do_left_arm_cw_90() { leftArmCW(90.0f); }
static void do_left_arm_ccw_90() { leftArmCCW(90.0f); }
static void do_left_arm_cw_180() { leftArmCW(180.0f); }
static void do_right_arm_cw_90() { rightArmCW(90.0f); }
static void do_right_arm_ccw_90() { rightArmCCW(90.0f); }
static void do_right_arm_cw_180() { rightArmCW(180.0f); }

static const Step STEPS_ZA[] = {
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_OPEN, do_right_open},
  {STEP_LEFT_ARM_CW_90, do_left_arm_cw_90},
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_OPEN, do_left_open},
  {STEP_LEFT_ARM_CCW_90, do_left_arm_ccw_90},
  {STEP_LEFT_CLOSE, do_left_close}
};

static const Step STEPS_ZAO[] = {
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_ARM_CW_90, do_left_arm_cw_90},
  {STEP_LEFT_OPEN, do_left_open},
  {STEP_LEFT_ARM_CCW_90, do_left_arm_ccw_90},
  {STEP_LEFT_CLOSE, do_left_close}
};

static const Step STEPS_ZC[] = {
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_OPEN, do_right_open},
  {STEP_LEFT_ARM_CCW_90, do_left_arm_ccw_90},
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_OPEN, do_left_open},
  {STEP_LEFT_ARM_CW_90, do_left_arm_cw_90},
  {STEP_LEFT_CLOSE, do_left_close}
};

static const Step STEPS_ZCO[] = {
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_ARM_CCW_90, do_left_arm_ccw_90},
  {STEP_LEFT_OPEN, do_left_open},
  {STEP_LEFT_ARM_CW_90, do_left_arm_cw_90},
  {STEP_LEFT_CLOSE, do_left_close}
};

static const Step STEPS_YA[] = {
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_OPEN, do_left_open},
  {STEP_RIGHT_ARM_CW_90, do_right_arm_cw_90},
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_OPEN, do_right_open},
  {STEP_RIGHT_ARM_CCW_90, do_right_arm_ccw_90},
  {STEP_RIGHT_CLOSE, do_right_close}
};

static const Step STEPS_YAO[] = {
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_ARM_CW_90, do_right_arm_cw_90},
  {STEP_RIGHT_OPEN, do_right_open},
  {STEP_RIGHT_ARM_CCW_90, do_right_arm_ccw_90},
  {STEP_RIGHT_CLOSE, do_right_close}
};

static const Step STEPS_YC[] = {
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_OPEN, do_left_open},
  {STEP_RIGHT_ARM_CCW_90, do_right_arm_ccw_90},
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_OPEN, do_right_open},
  {STEP_RIGHT_ARM_CW_90, do_right_arm_cw_90},
  {STEP_RIGHT_CLOSE, do_right_close}
};

static const Step STEPS_YCO[] = {
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_ARM_CCW_90, do_right_arm_ccw_90},
  {STEP_RIGHT_OPEN, do_right_open},
  {STEP_RIGHT_ARM_CW_90, do_right_arm_cw_90},
  {STEP_RIGHT_CLOSE, do_right_close}
};

static const Step STEPS_Z2[] = {
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_RIGHT_OPEN, do_right_open},
  {STEP_LEFT_ARM_CW_180, do_left_arm_cw_180},
  {STEP_RIGHT_CLOSE, do_right_close}
};

static const Step STEPS_Z2O[] = {
  {STEP_LEFT_CLOSE, do_left_close},
  {STEP_LEFT_ARM_CW_180, do_left_arm_cw_180}
};

static const Step STEPS_Y2[] = {
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_LEFT_OPEN, do_left_open},
  {STEP_RIGHT_ARM_CW_180, do_right_arm_cw_180},
  {STEP_LEFT_CLOSE, do_left_close}
};

static const Step STEPS_Y2O[] = {
  {STEP_RIGHT_CLOSE, do_right_close},
  {STEP_RIGHT_ARM_CW_180, do_right_arm_cw_180}
};

static const PrimitiveDef PRIMITIVES[] = {
  {"ZC", STEPS_ZC, (uint8_t)(sizeof(STEPS_ZC) / sizeof(STEPS_ZC[0])), true, -90},
  {"ZA", STEPS_ZA, (uint8_t)(sizeof(STEPS_ZA) / sizeof(STEPS_ZA[0])), true, 90},
  {"Z2", STEPS_Z2, (uint8_t)(sizeof(STEPS_Z2) / sizeof(STEPS_Z2[0])), true, 180},
  {"ZCO", STEPS_ZCO, (uint8_t)(sizeof(STEPS_ZCO) / sizeof(STEPS_ZCO[0])), false, 0},
  {"ZAO", STEPS_ZAO, (uint8_t)(sizeof(STEPS_ZAO) / sizeof(STEPS_ZAO[0])), false, 0},
  {"Z2O", STEPS_Z2O, (uint8_t)(sizeof(STEPS_Z2O) / sizeof(STEPS_Z2O[0])), false, 0},
  {"YC", STEPS_YC, (uint8_t)(sizeof(STEPS_YC) / sizeof(STEPS_YC[0])), true, -90},
  {"YA", STEPS_YA, (uint8_t)(sizeof(STEPS_YA) / sizeof(STEPS_YA[0])), true, 90},
  {"Y2", STEPS_Y2, (uint8_t)(sizeof(STEPS_Y2) / sizeof(STEPS_Y2[0])), true, 180},
  {"YCO", STEPS_YCO, (uint8_t)(sizeof(STEPS_YCO) / sizeof(STEPS_YCO[0])), false, 0},
  {"YAO", STEPS_YAO, (uint8_t)(sizeof(STEPS_YAO) / sizeof(STEPS_YAO[0])), false, 0},
  {"Y2O", STEPS_Y2O, (uint8_t)(sizeof(STEPS_Y2O) / sizeof(STEPS_Y2O[0])), false, 0},
};

static const uint16_t MAX_PLAN_SIZE = 512;
static PrimitiveId g_plan[MAX_PLAN_SIZE];
static uint16_t g_plan_size = 0;
static Vec3 g_plan_left_before[MAX_PLAN_SIZE];
static Vec3 g_plan_right_before[MAX_PLAN_SIZE];

// 功能: face_label。
static const char* face_label(const Vec3& v) {
  if (v == V_U) {
    return "U";
  }
  if (v == V_D) {
    return "D";
  }
  if (v == V_F) {
    return "F";
  }
  if (v == V_B) {
    return "B";
  }
  if (v == V_L) {
    return "L";
  }
  if (v == V_R) {
    return "R";
  }
  return "?";
}

// 功能: primitive_name。
static const char* primitive_name(PrimitiveId id) {
  if (id < 0 || id >= PR_INVALID) {
    return "INVALID";
  }
  return PRIMITIVES[(int)id].name;
}

// 功能: step_desc。
static const char* step_desc(StepTag tag) {
  switch (tag) {
    case STEP_LEFT_OPEN:
      return "M2 左手指松开";
    case STEP_LEFT_CLOSE:
      return "M2 左手指夹紧";
    case STEP_RIGHT_OPEN:
      return "M4 右手指松开";
    case STEP_RIGHT_CLOSE:
      return "M4 右手指夹紧";
    case STEP_LEFT_ARM_CW_90:
      return "M1 左臂顺时针 90";
    case STEP_LEFT_ARM_CCW_90:
      return "M1 左臂逆时针 90";
    case STEP_LEFT_ARM_CW_180:
      return "M1 左臂顺时针 180";
    case STEP_RIGHT_ARM_CW_90:
      return "M3 右臂顺时针 90";
    case STEP_RIGHT_ARM_CCW_90:
      return "M3 右臂逆时针 90";
    case STEP_RIGHT_ARM_CW_180:
      return "M3 右臂顺时针 180";
    case STEP_NONE:
    default:
      return "UNKNOWN";
  }
}

// 功能: print_plan_summary。
static void print_plan_summary() {
  LOG_PRINTF("[执行计划] 原语数量: %u\n", g_plan_size);
  LOG_PRINT("[执行计划] 原语序列: ");
  for (uint16_t i = 0; i < g_plan_size; ++i) {
    LOG_PRINT(primitive_name(g_plan[i]));
    if (i + 1 < g_plan_size) {
      LOG_PRINT(" -> ");
    }
  }
  LOG_PRINTLN();
}

// 功能: update_orientation_state。
static void update_orientation_state(PrimitiveId id) {
  switch (id) {
    case PR_ZC:
      rotate_about_axis(g_state.right, g_state.left, -90);
      break;
    case PR_ZA:
      rotate_about_axis(g_state.right, g_state.left, 90);
      break;
    case PR_Z2:
      rotate_about_axis(g_state.right, g_state.left, 180);
      break;
    case PR_YC:
      rotate_about_axis(g_state.left, g_state.right, -90);
      break;
    case PR_YA:
      rotate_about_axis(g_state.left, g_state.right, 90);
      break;
    case PR_Y2:
      rotate_about_axis(g_state.left, g_state.right, 180);
      break;
    default:
      break;
  }
}

// 功能: append_primitive。
static bool append_primitive(PrimitiveId id) {
  if (id < 0 || id >= PR_INVALID) {
    return false;
  }
  if (g_plan_size >= MAX_PLAN_SIZE) {
    return false;
  }
  g_plan_left_before[g_plan_size] = g_state.left;
  g_plan_right_before[g_plan_size] = g_state.right;
  g_plan[g_plan_size++] = id;

  const Vec3 leftBefore = g_state.left;
  const Vec3 rightBefore = g_state.right;
  const PrimitiveDef& p = PRIMITIVES[(int)id];
  if (p.updatesOrientation) {
    update_orientation_state(id);
    LOG_PRINTF("[状态更新] %s: 左 %s->%s, 右 %s->%s\n",
               primitive_name(id),
               face_label(leftBefore),
               face_label(g_state.left),
               face_label(rightBefore),
               face_label(g_state.right));
  }
  return true;
}

// 功能: update_finger_state。
static void update_finger_state(StepTag tag) {
  if (tag == STEP_LEFT_OPEN) {
    g_left_open = true;
  } else if (tag == STEP_LEFT_CLOSE) {
    g_left_open = false;
  } else if (tag == STEP_RIGHT_OPEN) {
    g_right_open = true;
  } else if (tag == STEP_RIGHT_CLOSE) {
    g_right_open = false;
  }
}

// 判断某原语执行时是否"一开始就需要左手松开"
// 特征：YA/Y2/YC 的前两步是 RIGHT_CLOSE -> LEFT_OPEN
static bool primitive_needs_left_open_at_start(const PrimitiveDef& p) {
  return (p.stepCount >= 2 &&
          p.steps[0].tag == STEP_RIGHT_CLOSE &&
          p.steps[1].tag == STEP_LEFT_OPEN);
}

// 判断某原语执行时是否"一开始就需要右手松开"
// 特征：ZA/Z2/ZC 的前两步是 LEFT_CLOSE -> RIGHT_OPEN
static bool primitive_needs_right_open_at_start(const PrimitiveDef& p) {
  return (p.stepCount >= 2 &&
          p.steps[0].tag == STEP_LEFT_CLOSE &&
          p.steps[1].tag == STEP_RIGHT_OPEN);
}

// 判断原语最后一步是否是某手指夹紧
static bool ends_with_left_close(const PrimitiveDef& p) {
  return p.stepCount > 0 && p.steps[p.stepCount - 1].tag == STEP_LEFT_CLOSE;
}
static bool ends_with_right_close(const PrimitiveDef& p) {
  return p.stepCount > 0 && p.steps[p.stepCount - 1].tag == STEP_RIGHT_CLOSE;
}

static bool can_skip_boundary(const PrimitiveDef& curr, const PrimitiveDef& next,
                              uint8_t* skipTail, uint8_t* skipHead) {
  *skipTail = 0;
  *skipHead = 0;
  if (curr.stepCount == 0 || next.stepCount == 0) {
    return false;
  }

  StepTag tail = curr.steps[curr.stepCount - 1].tag;
  StepTag head = next.steps[0].tag;
  bool leftCancel = (tail == STEP_LEFT_CLOSE && head == STEP_LEFT_OPEN);
  bool rightCancel = (tail == STEP_RIGHT_CLOSE && head == STEP_RIGHT_OPEN);
  if (leftCancel || rightCancel) {
    *skipTail = 1;
    *skipHead = 1;
    return true;
  }
  return false;
}

// 优化：判断操作类型
static bool is_arm_operation(StepTag tag) {
  return (tag >= STEP_LEFT_ARM_CW_90 && tag <= STEP_RIGHT_ARM_CW_180);
}

static bool is_finger_operation(StepTag tag) {
  return (tag == STEP_LEFT_OPEN || tag == STEP_LEFT_CLOSE ||
          tag == STEP_RIGHT_OPEN || tag == STEP_RIGHT_CLOSE);
}

// 优化：等待电机操作完成
static void wait_for_operation(StepTag tag) {
  if (is_arm_operation(tag)) {
    // 手臂操作：等待动态计算的时间（已经在armRotate中处理）
    // 这里添加一个额外的安全等待
    delay(20);
  } else if (is_finger_operation(tag)) {
    // 手指操作：固定等待100ms
    delay(60);
  }
}

// 功能: execute_planned_primitives。
static bool execute_planned_primitives() {
  print_plan_summary();

  bool currLeftOpen = g_left_open;
  bool currRightOpen = g_right_open;
  uint8_t pendingSkipHead = 0;
  uint16_t opIndex = 0;

  for (uint16_t i = 0; i < g_plan_size; ++i) {
    const PrimitiveDef& curr = PRIMITIVES[(int)g_plan[i]];
    uint8_t effectiveCount = curr.stepCount;

    // ========== Look-ahead 尾部裁剪 ==========
    if (i + 1 < g_plan_size && effectiveCount > 0) {
      const PrimitiveDef& next = PRIMITIVES[(int)g_plan[i + 1]];
      StepTag tail = curr.steps[effectiveCount - 1].tag;

      // 情况 A：经典的同指 CLOSE->OPEN 边界抵消
      StepTag head = next.steps[0].tag;
      if ((tail == STEP_LEFT_CLOSE && head == STEP_LEFT_OPEN) ||
          (tail == STEP_RIGHT_CLOSE && head == STEP_RIGHT_OPEN)) {
        effectiveCount--;
        pendingSkipHead = 1;
         LOG_PRINTF("[优化] 边界 %s -> %s: 抵消 %s -> %s\n",
               curr.name, next.name, step_desc(tail), step_desc(head));
      }
      // 情况 B：当前末尾夹紧，但下一步需要该手指提前松开
      else if (tail == STEP_LEFT_CLOSE &&
               primitive_needs_left_open_at_start(next)) {
        effectiveCount--;
         LOG_PRINTF("[优化] %s 省略末尾左夹紧，下一步 %s 需左手松开\n",
               curr.name, next.name);
      }
      else if (tail == STEP_RIGHT_CLOSE &&
               primitive_needs_right_open_at_start(next)) {
        effectiveCount--;
         LOG_PRINTF("[优化] %s 省略末尾右夹紧，下一步 %s 需右手松开\n",
               curr.name, next.name);
      }
    }

    // ========== 头部跳过（含 pendingSkipHead + 冗余状态匹配） ==========
    uint8_t start = pendingSkipHead;
    pendingSkipHead = 0;

    while (start < effectiveCount) {
      StepTag tag = curr.steps[start].tag;
      bool redundant = false;

      if (tag == STEP_LEFT_CLOSE && !currLeftOpen) {
        redundant = true;
      } else if (tag == STEP_LEFT_OPEN && currLeftOpen) {
        redundant = true;
      } else if (tag == STEP_RIGHT_CLOSE && !currRightOpen) {
        redundant = true;
      } else if (tag == STEP_RIGHT_OPEN && currRightOpen) {
        redundant = true;
      }

      if (redundant) {
        LOG_PRINTF("[优化] 跳过冗余头部步骤: %s\n", step_desc(tag));
        start++;
      } else {
        break;
      }
    }

    // ========== 执行本原语的有效步骤 ==========
    if (start < effectiveCount) {
      LOG_PRINTF("[原语 %u/%u] %s (执行 step %u..%u, 原步数=%u)\n",
                 i + 1, g_plan_size, curr.name,
                 start, effectiveCount - 1, curr.stepCount);
      LOG_PRINTF("  [姿态] 左=%s 右=%s\n",
                 face_label(g_plan_left_before[i]),
                 face_label(g_plan_right_before[i]));
    }

    for (uint8_t j = start; j < effectiveCount; ++j) {
      const Step& s = curr.steps[j];
      ++opIndex;
      LOG_PRINTF("  [电机操作 %u] %s\n", opIndex, step_desc(s.tag));
      s.fn();

      // 精确追踪手指状态
      switch (s.tag) {
        case STEP_LEFT_OPEN:   currLeftOpen = true;  break;
        case STEP_LEFT_CLOSE:  currLeftOpen = false; break;
        case STEP_RIGHT_OPEN:  currRightOpen = true; break;
        case STEP_RIGHT_CLOSE: currRightOpen = false; break;
        default: break;
      }
    }
  }

  // 回写全局状态
  g_left_open = currLeftOpen;
  g_right_open = currRightOpen;
  LOG_PRINTF("[执行完成] 电机操作总数: %u\n", opIndex);
  return true;
}

// 功能: append_left_turn。
static bool append_left_turn(bool cw, bool dbl) {
  if (dbl) {
    return append_primitive(PR_Z2O);
  }
  return append_primitive(cw ? PR_ZAO : PR_ZCO);
}

// 功能: append_right_turn。
static bool append_right_turn(bool cw, bool dbl) {
  if (dbl) {
    return append_primitive(PR_Y2O);
  }
  return append_primitive(cw ? PR_YAO : PR_YCO);
}

// 功能: plan_face_move。
static bool plan_face_move(const Vec3& t, bool clockwise, bool doubleTurn) {
  const Vec3 a = g_state.left;
  const Vec3 b = g_state.right;

  if (t == a) {
    return append_left_turn(clockwise, doubleTurn);
  }
  if (t == b) {
    return append_right_turn(clockwise, doubleTurn);
  }

  const Vec3 c = g_state.cross();
  const int cv = dot(c, t);

  // (a x b) · v != 0 : 目标面在前/后，先用 ZC/ZA 把目标面转到右臂。
  if (cv != 0) {
    if (c == t) {
      return append_primitive(PR_ZA) && append_right_turn(clockwise, doubleTurn);
    }
    return append_primitive(PR_ZC) && append_right_turn(clockwise, doubleTurn);
  }

  // (a x b) · v == 0 : 目标面与某一手臂平行，判断在左上/右上。
  if (t == -a) {
    return append_primitive(PR_Y2) && append_left_turn(clockwise, doubleTurn);
  }
  if (t == -b) {
    return append_primitive(PR_Z2) && append_right_turn(clockwise, doubleTurn);
  }

  return false;
}

// 功能: token_equals_ignore_case。
static bool token_equals_ignore_case(const char* a, const char* b) {
  if (a == nullptr || b == nullptr) {
    return false;
  }
  uint8_t i = 0;
  while (a[i] != '\0' && b[i] != '\0') {
    if (toupper((unsigned char)a[i]) != toupper((unsigned char)b[i])) {
      return false;
    }
    ++i;
  }
  return a[i] == '\0' && b[i] == '\0';
}

// 功能: parse_primitive_token。
static bool parse_primitive_token(const char* token, PrimitiveId* out) {
  if (token == nullptr || out == nullptr) {
    return false;
  }
  if (token_equals_ignore_case(token, "ZC")) {
    *out = PR_ZC;
    return true;
  }
  if (token_equals_ignore_case(token, "ZA")) {
    *out = PR_ZA;
    return true;
  }
  if (token_equals_ignore_case(token, "Z2")) {
    *out = PR_Z2;
    return true;
  }
  if (token_equals_ignore_case(token, "ZCO")) {
    *out = PR_ZCO;
    return true;
  }
  if (token_equals_ignore_case(token, "ZAO")) {
    *out = PR_ZAO;
    return true;
  }
  if (token_equals_ignore_case(token, "Z2O")) {
    *out = PR_Z2O;
    return true;
  }
  if (token_equals_ignore_case(token, "YC")) {
    *out = PR_YC;
    return true;
  }
  if (token_equals_ignore_case(token, "YA")) {
    *out = PR_YA;
    return true;
  }
  if (token_equals_ignore_case(token, "Y2")) {
    *out = PR_Y2;
    return true;
  }
  if (token_equals_ignore_case(token, "YCO")) {
    *out = PR_YCO;
    return true;
  }
  if (token_equals_ignore_case(token, "YAO")) {
    *out = PR_YAO;
    return true;
  }
  if (token_equals_ignore_case(token, "Y2O")) {
    *out = PR_Y2O;
    return true;
  }
  return false;
}

// 功能: has_prime。
static bool has_prime(const char* token) {
  for (uint8_t i = 1; token[i] != '\0'; ++i) {
    if (token[i] == '\'') {
      return true;
    }
  }
  return false;
}

// 功能: plan_cube_move。
static bool plan_cube_move(const char* token) {
  if (token == nullptr || token[0] == '\0') {
    return false;
  }

  char face = (char)toupper((unsigned char)token[0]);
  bool prime = has_prime(token);
  bool dbl = strchr(token, '2') != nullptr;
  bool cw = !prime;

  switch (face) {
    case 'U':
      return plan_face_move(V_U, cw, dbl);
    case 'D':
      return plan_face_move(V_D, cw, dbl);
    case 'F':
      return plan_face_move(V_F, cw, dbl);
    case 'B':
      return plan_face_move(V_B, cw, dbl);
    case 'L':
      return plan_face_move(V_L, cw, dbl);
    case 'R':
      return plan_face_move(V_R, cw, dbl);
    default:
      return false;
  }
}

// 功能: plan_token。
static bool plan_token(const char* token) {
  if (token == nullptr || token[0] == '\0') {
    return true;
  }

  PrimitiveId primitive;
  if (parse_primitive_token(token, &primitive)) {
    return append_primitive(primitive);
  }
  return plan_cube_move(token);
}

// 下面这些小包装把“control.txt 中的电机顺/逆旋转语义”
// 直接翻译为对 V3.3 底层接口的调用。
// 命名约定：
// - FingerCW / FingerCCW 对应 control.txt 中手指电机顺/逆时针；
// - ArmCW / ArmCCW 对应悬臂电机顺/逆时针。
static void leftFingerCW() { v33_left_finger(false); }
static void leftFingerCCW() { v33_left_finger(true); }
static void rightFingerCW() { v33_right_finger(false); }
static void rightFingerCCW() { v33_right_finger(true); }

static void leftArmCW(float angle) { v33_left_arm_rotate(false, angle); }
static void leftArmCCW(float angle) { v33_left_arm_rotate(true, angle); }
static void rightArmCW(float angle) { v33_right_arm_rotate(false, angle); }
static void rightArmCCW(float angle) { v33_right_arm_rotate(true, angle); }

// 初始化顺序：
// 1. 先初始化 V3.3 底层驱动；
// 2. 再执行一次左右手指初始化；
// 3. 最后让两侧回到“夹紧待命”状态，便于后续直接执行原语。
bool control_begin() {
  bool ok = v33_begin();
  if (!ok) {
    return false;
  }
  control_run_init();
  g_state.init();
  g_left_open = true;
  g_right_open = true;
  g_plan_size = 0;
  //leftFingerCCW();
  //rightFingerCCW();
  return ok;
}

// 功能: control_run_init。
void control_run_init() {
  v33_left_finger_init();
  delay(1000);
  v33_right_finger_init();
  g_state.init();
  g_left_open = true;
  g_right_open = true;
  g_plan_size = 0;
}

// 功能: control_reset_state。
void control_reset_state() {
  g_state.init();
  g_left_open = true;
  g_right_open = true;
  g_plan_size = 0;
}

// 自动判断 token 属于哪一类：
// - 以 Z / Y 开头 -> control 原语
// - 否则按标准魔方动作处理
bool control_execute_token(const char* token) {
  bool ok = control_execute_sequence(token);
  Serial.printf("执行 %s : %s\n", token, ok ? "OK" : "FAIL");
  return ok;
}

// 依次解析并执行整串动作。
// 允许多种分隔符，是为了兼容：
// - control.txt 中用反斜杠表示的组合关系
// - 求解器输出的空格分隔标准动作串
bool control_execute_sequence(const char* sequence) {
  if (sequence == nullptr) {
    return false;
  }

  g_plan_size = 0;
  char token[8];
  uint8_t idx = 0;
  bool allOk = true;

  for (uint16_t i = 0;; ++i) {
    char c = sequence[i];
    bool isDelimiter =
      (c == '\0' || c == ' ' || c == '\t' || c == '\r' || c == '\n' ||
       c == '\\' || c == ',' || c == ';');

    if (isDelimiter) {
      if (idx > 0) {
        token[idx] = '\0';
        allOk = plan_token(token) && allOk;
        idx = 0;
      }
      if (c == '\0') {
        break;
      }
    } else if (idx < sizeof(token) - 1) {
      token[idx++] = c;
    }
  }

  if (!allOk) {
    g_plan_size = 0;
    return false;
  }

  bool runOk = execute_planned_primitives();
  g_plan_size = 0;
  return runOk;
}

// 功能: control_print_help。
void control_print_help(Stream& out) {
  out.println("control 层支持的命令:");
  out.println("  原语: ZC ZA ZCO ZAO Z2 Z2O YC YA YCO YAO Y2 Y2O");
  out.println("  魔方: U D F L R B 以及 U' D2 F2 等");
  out.println("  init: 直接调用 V3.3 的左右手指初始化函数");
}
