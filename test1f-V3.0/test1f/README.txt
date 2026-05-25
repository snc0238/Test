项目说明

`test1f` 是一版重新整理的 Arduino 工程，目标是：
1. 直接复用 `V3.3.txt` 的底层驱动与机械臂函数；
2. 在独立桥接层中按 `control.txt` 的顺序实现 12 个原语和标准魔方动作；
3. 把 `cube_solver_esp32` 求解器整合进同一工程。

整体分层
- 主入口层：`test1f.ino`
  负责串口命令解析、求解器调用、control 层调用。
- control 层：`cube_control.cpp/.h`
  负责把 `control.txt` 中的原语和标准魔方动作映射成底层调用序列。
- V3.3 底层：`v33_robot.cpp/.h`
  负责驱动器协议、手指初始化、手臂旋转和机械耦合补偿。
- 求解层：`cube_solver_esp32.*`、`solve.*`、`table.*`
  负责从 54 位状态求出标准魔方动作字符串。

交接时优先判断“该改哪一层”
- 串口命令、主流程问题：
  改 `test1f.ino`
- `ZC / YAO / U / R2` 这类动作顺序问题：
  改 `cube_control.cpp`
- 串口协议、地址、PID、手指补偿、手臂旋转方向转换问题：
  改 `v33_robot.cpp`
- 求解结果字符串不对：
  改 `cube_solver_esp32.*` 或 `solve.*`

目录结构
- `test1f.ino`
  主入口，负责串口命令、求解器调用和动作执行。
- `v33_robot.cpp/.h`
  从 `V3.3.txt` 整理出的底层模块，只负责驱动器协议与单侧机械臂动作。
- `cube_control.cpp/.h`
  按 `control.txt` 直接串接 V3.3 函数的控制桥接层。
- `cube_solver_esp32.c/.h`
- `solve.c/.h`
- `table.c/.h`
  求解器文件。

Arduino IDE 使用方法
1. 打开 `test1f/test1f.ino`
2. 选择 ESP32-S3 对应板卡
3. 编译上传

串口命令
- `help`
- `init`
- `test`
- `solve <54位状态>`
- `run <54位状态>`
- `exec <动作序列>`
- `raw lf open`
- `raw lf close`
- `raw rf open`
- `raw rf close`
- `raw la 90`
- `raw la -90`
- `raw ra 90`
- `raw ra -90`

说明
- `init` 只直接调用左右两侧手指初始化函数。
- `exec` 同时支持 control 原语和标准魔方动作。
- `raw ...` 命令直接调用 V3.3 底层接口，不经过 control 映射层。
- control 原语的实现顺序直接参考 `control.txt`，便于逐步对照排查。
- `v33_robot.cpp` 尽量保持 V3.3 的职责边界，不承担 control 动作映射。
