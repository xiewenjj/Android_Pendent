# ABB OmniCore FlexPendant 安卓移动端示教器 (v2.5.0 — 全指令集与桌面端 v16.2 100% 同步)

## v2.4 核心升级：指令语法、硬件库与 34 条模板与桌面端完全一致
- **完整 Python 风格递归下降脚本引擎 (`RobotProgramEngine.kt`)**：
  - 完整支持 `if / elif / else`、`for ... in range(...)`、`while ...`、`break`、`continue`、`pass`、列表 `[10, 20, 30]`、下标索引（如 `if MODBUS_READ_HR(0, 1)[0] == 1:`）、十六进制 `0x40`、算术/比较/逻辑/位运算与关键字参数。
  - **100% 覆盖桌面端全部指令与常量**：
    - 运动与控制：`MOVJ`、`MOVL`、`MOVL_POSE`、`GRIPPER`、`HOME(speed, order=[...], gripper=...)`、`SET_TCP`、`WAIT_DI`、`PRINT`
    - PLC Modbus：`MODBUS_READ_HR`、`MODBUS_WRITE_HR`、`MODBUS_WRITE_MULTI_HR`、`MODBUS_READ_COIL`、`MODBUS_WRITE_COIL`、`WAIT_MODBUS_HR`、`WAIT_MODBUS_COIL`（支持可选 `ip_override` 与 `slave_id`）
    - 控制板 Modbus：`R3_READ_HR`、`R3_WRITE_HR`、`R3_READ_COIL`、`R3_WRITE_COIL`
    - Arduino 底层硬件库：`pinMode`、`digitalWrite`、`digitalRead`、`analogWrite`、`analogRead`、`pulseIn`、`servoWriteUs`、`i2cWrite`、`i2cRead`、`spiTransfer`、`tone`、`noTone`、`eepromWrite`、`eepromRead`
    - 计时/数学/位运算/常量：`delay`、`delayMicroseconds`、`millis`、`micros`、`map`、`constrain`、`abs/min/max/pow/sq/sqrt/sin/cos/tan/radians/degrees`、`bitRead/bitSet/bitClear/bitWrite/lowByte/highByte`、`random/randomSeed`、`HIGH/LOW/INPUT/OUTPUT/INPUT_PULLUP`、`A0~A5`、`v5~v1000/vmax`。
- **程序编辑器 UI 同步升级 (`MainActivity.kt`)**：
  - 新增 **`📚 全部 34 条指令模板 (桌面同步)`** 一键插入菜单、`指令速度 %` 下拉框、`+ MOVL_POSE`、`🔁 循环` 运行与 **`PP→光标`**，默认示例程序与桌面端逐行一致。
- **完整保留 v2.2/v2.3 通信与 3D 特性**：Modbus TCP 单帧原子发送、热点/以太网防 5G 绑定、全面屏刘海适配、OpenGL ES 3.0 PBR 3D 孪生、TCP 四点标定与 J4 防撞软限位。

## v2.5 修复记录：J3 小臂+ 防撞大臂软限位保护
- **修正 J3 默认防撞软限位**：由于 `J3` 零位角为 `75°`（回零时小臂相对大臂已前折 `75°`），原 `J3 ∈ [-110°, +110°]` 导致 `J3+` 最大折角达 `185°` 直接穿模撞入 `J2` 大臂；现已将默认 `J3` 软限位收紧为 **`[-110.0°, +30.0°]`**（相对大臂最大折角 `105°`，消除穿模碰撞）。
- **安卓端新增 J1~J4 全轴软限位编辑与一键实测采集**：在 `🎯 TCP/限位` 弹窗中开放全 4 轴上下限修改，新增 `当前J3设上限 / 下限` 与 `当前J4设上限 / 下限` 按钮，所有软限位自动持久化保存。
