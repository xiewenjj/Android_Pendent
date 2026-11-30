# ABB OmniCore FlexPendant 安卓移动端示教器 (v2.1.0)

## v2.1 核心升级：PLC 通信精准诊断与局域网网卡绑定
- **强制绑定局域网 Wi-Fi / 以太网 (`LanNetworkBinder.kt`)**：通过 `ConnectivityManager.NetworkCallback`（显式移除 `NET_CAPABILITY_INTERNET` 约束，适配无外网工控局域网）自动发现活跃的 Type-C 以太网与 Wi-Fi 接口，优先匹配与目标 PLC/R3 同子网的网卡并绑定 TCP/UDP Socket，彻底避免手机开启 5G/4G 移动数据时的路由劫持。
- **精准错误原因与 Modbus 异常码直出 (`RobotNetworkClients.kt`)**：
  - 自动区分并中文提示 `ECONNREFUSED`（端口拒绝/单连接占满）、`EOF/RST`（PLC 主动断连）、`SocketTimeout`（超时/跨网段/站号无响应）、`EPERM`（权限拦截）等底层错误。
  - 完整解码标准 Modbus 异常码 `0x01 ~ 0x0B`（如 `0x02 非法数据地址`、`0x04 从站故障`、`0x06 从站忙`）并输出原始响应 HEX 与耗时（ms）。
- **单寄存器读取 + 自动应用输入框 IP**：
  - 新增 **`读单字 (FC03×1)`**、**`读4字 (FC03×4)`**、**`读线圈 (FC01)`**、**`写单字 (FC06)`**、**`写线圈 (FC05)`** 与 **`🔍 测试 TCP 连通`**。
  - 点击任意读写或测试按钮时，自动同步输入框中的 IP、端口、从站 ID 和模式并持久化保存，无需反复手动点应用。
- **完整保留 v2.0 全面屏刘海适配、左侧导航栏、OpenGL ES 3.0 PBR 3D 孪生、TCP 四点标定与 J4 防撞软限位**。
