# ABB OmniCore FlexPendant 安卓移动端示教器 (v2.2.0)

## v2.2 关键修复：解决 Modbus TCP 分包导致 PLC 瞬报异常码 0x01 (FC00)
- **单帧原子发送（核心修复）**：`ModbusTcpCodec.exchange` 将 7 字节 MBAP 头与 5 字节 PDU 合并为单个 12 字节连续 `ByteArray` 一次性 `out.write(adu)` 发送，并启用 `tcpNoDelay = true`、发送前排空旧残留字节。彻底解决此前两次 `write()` 拆包导致 PLC 仅收到 7 字节头、误读功能码 `FC00` 并瞬回 `80 01` 的问题。
- **支持热点 / USB 共享网卡识别**：`LanNetworkBinder` 补充枚举系统 `ap* / swlan* / eth* / rndis* / wlan*` 网卡 IPv4 与子网匹配状态。
- **双向 HEX 报文诊断**：通信诊断框同步展示 `发送报文 HEX` 与 `原始响应 HEX`，方便现场抓包比对。
- **完整保留 v2.1 / v2.0 全部功能**：全面屏刘海适配、左侧导航栏、OpenGL ES 3.0 PBR 3D 孪生、TCP 四点标定、J4 防撞软限位、局域网防 5G 绑定及单/多寄存器与线圈读写。
