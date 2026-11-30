# ABB OmniCore FlexPendant 安卓版 (v1.0.0 — GitHub Actions 云端自动编译 APK)

## 核心功能
- **1:1 实物外观 3D 数字孪生（原生 OpenGL ES 3.0 PBR）**：内置 10,696 面奶白 + 焦糖棕 3D 打印机械臂网格（双八字前支脚、后置蜂窝散热箱、焦糖中脊+奶白侧盖大臂、弧形双指夹爪），支持单指旋转、双指缩放/平移、双击复位与工业摄影棚/暗夜展厅双主题切换。
- **双协议直连 R3 / 未来 ESP32-S3**：
  - **Wi-Fi / 以太网 UDP (`8888`)**：W5500 接无线路由器，安卓平板摆脱线缆无线示教、支持外置 5 路电位器 (`A0~A4`) 实时同步 3D 模型。
  - **Modbus TCP (`502`)**：标准工业寄存器直连控制板。
- **工具坐标系 (TCP) 与 J4 防撞软限位标定**：内置四点法自动标定、三轴方向模板与 `J4` 防撞小臂软限位（默认 `[-125°, +5°]`），自动保存配置。
- **ABB 风格程序编辑器与 PLC Modbus TCP 联调**：支持 `MOVJ`、`MOVL`、`MOVL_POSE`、`GRIPPER`、`HOME`、`SET_TCP`、`MODBUS_READ_HR`/`WRITE_HR`、单步调试与程序指针 (`PP`)。

## GitHub 云端自动编译 APK 步骤
1. 将本压缩包解压后的全部文件上传至你的 GitHub 仓库根目录并推送。
2. 打开仓库顶部的 **Actions** 页面，等待 **`Build Android APK (OmniCore Robot Pendant)`** 运行完成（约 2~3 分钟）。
3. 在运行记录底部的 **Artifacts** 下载 **`ArduinoRobotPendant-Android-APK`**，解压出 `ArduinoRobotPendant-Android-v1.0.apk` 发送到安卓平板或手机安装即可使用。
