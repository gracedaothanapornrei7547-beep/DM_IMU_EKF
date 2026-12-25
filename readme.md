# DM_IMU_EKF

基于达妙 **DM-MC02**（STM32H723XG @ 240MHz）板载 **BMI088** 的四元数 EKF 姿态解算固件。

在无磁力计 6 轴条件下，经 **40℃ 恒温闭环 + 开机静态标定 + 运行时在线零偏跟踪 + 自包含 6 状态四元数 EKF** 联合优化，**实测姿态稳定性、抗运动干扰与长期航向漂移控制均优于达妙官方 IMU 方案**，稳态 Yaw 漂移可控制在 **0.02 ~ 0.1°/min**。

---

## 为什么效果优于官方 IMU

1. **三层零偏与温漂抑制（核心）**
   - **40℃ 恒温 PID**：TIM3 CH4 PWM 驱动板载加热电阻，将 BMI088 稳定在 40℃，从源头压低陀螺仪温漂。
   - **开机 1s 静态标定**：上电自动采集静止窗口（1000 样本，峰峰值 `< 0.05 rad/s`，晃动时最多重试 5 次），标定三轴初始零偏，解决重力无法观测 Z/Yaw 轴零偏的问题。
   - **运行时在线零偏跟踪**（移植自 x-io Fusion `FusionOffset`）：检测到静止持续 3s（三轴角速度 `< 3°/s`）后，以 `0.1Hz` 截止频率持续将残余角速度并入零偏（含 Z 轴），长期运行持续跟踪温漂，不随时间发散。
2. **自包含 6 状态四元数 EKF（`qekf.c`）**
   - 等价移植自 Wang Hongxi QuaternionEKF，纯定长单精度浮点矩阵运算，无 CMSIS-DSP 与 `malloc` 依赖，可直接单文件移植。
   - 状态量 `[q0, q1, q2, q3, bx, by]`，集成**卡方检验**（剔除运动线加速度干扰）、**自适应增益缩放**、**方向余弦门控**与**零偏修正限幅**。
   - 输出标准 ZYX 欧拉角（Roll ±180° / Pitch ±90° / Yaw ±180°）、无跳变连续航向角 `YawTotalAngle` 及四元数 `imu_q`。
3. **低延迟、高确定性采样**
   - BMI088 SPI2（6MHz）改为连续块读，单次读取耗时由 131µs 降至 **57µs**（`-Os`）。
   - TIM6 固定 **500Hz** 唤醒高优先级 `imuTask`，配合 Cortex-M7 DWT 周期计数提供微秒级精确 `dt`；姿态帧经 FreeRTOS 消息队列无撕裂传递至 USB 遥测任务。

---

## 实测性能

测试平台：DM-MC02（STM32H723XG @ 240MHz），500Hz 姿态解算：

| 指标 | Debug (`-O0`) | Release (`-Os`) | 说明 |
|---|---:|---:|---|
| Yaw 稳态漂移（无磁力计） | ~0.05°/min | **0.02 ~ 0.1°/min** | 离线扫参 `OFFSET_CUTOFF_HZ = 0.1Hz` |
| BMI088 SPI 块读耗时 | 131 µs | **57 µs** | 单次连续块读 |
| EKF 单次解算耗时 | 283 µs | **141 µs** | 硬件单精度 FPU |
| 恒温 PID 耗时 | 1 µs | **< 1 µs** | 目标温度 40℃ |
| `imuTask` CPU 占用 | 21% | **~10%** | @ 500Hz，系统空闲率 86% ~ 88% |

---

## 核心代码结构

核心逻辑位于 `User_File/`，其他外设与 FreeRTOS 胶水代码由 CubeMX 生成：

```text
User_File/
├── Algorithm/Quaternion/qekf.{c,h}   # 自包含 6 状态四元数 EKF（零硬件/库依赖）
├── Module/IMU/imu.{c,h}              # 500Hz 采集、开机标定、在线零偏跟踪、EKF 调度与恒温 PID
├── Driver/BMI088/                    # BMI088 SPI 块读驱动（±3g / ±2000°/s）
├── Driver/{LCD,Key}/                 # ST7789 1.14 寸彩屏 + PA5 五向按键驱动
├── BSP/{DWT,UART,USB}/               # DWT 微秒计时、USART1 调试、TinyUSB CDC & VOFA+ JustFloat
└── Application/Menu/                 # 板载 LCD 实时状态菜单
```

---

## 快速上手

### 1. 编译与烧录

依赖：`CMake >= 3.22`、`Ninja`、`arm-none-eabi-gcc`、STM32CubeProgrammer（或 OpenOCD）。建议使用 `Release`（`-Os`）编译：

```bash
cmake --preset Release
cmake --build --preset Release
```

产物位于 `build/Release/DM02.elf`，通过 SWD 烧录：

```bash
STM32_Programmer_CLI -c port=SWD mode=UR reset=HWrst -d build/Release/DM02.elf -v -rst
```

> **使用提示**：上电后请保持板子静止约 **1 秒** 完成陀螺仪静态零偏标定；若开机时板子在晃动，固件会自动重试（最多 5 次）。

### 2. 数据观测

- **VOFA+ 姿态曲线（USB-CDC，200Hz）**
  - 连接开发板 Type-C USB，VOFA+ 协议选择 **JustFloat**（波特率任意）。
  - 5 通道定义：`I0 = Roll`、`I1 = Pitch`、`I2 = Yaw`、`I3 = YawTotalAngle`、`I4 = Temp`（℃）。
  - Linux 下若串口被 ModemManager 占用，安装 `User_File/BSP/USB/99-dm02-cdc.rules` 后重插 USB。
- **USART1 性能监控（115200 8N1）**
  - 每秒输出 FreeRTOS 任务 CPU% 与单步耗时 `IMU us: SPI=... EKF=... PID=...`。

---

## 关键硬件引脚（DM-MC02）

| 模块 | 芯片 / 资源 | 引脚与参数 |
|---|---|---|
| MCU | STM32H723XG | 240MHz（HSE 24MHz） |
| IMU | BMI088 | SPI2 (6MHz)，`ACC_CS: PC0`、`GYRO_CS: PC3`、`ACC_INT: PE10` |
| 恒温加热 | 加热电阻 | `TIM3 CH4 (PB1)`，40℃ 闭环 |
| USB 遥测 | USB OTG HS (FS PHY) | `PB14 (DM)`、`PB15 (DP)`，TinyUSB CDC @ 200Hz |
| 调试串口 | USART1 | `PA9 (TX)`、`PA10 (RX)`，115200 8N1 |
| 彩屏 / 按键 | ST7789 (240×135) + 五向键 | SPI1（`PB3/PD7/PE15/PD10/PB11/PB10`）、`ADC1 IN19 (PA5)` |
