# DM_IMU_EKF

基于达妙 **DM-MC02**（STM32H723XG @ 240MHz）板载 **BMI088** 的四元数 EKF 姿态解算固件。

在无磁力计 6 轴条件下，结合 **40℃ 恒温闭环 + 开机静态标定 + 运行时在线零偏跟踪 + 自包含 6 状态四元数 EKF**，**同平台实测在静置航向漂移控制、运动线加速度抑制与姿态稳定性方面均优于达妙官方 IMU 方案**，稳态 Yaw 漂移可控制在 **0.02 ~ 0.1°/min**。

---

## 为什么效果优于官方 IMU

1. **三层零偏与温漂抑制（核心）**
   - **40℃ 恒温 PID**：TIM3 CH4 PWM 驱动板载加热电阻，将 BMI088 稳定在 `40 ± 1℃`（`imu_temp_ready = 1`），从源头压低陀螺仪温漂。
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

## 数据验证

### 1. 测试基线与固定参数

所有实测数据均基于以下统一硬件与固件参数（对应源码 `BMI088driver.c` / `imu.c` / `qekf.c`）：

| 类别 | 配置项 | 参数值 |
|---|---|---|
| 平台与主频 | MCU / FPU | STM32H723XG @ 240MHz，硬件单精度 FPU |
| 传感器配置 | BMI088 加速度计 / 陀螺仪 | `±3g @ 800Hz`（Normal）/ `±2000°/s @ 1000Hz`（LPF `116Hz`），实测陀螺底噪 `std ≈ 0.9°/s` |
| 恒温控制 | TIM3 CH4 PID | 目标 `40.0℃`，`Kp=100, Ki=50, Kd=10`，占空比上限 5%（`ARR=10000, MAX_OUT=500`） |
| 静态标定 | 开机零偏窗口 | `1000` 样本（~1s），静止判定峰峰值 `< 0.05 rad/s`（~2.9°/s），最多重试 5 次 |
| 在线零偏 | `FusionOffset` 参数 | `fs=500Hz`，静止阈值 `3°/s`（`0.05236 rad/s`），触发时长 `3.0s`，截止频率 `0.1Hz`（`τ ≈ 1.6s`） |
| EKF 参数 | `QEKF_Init` & 卡方检验 | `Q1=10`, `Q2=0.001`, `R=1e7`, `lambda=1`, `lpf=0`，卡方阈值 `1e-8`，静止连续拒收 >50 次触发发散恢复 |

### 2. 零偏策略消融与参数扫参验证

通过实采原始 6 轴数据离线回放扫参（详见 `User_File/Module/IMU/imu.c` 注释）与板端实测对比：

| 零偏抑制策略 | 稳态 Yaw 漂移 | 观测结论 |
|---|---:|---|
| 仅 EKF（无 Z 轴标定与在线跟踪） | 受初始零偏支配，持续单向发散 | 重力无法观测 Z 轴，`QEKF` 中 `GyroBias[2] ≡ 0` |
| 40℃ 恒温 + 开机标定 + 在线跟踪（`fc = 0.02Hz`） | `~0.07°/min` | 离线回放基准，收敛较慢、残余峰峰值偏大 |
| 40℃ 恒温 + 开机标定 + 在线跟踪（`fc = 0.1Hz`，**当前默认**） | **`~0.02°/min`**（实测稳态 `0.02 ~ 0.1°/min`） | 相比 `0.02Hz` 漂移再降约 70%，峰峰值减半 |

> 注：静止阈值设为 `3°/s` 是基于实测 `gx` 底噪 `std ≈ 0.9°/s`（约 `3σ` 裕量），阈值过低会被传感器噪声峰值误判为运动而打断零偏更新。

### 3. 实时性与算力开销验证

耗时由 `IMU_Update()` 内部 Cortex-M7 `DWT->CYCCNT`（240MHz，精度 ~4.2ns）逐周期实测，CPU 占比由 `statsTask` 每秒调用 `uxTaskGetSystemState()` 基于 DWT 增量计算并经 USART1 输出（500Hz 解算周期预算为 `2000 µs`）：

| 测试指标 | Debug (`-O0`) | Release (`-Os`) | 测量方式 / 备注 |
|---|---:|---:|---|
| BMI088 SPI 块读（`dbg_us_spi`） | 131 µs | **57 µs** | SPI2 @ 6MHz，单次连续块读替代逐字节轮询 |
| EKF 单步解算（`dbg_us_ekf`） | 283 µs | **141 µs** | 含在线零偏校正、DWT `dt` 计算、6 状态 EKF 与欧拉角反解 |
| 恒温 PID（`dbg_us_pid`） | 1 µs | **< 1 µs** | 位置式 PID + PWM 更新 |
| 单步总耗时 / 周期占比 | 415 µs (20.8%) | **~199 µs (10.0%)** | @ 500Hz（周期 `2000 µs`），实时裕量充沛 |
| `imuTask` CPU 占用 | 21% | **~10%** | FreeRTOS 1s DWT 增量统计 |
| 系统空闲率（`IDLE`） | 77% | **86% ~ 88%** | 含 LCD 菜单、USB 200Hz 遥测与串口监控同时运行 |

### 4. 可复现对比验证方法（对标达妙官方 IMU）

如需同台复现或补充与达妙官方 IMU 的量化对比，建议在同一刚体夹具上同步采集两套输出（本固件通过 USB-CDC 200Hz VOFA+ JustFloat 导出），按以下 4 项执行验证：

1. **恒温静置漂移**：等待 `Temp` 稳定至 `40 ± 1℃`（`imu_temp_ready == 1`）后静置 `≥ 10 min`，统计 `YawTotalAngle` 的线性漂移斜率（`°/min`）与峰峰值，以及 `Roll/Pitch` 静态标准差。
2. **线加速度与振动抗扰**：仅做水平快速往复平动/急停与轻敲振动（尽量不引入真实倾角），对比 `Roll/Pitch` 瞬态最大偏移与恢复时间（检验 EKF 卡方门控抗加速干扰效果）。
3. **快速多圈旋转回零**：绕 Z 轴正反快速旋转多圈后回到机械限位，记录 `YawTotalAngle` 回零误差并确认无 `±180°` 跳变。
4. **冷启动温漂过程**：室温冷开机至恒温 40℃ 稳定期间全程静置，对比升温阶段的姿态漂移幅度与收敛时间。

> **离线算法复现**：如需采集原始 6 轴数据做离线滤波对比，可在 `CMakeLists.txt` 启用 `IMU_RAW_LOG` 并在 `StartUsbTask` 改调 `vofa_send_imu()`，USB-CDC 将输出 7 通道原始流 `{gx, gy, gz, ax, ay, az, dt}`。

### 5. 适用边界与物理限制

- **无磁力计航向边界**：重力无法约束航向角，`0.02 ~ 0.1°/min` 对应 **40℃ 恒温稳态且存在间歇静止（`≥ 3s`、三轴角速度 `< 3°/s`）** 的工况。若载体长时间连续无停顿运动，在线 Z 轴零偏跟踪不会触发，航向漂移将取决于开机静态标定残差与恒温稳定性。
- **开机标定前提**：上电前 ~1s 需保持静止；若连续 5 次检测到晃动，固件将跳过静态标定（`gyro_cal_ok = 0`），需待后续静止 3s 后由在线零偏校正逐步收敛。
- **欧拉角万向节锁**：标准 ZYX 欧拉角在 `Pitch → ±90°` 附近存在奇异；大角度全姿态控制建议直接使用四元数 `imu_q[4]`。

---

## 核心代码结构

核心逻辑位于 `User_File/`，其余外设与 FreeRTOS 胶水代码由 CubeMX 生成：

```text
User_File/
├── Algorithm/Quaternion/qekf.{c,h}   # 自包含 6 状态四元数 EKF（零硬件/库依赖）
├── Module/IMU/imu.{c,h}              # 500Hz 采集、开机标定、在线零偏跟踪、EKF 调度与恒温 PID
├── Driver/BMI088/                    # BMI088 SPI 块读驱动（±3g / ±2000°/s）
├── Driver/{LCD,Key}/                 # ST7789 彩屏（280×240）+ PA5 五向按键驱动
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
| 彩屏 / 按键 | ST7789 (280×240) + 五向键 | SPI1（`PB3/PD7/PE15/PD10/PB11/PB10`）、`ADC1 IN19 (PA5)` |
