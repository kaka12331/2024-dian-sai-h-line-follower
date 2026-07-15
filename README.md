# 2024 全国大学生电子设计竞赛 H 题 — 循迹小车

基于 **TI MSPM0G3507** 的差速循迹小车工程（CCS + SysConfig + DriverLib）。  
面向 **2024 年电赛 H 题** 场景：多路灰度循迹 + 编码器速度环 + MEMS 偏航角盲走，实现「有线 PD 循迹 / 脱线陀螺仪保向」交替控制。

---

## 项目简介

| 项目 | 说明 |
|------|------|
| 赛题 | 2024 全国大学生电子设计竞赛 **H 题**（循迹类） |
| 主控 | **MSPM0G3507**（LaunchPad / 自板） |
| IDE | Code Composer Studio (CCS) + SysConfig |
| 驱动 | TI DriverLib（`ti_msp_dl_config`） |
| 控制 | 双轮速度 PID + 循迹 PD + 偏航角 PD |

**核心策略（100 Hz 定时器）：**

1. **有黑线**：6 路灰度查表得横向误差 → 循迹 PD 修正左右轮速  
2. **全白脱线**：首次脱线时切换目标航向（`0° ↔ 105°`）→ 陀螺仪 Yaw PD 盲走保向  
3. **左右轮**：`base ± turn_adj` 作为速度目标，再经编码器闭环 PID 输出 PWM  

按键切换启停；调试串口打印速度、传感器状态、误差与 Yaw。

---

## 系统架构

```
┌─────────────┐     ┌──────────────────┐     ┌────────────┐
│ 6路灰度探头  │────►│  循迹误差 / 脱线  │     │  差速电机   │
└─────────────┘     │  状态机           │────►│  左右 PWM   │
┌─────────────┐     │  + 速度环 PID     │     └────────────┘
│ 编码器 A/B   │────►│  (100Hz TIMER)    │
└─────────────┘     └────────┬─────────┘
┌─────────────┐              │
│ MEMS 陀螺仪  │──UART 解析───┘  脱线时 Yaw PD 保向
└─────────────┘
        ▲
   按键启停 / 调试串口监控
```

---

## 功能模块

| 文件 | 职责 |
|------|------|
| `empty.c` | 主程序：初始化、按键启停、100Hz 控制逻辑、串口中断 |
| `track.c/h` | 6 路灰度读取、查表误差、电机底层接口 |
| `motor.c/h` | 左右轮 PWM + 方向脚控制 |
| `pid.c/h` | 位置式速度 PID（限幅 + 积分抗饱和） |
| `encoder.c/h` | 双编码器测速/测距（脉冲→m/s） |
| `mems_sensor.c/h` | MEMS 串口帧解析（gyro_z / yaw）+ 解锁/Z 轴归零指令 |
| `key.c/h` | 按键扫描（定时器内 `Key_Update`） |
| `uart_debug.c/h` | 调试串口打印 |
| `empty.syscfg` | SysConfig 引脚与外设配置源 |
| `targetConfigs/` | MSPM0G3507 目标配置 |

---

## 控制逻辑摘要

### 定时器 100 Hz（`TIMER_0_INST_IRQHandler`）

```text
Key_Update() + Encoder_Update()

if 运行中:
  sensor = 灰度 6bit
  if sensor != 0:          # 有线
      turn = track_Kp * err + track_Kd * d(err)
  else:                    # 全白
      若刚从有线→全白: 切换 current_target_yaw (0 ↔ 105°)
      turn = yaw_Kp * (target_yaw - yaw) + yaw_Kd * d(yaw_err)

  vA_target = base_velocity + turn
  vB_target = base_velocity - turn
  PWM ← PID_Calc(速度环 A/B)
else:
  电机停转，清积分与历史误差
```

### 默认可调参数（`empty.c`）

| 参数 | 默认 | 含义 |
|------|------|------|
| `base_velocity` | 0.4 m/s | 基础线速度 |
| `track_Kp` / `track_Kd` | 0.07 / 0.02 | 循迹 PD |
| `yaw_Kp` / `yaw_Kd` | 0.015 / 0.005 | 盲走航向 PD |
| 速度环 PID | Kp=1900, Ki=15, Kd=1 | 左右轮编码器闭环 |
| 脱线目标角 | 0° / **105°** | 交替盲走锁定角（可按场地改） |

> 全白盲走若原地画圈，可将 `yaw_err` 符号取反（见 `empty.c` 注释）。

### 编码器测速常量

- 轮径 48 mm，编码器 13 线，减速比 20，双边沿 → 约 **1040 脉冲/圈**  
- 输出 `velocity_A/B`（m/s）、`distance_A/B`（m）

---

## 硬件与外设（概念）

具体引脚以 **SysConfig**（`empty.syscfg`）及生成文件 `Debug/ti_msp_dl_config.h` 为准。

| 子系统 | 典型用途 |
|--------|----------|
| PWM 定时器 | 左右电机占空比 |
| GPIO | 电机方向、6 路灰度、按键 |
| 编码器输入 | 左右轮测速 |
| UART_1 | MEMS 陀螺仪 |
| UART_DEBUG | 上位机/串口助手调试 |
| TIMER_0 | 100 Hz 控制节拍 |

上电后会对 MEMS 发送 **解锁 → Z 轴归零 → 保存**，请保证模块接线与协议一致。

---

## 编译与烧录

### 环境

- Code Composer Studio（支持 MSPM0）  
- MSPM0 SDK / DriverLib  
- 调试器：板载 XDS-110 或外部 SWD  

### 步骤

1. 用 CCS 导入本工程目录 `XUNJIXIAOCHE`  
2. 打开 `empty.syscfg` 确认引脚与你的硬件一致  
3. Build → 生成 `Debug/XUNJIXIAOCHE.out`  
4. 连接 MSPM0G3507，下载运行  
5. 打开调试串口，应看到 `Hello! System Init...` / `Mems Zero Done!`  
6. 按键启动循迹，串口输出 `VA/VB | Sens | Err | TarYaw | Yaw`  

---

## 调参建议

1. **先低速**调通灰度逻辑与电机方向  
2. 速度环：能平稳跟上 `base_velocity` 再开循迹 PD  
3. 循迹：弯道冲出 → 略增 `track_Kp`；抖动 → 增 `track_Kd` 或降速  
4. 盲走：画龙降 `yaw_Kp`；不回正略增 `yaw_Kp`  
5. 脱线目标角 `105°` 按赛道折线角度实车标定  

---

## 仓库说明

- 本仓库为 **应用源码 + CCS 工程配置**；`Debug/` 构建产物已忽略，请本地编译生成  
- SysConfig 生成的 `ti_msp_dl_config.*` 在完整编译后出现在 `Debug/` 中  
- 与同账号其他工程（电赛云台、步进/无刷、IMU 等）相互独立  

### 相关仓库

| 仓库 | 内容 |
|------|------|
| [2023-dian-sai-visual-gimbal](https://github.com/kaka12331/2023-dian-sai-visual-gimbal) | 2023 电赛视觉伺服云台 |
| [dual-stepper-trapezoid](https://github.com/kaka12331/dual-stepper-trapezoid) | 步进电机梯形加减速 |
| [brushless-motor](https://github.com/kaka12331/brushless-motor) | 串口无刷电机控制 |

---

用于 **2024 电赛 H 题** 学习与技术交流。欢迎 Issue / PR。
