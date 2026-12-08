# source/lib —— 与硬件无关的算法 / 协议库

这里放的是**不碰任何 STM32 寄存器、不 include 任何 BSP 头文件**的代码：
换主控、换传感器、甚至拿到 PC 上跑，都不用改。

```
source/lib/
├── attitude/     姿态解算（Mahony / Madgwick 六轴）
│   ├── attitude.h
│   └── attitude.c
├── firewater/    FireWater（VOFA+）组帧
│   ├── firewater.h
│   └── firewater.c
└── pid/          位置式 / 增量式 PID
    ├── pid.h
    └── pid.c
```

依赖只有标准 C：

| 库 | 依赖 | 用到的函数 |
| --- | --- | --- |
| `attitude` | `<stdint.h>` `<math.h>` | `sqrtf` `atan2f` `asinf` `sinf` `cosf` `fabsf` |
| `firewater` | `<stdint.h>` `<stdio.h>` | `snprintf` |
| `pid` | `<stdint.h>` | 无（纯四则运算，连 `math.h` 都不用） |

---

## 1. 分层：算法 / 适配 / 应用

以本工程为例：

```
lib/attitude/attitude.c         ← 纯算法（这一层"独立于 BMI088"）
        ↑ 角速度(dps) + 加速度(g) + dt
bsp/bsp_attitude.c              ← 唯一知道"数据来自 BMI088"的地方
        ↑ BMI088_ReadScaled()
bsp/bsp_bmi088.c                ← SPI + 寄存器
```

所以：

- **换传感器**（MPU6050 / ICM20602 / LSM6DS3 …）：只改 `bsp_attitude.c` 里
  `BSP_Att_Task()` 的采样部分，算法、菜单、上位机协议都不用动；
- **调算法**：只改 `lib/attitude`，用 `tools/host_test` 在 PC 上验证，不用烧板；
- **算法出问题**：先在 PC 上跑回归，能排除"算法本身"这一半可能性，
  剩下的一半去查传感器原始数据（`Devices -> BMI088`）。

---

## 2. `attitude` 姿态解算库

### 2.1 特点

- **无全局变量**：一份 `Att_t` 就是一个解算器，可以同时跑多路（比如两个 IMU）；
- **无动态内存**、无递归，适合 MCU；
- 六轴（陀螺 + 加速度计），**不需要磁力计**；
- 输入体检：NaN / Inf / 离谱值直接当 0，一个坏样本不会把四元数弄飞；
- 加速度模长检查：`| |a| - 1g |` 超过阈值（默认 20%）时**只积分陀螺**，
  撞一下、被推一下不会把姿态拉偏；
- 两种算法可切：**Mahony**（默认，结构简单、皮实）和 **Madgwick**（收敛快）；
- 零偏标定内置：`Att_CalBegin/Feed/End()`，带"标定期间板子在动"的判据；
- **调零**：`Att_Zero()` 把当前姿态记为参考，之后输出相对角（调零瞬间 0,0,0），
  `Att_ClearZero()` 恢复绝对角，适合消掉机械安装的倾斜/初始朝向。

### 2.2 最小用法

```c
#include "attitude.h"

static Att_t s_att;

void App_AttInit(void)
{
    Att_Config_t cfg;

    Att_DefaultConfig(&cfg);        /* 默认 Mahony，100Hz 场景 */
    Att_Init(&s_att, &cfg);
}

/* 每 10ms 调一次（dt 用实测值） */
void App_AttUpdate(const float gyro_dps[3], const float accel_g[3], float dt)
{
    Att_Update(&s_att, gyro_dps, accel_g, dt);
}

void App_AttRead(float euler_deg[3])
{
    Att_GetEuler(&s_att, euler_deg);      /* roll / pitch / yaw，度 */
}
```

> `gyro_dps` **不需要**自己减零偏：库内部减（零偏来自标定或 `cfg.bias`）。

### 2.3 参数

| 字段 | 默认 | 说明 |
| --- | --- | --- |
| `algo` | `ATT_ALGO_MAHONY` | 也可选 `ATT_ALGO_MADGWICK` |
| `kp` | 5.0 | Mahony 比例增益(1/s)：越大越快跟加速度计，也越容易被振动带跑 |
| `ki` | 0.0 | Mahony 积分增益(1/s²)：默认关，零偏用显式标定 |
| `beta` | 0.10 | Madgwick 增益：0.05~0.1 稳，0.15~0.3 收敛快但抖 |
| `acc_tau` | 0.02s | 加速度计一阶低通时间常数，0 = 不滤波 |
| `gyro_tau` | 0.004s | 陀螺仪一阶低通，别滤太狠（会引入相位滞后） |
| `acc_reject` | 0.20 | `| |a|-1g |` 允许比例，超过就只信陀螺 |
| `bias[3]` | 0 | 初始零偏(dps)，标定后会覆盖 |
| `cal_spread_max` | 2.0 | 标定可信的最大极差(dps) |

经验值：

- 静止展示 / 慢速运动：`kp = 2~5`
- 平衡车 / 云台（振动大、要跟得快）：`kp = 5~10`，配合 `acc_tau = 0.02~0.05`
- 手上快速转动调试：`beta = 0.15~0.3`（Madgwick）

### 2.4 零偏标定

```c
Att_CalBegin(&att);
for (i = 0; i < 200; i++) {          /* 100Hz x 200 = 2s，板子必须静止 */
    Att_CalFeed(&att, gyro_dps);
}
if (Att_CalEnd(&att)) {
    /* 标定可信，零偏已生效 */
} else {
    /* 样本不足或板子在动，保留原零偏 */
}
```

判据：三轴各自 `(max - min)` 的最大值必须 ≤ `cal_spread_max`。
**手拿着标定几乎必然失败** —— 那时算出来的"零偏"其实是手的转速，这是故意的。

### 2.5 六轴的固有限制

没有磁力计，**yaw 是陀螺积分出来的相对角度**：

- roll / pitch 有重力校正，长期稳定；
- yaw 会随时间漂（典型几度/分钟，取决于零偏和温度）；
- 别把 yaw 当绝对航向做长时间定位；需要绝对航向就加磁力计或外部参考。

### 2.6 上电快速对齐

```c
Att_ResetToAccel(&att, accel_g);     /* 用当前重力方向直接算 roll/pitch */
```

本工程的适配层会在**第一帧有效加速度**时自动调用它，省掉"上电等一秒才收敛"。

### 2.7 调零（把当前姿态当参考）

```c
Att_Zero(&att);          /* 当前姿态记为 0,0,0，之后输出相对角 */

/* ... 转了一段时间 ... */

Att_ClearZero(&att);     /* 恢复绝对角（roll/pitch 对重力） */
```

- 实现上只存一个参考四元数 `q_ref`，输出时算 `q_rel = conj(q_ref) ⊗ q`，
  滤波器内部仍按绝对姿态运行，**不影响零偏/标定/下次上电**；
- `Att_GetEuler()` / `Att_GetQuat()` 在调零后返回相对量，调零瞬间正好是
  0,0,0 / 单位四元数；
- 典型用途：装车后把机械安装的倾斜和初始朝向一次消掉，之后菜单/上位机
  看到的都是从"装好那一刻"开始的姿态变化；
- 注意：调零参考本身是倾斜的话，相对姿态是在那个倾斜坐标系里表达的；
  六轴的 yaw 仍然会慢慢漂，调零不会消除 yaw 漂移。

---

## 3. `firewater` 组帧库

FireWater = VOFA+ 的一种上位机协议：**一行 ASCII、逗号分隔、`\n` 结尾**。

```
ch0,ch1,...,chN-1\n
-12.34,5.67,89.01\n
```

```c
#include "firewater.h"

/* 回调负责"整帧发或整帧丢"，不要发半帧 */
static uint8_t LinkWrite(const char *buf, uint16_t len)
{
    if (UART_TxFree() <= len) { return 0; }
    UART_SendArray((const uint8_t *)buf, len);
    return 1;
}

float ch[3] = { roll, pitch, yaw };
FW_SendLine(LinkWrite, ch, 3, 2);    /* 3 通道，2 位小数 */
```

单独组帧（不发送）：

```c
char line[FW_MAX_LINE];
uint16_t n = FW_FormatLine(line, sizeof(line), ch, 3, 2);
/* 成功时 n = 帧长（含 '\n'），line = "-12.34,5.67,89.01\n" */
```

细节：

- 最多 `FW_MAX_CHANNELS = 16` 通道，精度 0~6 位；
- `-0.001` 在 2 位精度下输出 `0.00` 而不是 `-0.00`；
- `NaN` / `Inf` / 超过 1e9 的值输出 `0.00`，不会污染上位机；
- 缓冲不够时返回 0，**宁可整帧丢掉**也不发半行。

> ⚠ **同一个上位机连接里，每行的通道数必须固定。**
> 3 通道的帧和 6 通道的帧混在一条串口上，VOFA+ 会把它们错位接到同一组变量。
> 本工程因此让"IMU 原始数据流"和"姿态流"互斥（见 `main.c`）。

---

## 4. `pid` PID 控制库

两种形式都在里面，**按被控量选**：

| 形式 | 输出 | 适合 | 本工程用在哪 |
| --- | --- | --- | --- |
| 位置式 `PidPos_t` | 执行量本身（PWM‰） | 位置/角度环 | M2 跟随 M1 的位置外环 |
| 增量式 `PidInc_t` | 相对上一拍的变化量 Δu | 速度/流量/压力环 | M1、M2 的速度内环 |

离散公式（`T` = 控制周期，本工程固定 1ms）：

```
位置式  u(k) = Kp*e(k) + Ki*Σe(j) + Kd*[e(k) - e(k-1)]
增量式  Δu(k) = Kp*[e(k) - e(k-1)] + Ki*e(k) + Kd*[e(k) - 2e(k-1) + e(k-2)]
        u(k)  = u(k-1) + Δu(k)
```

> `Ki` / `Kd` 已经**把周期折进去了**（`Ki = Kp*T/Ti`，`Kd = Kp*Td/T`），
> 这是国内教材最常见的离散写法，调参按"每一拍"理解即可。
> 所以**控制频率别随手改**：1kHz 改成 200Hz，等于把所有积分/微分增益都放大了 5 倍。

### 4.1 三个防饱和措施（库内部做好，上层不用管）

1. **输出限幅** `OutMin/OutMax`；
2. **积分限幅** `PidPos_SetIntLimit()`：直接卡住 `Σe`，而且"输出已经顶到限幅、
   误差还在往同一个方向推"时**不积分** —— 否则大误差一积累到几十万，
   等误差反过来要好几秒才退饱和，现场表现就是"电机停不下来"；
3. **增量限幅** `PidInc_SetDeltaMax()`：卡住每一拍的 `Δu`，等于执行机构的
   斜率限制（40‰/ms = 占空比每毫秒最多变 4%）。启动电流小，也更容易调稳。

> ⚠ 增量限幅**不能设得比噪声还小**：如果 `Kp*(e0-e1)` 的正常抖动被它削掉，
> 削掉的量在正负方向上不对称，就会凭空产生一个**直流偏置**。
> 本工程踩过这个坑（速度估计 10ms 低通 -> 稳态偏 2%，改成 20ms 就好了），
> 详见 `bsp/bsp_motor.h` 里 `MOT_SPEED_TAU_MS` 的注释。

### 4.2 最小用法

```c
#include "pid.h"

static PidPos_t s_pos;          /* 位置环 */
static PidInc_t s_spd;          /* 速度环 */

PidPos_Init(&s_pos, 25.0f, 0.8f, 0.0f, -3000.0f, 3000.0f);  /* 输出 = counts/s */
PidPos_SetIntLimit(&s_pos, -800.0f, 800.0f);

PidInc_Init(&s_spd, 0.7f, 0.02f, 0.0f, -1000.0f, 1000.0f);  /* 输出 = PWM‰ */
PidInc_SetDeltaMax(&s_spd, 40.0f);

/* 1kHz 中断里 */
u_spd = PidInc_Update(&s_spd, target_speed - speed);        /* ‰ */

/* 200Hz（外环要比内环慢） */
cmd   = PidPos_Update(&s_pos, target_pos - pos);            /* counts/s */
```

要点：

- 误差正负号就是"输出该往哪个方向使劲"，接线/编码器方向反了会正反馈，
  菜单里 `M1PWM` 给正值、看 `M1Cnt` 是不是变大，能一分钟确认；
- 换模式、重新使能时 `PidInc_Reset()`（增量式会记着上一次的占空比，不清会"接着上次往下算"）；
- 库**不建全局变量**：状态都在结构体里，所以同一条代码路径上可以同时带好几个 PID
  （本工程：M1 速度环、M2 速度环、M2 位置环）。

---

## 5. 移植到别的传感器

以 MPU6050 为例，适配层只需要：

```c
void BSP_Att_Task(void)
{
    float g[3], a[3];

    if (BSP_Tick_Get() - last < 10) { return; }
    last = BSP_Tick_Get();

    MPU6050_Read(&g, &a);            /* g: dps, a: g */

    /* 安装方向映射（可选） */
    BSP_Att_Map(g, g);
    BSP_Att_Map(a, a);

    Att_Update(&s_att, g, a, 0.01f);

    Att_GetEuler(&s_att, s_status.euler);
    s_status.valid = Att_IsValid(&s_att);
}
```

`lib/attitude` 一行都不用改。

---

## 6. PC 回归测试

`tools/host_test/lib_test.c` 覆盖：

| # | 用例 | 验证点 |
| --- | --- | --- |
| 1 | 初始化 / 复位 | 四元数单位、valid = 0 |
| 2 | 静止水平 5s | 三轴角度为 0，不误拒加速度 |
| 3 | 倾斜 30/-20 | Mahony / Madgwick 都收敛到正确角度 |
| 4 | 纯陀螺积分 | 90dps × 1s -> yaw 90°（有/无加速度都一样） |
| 5 | 3g 坏数据 | 姿态不被拉走，拒绝计数增加 |
| 6 | 零偏标定 | 标定值正确；晃动时拒绝且不改旧零偏 |
| 7 | NaN / 1e9 输入 | 输出无 NaN/Inf，四元数模长仍为 1 |
| 8 | 加速度对齐 | roll/pitch 立即正确 |
| 9 | dt = 20ms | 50Hz 下积分仍然准 |
| 10 | 转动中跟随 | 陀螺积分和重力校正同向（1 秒 roll 90°） |
| 11 | 调零 | 调零瞬间 0,0,0 / 单位四元数；相对角正确；ClearZero 恢复绝对角 |
| 12 | 倾斜下调零 | 调零后相对角从 0 开始，绝对角仍跟重力 |
| 13 | FireWater | 格式、负零、NaN、缓冲不够、回调次数、四元数 4 通道 |

编译运行（仓库根目录，需要 gcc）：

```bat
gcc -std=c99 -Wall -Wextra -O2 ^
    -Isource/lib/attitude -Isource/lib/firewater ^
    tools/host_test/lib_test.c ^
    source/lib/attitude/attitude.c ^
    source/lib/firewater/firewater.c ^
    -lm -o tools/host_test/lib_test.exe

tools/host_test/lib_test.exe
```

当前结果：**70 passed, 0 failed**，编译无警告。

适配层 `bsp/bsp_attitude.c` 另有一套测试（`tools/host_test/bsp_test.c` + `stub_hal.h`），
用假的 BMI088 和假时钟驱动真实的适配层，覆盖 100Hz 限速、上电对齐、降级、
标定进度/成功/晃动拒绝、调零/取消调零等 44 项，命令见 [tools/README.md](../../tools/README.md)。

`pid` + 电机应用层（`source/user/motor_app.c`）也有 PC 回归（`tools/host_test/pid_test.c` +
`stub_motor.h`）：假电机（一阶机械模型 + 静摩擦 + 编码器量化）驱动真实的控制代码，
覆盖 40 项，包括"手转 M1、M2 跟随"的最大误差/RMS/摆动次数、慢速跟随、外加负载、
位置环 Kp 扫描、前馈效果、堵转保护。改增益先在这里看数字，再上板。

---

## 7. Keil 工程里的位置

`source/project.uvprojx` 里已经加好：

- `lib` 分组：`attitude.c/.h`、`firewater.c/.h`、`pid.c/.h`；
- 头文件路径：`.\lib\attitude;.\lib\firewater;.\lib\pid`；
- `bsp` 分组里新增 `bsp_attitude.c/.h`（适配层）、`bsp_motor.c/.h`（电机 + 编码器）。

新增文件时不用改 `bsp/` 的规则：**lib 不 include BSP，BSP 可以 include lib**。

当前 `source/project.uvprojx` 已用 Keil ARMCC 完整编译 + 链接通过（0 Error），
`attitude.c` / `firewater.c` / `pid.c` 编译时 **0 warning**（只剩 `cmsis/stm32f4xx.h`
自带的宏重定义警告，和业务代码无关）。
