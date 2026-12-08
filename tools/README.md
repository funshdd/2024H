# tools/ — 上位机侧工具

## VoltMeter — 把 F103 变成电压检测器

一根探针测电压，结果显示在 OLED 上。

- 工程：**[tools/VoltMeter/VoltMeter.uvprojx](VoltMeter/VoltMeter.uvprojx)**（独立工程，启动文件/标准库以相对路径复用
  `..\Project Template\` 里的那套，不复制库文件）；
- 代码：`VoltMeter/User/main.c`（ADC）+ `oled.c/.h`（屏驱动，比 BMI088 测试版多一个 `oled_bar()` 画进度条）；
- 字模仍然引用主工程的 `source/bsp/bsp_oled_font.c`。

**接线**

| 信号 | 引脚 | 说明 |
| --- | --- | --- |
| 被测电压 | **PA0**（ADC1_IN0） | **绝对不要超过 3.3V** |
| 被测点地 | **GND** | 必须共地 |
| OLED SCL | PB6 | 模块自带 4.7k 上拉 |
| OLED SDA | PB7 | |
| 串口 TX | PA9（可选） | 115200 8N1，打印 mV / 原始值 / min / max |

**屏上**

```
VOLT METER
PA0 IN0       37%       ← 实时百分比
   1.234 V              ← 电压（3 位小数）
[#####----------------] ← 进度条，满量程 3.3V
```

超过 3.2V 时第二行变成 `OVER x.xx V`，提示你探针快顶到量程了（ADC 上限就是 3.3V，
再高读数会饱和在 3.300V，看不出真实值）。

**测更高电压**：探针前加分压，然后改 `main.c` 顶部两个宏（屏上会自动换算）：

```c
#define VDIV_R1_OHM   10000U   /* 上分压电阻 10k */
#define VDIV_R2_OHM   3300U    /* 下分压电阻 3.3k -> 量程约 13V */
/* 实际电压 = 读数 × (R1 + R2) / R2 */
```

采样：每 100ms 一次、每次平均 32 次（`AVG_COUNT`），12 位 ADC、Vref 按 3.3V 算。

> ⚠ 如果 Keil 打开这个工程报"工程文件损坏"，告诉我，我改用备用做法：
> 直接把 `VoltMeter/User` 下的三个文件 Add 到 `Project Template` 工程里（替换 main.c）。
> 另外这个工程依赖 `..\..\source\bsp\bsp_oled_font.c`，所以 `tools/` 和 `source/` 不能分开搬。

---

## Project Template — BMI088 SPI 测试工程（STM32F103）

用 `Project Template`（STM32F103C8 + 标准库）做的**模块验证工程**：
拿一块"确定是好的"103 板，单独测 BMI088 模块本身，用来判断主控板上的
`FF/FF` 到底是**模块**的问题还是**主控板**的问题。

- 打开 `tools/Project Template/Project Template.uvprojx`，直接 Rebuild + 下载即可；
- 代码全部写在 `User/main.c`（软件 SPI，**运行时把模式 0/1/2/3 全试一遍**）；
- 输出走 **USART1 = PA9(TX) / PA10(RX)，115200 8N1**，接 USB-TTL 看串口。

**接线**（和官方驱动 `_MySPI_.h` 一致，改线只改 `main.c` 顶部几个宏）：

| 信号 | 引脚 |
| --- | --- |
| SCK | PA5 |
| MOSI (SDA) | PA7 |
| MISO (SDO) | PA6（内部上拉） |
| CS 加速度 | PA4 (CSB1) |
| CS 陀螺 | PA3 (CSB2) |
| 串口 TX | PA9 → USB-TTL 的 RX |
| **OLED SCL** | **PB6** |
| **OLED SDA** | **PB7** |

OLED 用 **SSD1306 128x64 软件 I2C**（模块自带的 4.7k/10k 上拉即可，不用外加），
驱动在 `User/oled.c`，8x16 字模**直接复用主工程的**
`source/bsp/bsp_oled_font.c`（工程里以 `..\..\source\bsp\bsp_oled_font.c` 引用，
IncludePath 加了 `..\..\source\bsp`）。所以 `tools` 和 `source` 这两个目录**不要分开搬**。

屏上四行（没有串口也能判断）：

```
BMI088 M0 1E/0F      ← 可用的 SPI 模式 + 两颗芯片的 ID
a 0.01-0.02 1.00     ← 加速度三轴(g)
r   1    0   -2      ← 陀螺三轴(dps)
FW -> PA9            ← FireWater 从串口输出
```

失败时改成：

```
BMI088 NO LINK
ACC 1E FF FF 1E      ← 四个模式各自读到的加速度 ID
GYR 0F FF FF 0F      ← 四个模式各自读到的陀螺 ID
check PS = 3V3
```

这样一眼就能看出是"全死"还是"某个模式活"。

**上电后串口会打印**：

```
--- probe all SPI modes ---
 mode 0 : ACC_ID=1E  GYRO_ID=0F  <== OK
 mode 1 : ACC_ID=FF  GYRO_ID=FF
 mode 2 : ACC_ID=FF  GYRO_ID=FF
 mode 3 : ACC_ID=1E  GYRO_ID=0F  <== OK
```

读到 `1E/0F` 就说明**模块是好的**，问题在另一块板子上。
四个模式全是 `FF/FF` 时程序会自己打印排查提示，第一条就是：

> **查 BMI088 第 7 脚 `PS`：接 3V3 才是 SPI 模式，接 GND 是 I2C 模式，悬空（约 1.6V）会时好时坏。**
> 模块上标 `IIC` 的那个焊盘 / 0Ω 电阻就是选这个的（官方驱动 README 的"图8"）。

之后每秒打印一次原始值，每 100ms 打印一行 FireWater（`accX,accY,accZ,gyroX,gyroY,gyroZ`），
可以直接喂 VOFA+（协议选 FireWater）看波形。

> 注：这个工程改动过 `Project Template` 里的两处——`User/main.c`（原来是空的 stub）
> 和工程的 `<Define>`（补上 `STM32F10X_MD`，标准库必需）。工程文件本体没动结构。

---

## ble_vofa_bridge.py — 把 BLE 数据喂给 VOFA+

### 为什么需要它

板上的蓝牙模块是 **BLE**，不是经典蓝牙（SPP）：

| | 经典蓝牙（HC-05） | BLE（本板） |
| --- | --- | --- |
| Windows 配对后 | 生成两个"标准串行 over 蓝牙链接"COM 口 | **不生成 COM 口** |
| VOFA+ 能否直连 | 能 | **不能**（VOFA+ 只认 COM 口） |
| 数据通道 | SPP 透明串口 | GATT characteristic + notify |

所以固件那一段（USART2 发 FireWater 文本 → 模块 → 空中）是好的，缺的是"BLE → 虚拟串口
→ VOFA+" 这一跳，这个脚本就是干这个的：

```
STM32 ──UART──> BLE 模块 ──notify──> ble_vofa_bridge.py ──> 虚拟串口 ──> VOFA+
```

### 安装

```bat
pip install "bleak>=0.19"
pip install pyserial
```

虚拟串口对：Windows 装 [com0com](http://com0com.sourceforge.net/)，
它会生成 `COM10 <-> COM11` 这样一对互相连通的串口。
脚本写 `COM10`，VOFA+ 连 `COM11`。

### 三步走

```bat
:: 1) 扫码，找到模块的名字（没插模块/没上电时看不到）
python ble_vofa_bridge.py --list

:: 2) 连上并打印收到的文本，确认链路通（这一步不转发串口）
python ble_vofa_bridge.py --probe --name BM16

:: 确认能看到 -0.012,0.004,1.001,... 这样的行之后：
:: 3) 转发给虚拟串口，VOFA+ 连 COM11、协议 FireWater、6 通道
python ble_vofa_bridge.py --name BM16 --port COM10 --baud 9600
```

### 常用参数

| 参数 | 说明 |
| --- | --- |
| `--list` | 扫描并列出附近 BLE 设备（名称/地址/RSSI） |
| `--probe` | 连上后列出全部 service/characteristic，并把收到的文本打到控制台 |
| `--name X` | 按名字的一部分匹配设备（不区分大小写） |
| `--address X` | 直接指定 MAC/UUID，适合重名设备 |
| `--uuid X` | 只订阅这个特征值（UUID 前缀即可） |
| `--write-hex X` | 连接后先往第一个可写特征值发一串 hex（有些模块需要"开始上报"命令） |
| `--port COMx` | 转发到虚拟串口 |
| `--raw` | 打印原始 hex（排查编码/分包问题时用） |
| `--duration N` | 跑 N 秒后自动退出，方便脚本化验证 |

### 常见问题

**一包都收不到**

1. 板子上 `Devices → BT → Send` 要打开，`Status` 显示 `SEND 10Hz`；
2. `--probe` 看列出来的特征值，数据可能在另一个可通知的 UUID 上（用 `--uuid` 指定）；
3. 模块 UART 波特率和固件 `APP_BT_BAUD`（默认 9600）要一致；
4. 有些模块要先发一条"开始上报"命令，试试 `--write-hex 01`。

**收到的是乱码**

- 用 `--raw` 看原始字节：正常应该是可打印 ASCII（`2D 30 2E 30 31 32` 这种）；
- 如果是成对的乱码，基本就是波特率不对。

**数据有但 VOFA+ 不出波形**

- VOFA+ 里协议要选 **FireWater**，不是 JustFloat/RawData；
- VOFA+ 连的是 `COM11`（脚本写的那一端的**配对端**），别两边连同一个口；
- 通道顺序固定：`accX, accY, accZ, gyroX, gyroY, gyroZ`。
- 如果开的是 `Attitude → Send`，VOFA+ 通道数改成 **3**，顺序 `roll, pitch, yaw`；
  开 `Attitude → SendQuat` 则是 **4** 通道，顺序 `q0, q1, q2, q3`（w,x,y,z）。
  这几条流**互斥**（固件里打开一个会关掉另一个），别同时开。

**一行被拆成几段**

BLE 的 notify 一包最多 20 字节，一行 40 字节必然要拆 2~3 包。
脚本**按字节流原样转发**（不重组），虚拟串口和 VOFA+ 都是按流处理的，所以不影响解析。
命令行用 `--probe` 时脚本会自己做行重组，方便肉眼确认。

---

## host_test — 姿态解算库 / FireWater 库 / 适配层的 PC 回归

`source/lib/attitude` 和 `source/lib/firewater` **不依赖 STM32**（只有 `math.h` /
`stdio.h`），所以算法改完不用烧板，先在 PC 上跑一遍：

```bat
gcc -std=c99 -Wall -Wextra -O2 ^
    -Isource/lib/attitude -Isource/lib/firewater ^
    tools/host_test/lib_test.c ^
    source/lib/attitude/attitude.c ^
    source/lib/firewater/firewater.c ^
    -lm -o tools/host_test/lib_test.exe

tools/host_test/lib_test.exe
```

覆盖 70 项：静止水平、倾斜收敛（Mahony/Madgwick）、纯陀螺积分、转动中跟随、
3g 坏数据拒绝、零偏标定（含"板子在动"的拒绝）、调零/取消调零、NaN 输入、
dt 变化、FireWater 组帧（含四元数 4 通道）。

> 这是把"算法不对"和"传感器数据不对"分开的关键一步：
> 库这边过了，上板再出问题就只查 BMI088 的原始数据（`Devices → BMI088`）。

适配层 `bsp_attitude.c` 也能测：`stub_hal.h` 把 BMI088 / 时钟换成假的，
再把 BSP 头文件的 include guard 提前定义掉，测的是**仓库里真实的适配层代码**：

```bat
gcc -std=c99 -Wall -Wextra -O2 ^
    -include tools/host_test/stub_hal.h ^
    -Isource/bsp -Isource/cmsis -Isource/lib/attitude ^
    tools/host_test/bsp_test.c ^
    source/bsp/bsp_attitude.c ^
    source/lib/attitude/attitude.c ^
    -lm -o tools/host_test/bsp_test.exe

tools/host_test/bsp_test.exe
```

覆盖 44 项：100Hz 限速、上电第一帧加速度对齐、只有陀螺/只有加速度的降级、
零偏标定成功/进度/晃动拒绝/无陀螺不允许标定、调零/取消调零、四元数输出。

### PID + 电机应用层（`pid_test.c` / `stub_motor.h`）

电机闭环**不能靠"烧进去转两下"来调**：改一次增益就要烧一次板子，而且只能靠肉眼看。
这套测试把 `bsp_motor.c` 换成**假电机**（一阶机械模型 + 静摩擦死区 + 编码器量化 +
速度低通），测的仍然是仓库里真实的两份代码：

```
source/lib/pid/pid.c        位置式 / 增量式 PID
source/user/motor_app.c     速度环 + 跟随模式 + 堵转保护
```

```bat
gcc -std=c99 -Wall -Wextra -O2 ^
    -include tools/host_test/stub_motor.h ^
    -Isource/bsp -Isource/user -Isource/lib/pid ^
    tools/host_test/pid_test.c ^
    source/user/motor_app.c ^
    source/lib/pid/pid.c ^
    -lm -o tools/host_test/pid_test.exe

tools/host_test/pid_test.exe
```

覆盖 40 项：PID 库的 P/I/D/限幅/积分饱和/斜率限幅/NaN；M1 速度环的阶跃响应与稳态误差；
"手转 M1、M2 跟随"的最大误差/RMS/摆动次数/静态对齐；慢速跟随（齿隙/静摩擦）；
外加负载后能否拉回；位置环 Kp 从 5 扫到 40 的鲁棒性；前馈有没有用；堵转保护。

> 首次跑出来一个**真问题**：速度估计的低通只有 10ms 时，1ms 采样的量化噪声会让
> 增量式的 `Kp*(e0-e1)` 项在 ±40‰/ms 的斜率限幅上被**不对称地削掉一块**，
> 于是速度环的稳态偏高约 2%。把 `MOT_SPEED_TAU_MS` 改成 20ms 后偏置消失
> （见 `bsp/bsp_motor.h` 的说明）。这类问题在板子上只会表现为"怎么调都差一点"、
> 很难查，在 PC 上是一眼就能定位的数字。



