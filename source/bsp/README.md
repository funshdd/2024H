# source/bsp —— 板级驱动（Board Support Package）

本目录是把 `docs/pinout.txt` 的引脚定义落地成代码后的板级驱动集合。
所有外设驱动都**只从 `bsp_pinout.h` 取引脚**，改板/改线只需要改那一个文件。

主控：**STM32F401RET6 LQFP64**，标准外设库（StdPeriph），Keil MDK / ARMCC v5，C99。

---

## 1. 文件一览

| 文件 | 作用 |
| --- | --- |
| `bsp_pinout.h` | **引脚映射总表**（docs/pinout.txt 的代码版），无 .c |
| `bsp_debug.c/.h` | SWD 调试口（PA13/PA14）+ 调试冻结、调试器是否连接 |
| `bsp_clock.c/.h` | 系统时钟 84MHz（HSE 8MHz）、DWT 微秒延时、1ms SysTick 节拍 |
| `bsp_oled.c/.h` | OLED(SSD1306 128×64) 驱动，软件 I2C + 1KB 显存 |
| `bsp_oled_font.c/.h` | 8×16 ASCII 字模（0x20~0x7E，95 个） |
| `bsp_key.c/.h` | 4 个按键扫描 / 去抖 / 事件队列 |
| `bsp_buzz.c/.h` | 蜂鸣器驱动（PA15，PWM 方波 / GPIO 电平两种方式） |
| `bsp_spi2.c/.h` | SPI2 共用底层（BMI088 + NRF24L01），模式 0/3 动态切换 |
| `bsp_bmi088.c/.h` | BMI088 六轴 IMU 驱动（双 CS、加速度哑字节、单位换算） |
| `bsp_nrf24.c/.h` | NRF24L01 2.4G 收发驱动 |
| `bsp_uart2.c/.h` | USART2 收/发中断环形缓冲 + `UART2_Printf()`（发送不再阻塞） |
| `bsp_bm16.c/.h` | BM16 蓝牙模块驱动（PWRC/STAT + 行文本收发 + 整帧发送） |
| `bsp_attitude.c/.h` | 姿态适配层：100Hz 读 BMI088 + 安装方向 + 零偏标定（算法在 `lib/attitude`） |
| `bsp_motor.c/.h` | 双电机 TB6612（TIM5 双路 20kHz PWM）+ 编码器 TIM3/TIM4 + 1kHz 控制节拍（SysTick） |

> `lib/attitude`（纯算法，独立于 BMI088）、`lib/firewater`（FireWater 组帧）、
> `lib/pid`（位置式/增量式 PID）不放在 `bsp/` 下，见 [source/lib/README.md](../lib/README.md)。

Keil 工程 `source/project.uvprojx` 里已经加好 `bsp` / `lib` / `ui` 分组和头文件路径
（`.\bsp`、`.\lib\attitude`、`.\lib\firewater`、`.\lib\pid`），
并补了宏 `HSE_VALUE=8000000`（模板默认是 25MHz，和本板晶振不符）。

---

## 2. 引脚（来自 docs/pinout.txt / pinout.ioc）

| 功能 | 引脚 | 外设 | 备注 |
| --- | --- | --- | --- |
| OLED SCL | PA8 | I2C3_SCL | 本驱动用**软件 I2C** |
| OLED SDA | PC9 | I2C3_SDA | 开漏 + 上拉 |
| KEY UP | PA5 | GPIO 输入 | 上拉，按下接地（实测接线，和 pinout.txt 相反） |
| KEY DOWN | PA4 | GPIO 输入 | 同上 |
| KEY OK | PC4 | GPIO 输入 | 上拉，按下接地（和 pinout.txt 一致） |
| KEY BACK | PC5 | GPIO 输入 | 同上 |
| BUZZ | PA15 | TIM2_CH1 | PWM → S8050 → 蜂鸣器 |
| UART TX/RX | PA2 / PA3 | USART2 | |
| SPI2 MISO/MOSI/SCK | PC2 / PC3 / PB10 | SPI2 | BMI088 与 NRF24 共用 |
| BMI088 CSG/CSA | PB0 / PB1 | GPIO 输出 | 陀螺 / 加速度计片选 |
| BMI088 INT | PC7 / PC8 | EXTI | |
| NRF24 CE/CSN | PC11 / PB2 | GPIO | |
| BM16 PWRC/STAT | PD2 / PC12 | GPIO | |
| 灰度 1~4 | PA9~PA12 | GPIO 输入 | 上拉 |
| 灰度 5~8 | PB15~PB12 | GPIO 输入 | 上拉 |
| 电机 AIN1/AIN2 | PB8 / PB9 | GPIO | 方向 |
| 电机 BIN1/BIN2 | PC0 / PC1 | GPIO | 方向 |
| 电机 PWMA | PA0 | TIM5_CH1 | 20kHz |
| 电机 PWMB | PA1 | **TIM5_CH2** | 改过！不用 TIM2_CH2，原因见 §9.1 |
| 电机 STBY | PB5 | GPIO | 高 = 使能 |
| 编码器 A | PB7/PB6 | TIM4_CH1/CH2 | 四倍频 |
| 编码器 B | PA7/PA6 | TIM3_CH1/CH2 | 四倍频 |
| 控制节拍 | 无引脚 | SysTick 更新中断 | 1kHz，只做电机闭环 |
| SWD | PA13/PA14 | SYS | 别动 |

### ⚠ 两个需要注意的地方

1. **PA15 冲突**：`docs/pinout.txt` 里 PA15 既写成 `NRF24L01 IRQ`，又写成 `BUZZ PWM`。
   同一个脚不能同时做输入和输出，参考 `pinout.ioc`（PA15 = TIM2_CH1 PWM）本工程把
   PA15 判给**蜂鸣器**。NRF24L01 的 IRQ 需要改板，或者干脆不用 IRQ、改成读 STATUS 寄存器。
2. **按键电平**：CubeMX 里 PA4/PA5/PC4/PC5 是纯输入、没配上下拉，板上也没看到独立的
   上拉电阻，所以驱动里用**内部上拉 + 按下接地（低有效）**。如果实测电平相反，
   把 `bsp_key.h` 里的 `KEY_ACTIVE_LOW` 改成 `0` 即可（会自动切内部下拉）。

---

## 3. 初始化顺序（必须）

```c
BSP_Debug_Init();   /* 1. SWD 调试口 + 调试冻结（不依赖时钟） */
BSP_Clock_Init();   /* 2. 84MHz，必须在最前面 */
BSP_Delay_Init();   /* 3. DWT 微秒延时（OLED 软件 I2C 要用） */
BSP_Tick_Init();    /* 4. 1ms 节拍（按键去抖 / 蜂鸣器计时要用） */

Key_Init();         /* 5. 各外设 */
Buzzer_Init();
OLED_Init();
```

## 3.1 调试口 SWD

| 引脚 | 功能 | 说明 |
| --- | --- | --- |
| PA13 | SWDIO | AF0，**不要挪作它用** |
| PA14 | SWCLK | AF0，**不要挪作它用** |

**关键：本工程把 PA15 给了蜂鸣器（TIM2_CH1），而 PA15 在 STM32F4 上是 JTAG 的
JTDI。所以调试器必须用 SWD 模式，不能用 JTAG**，否则调试器要靠 JTDI 通信、
固件却在把 PA15 当 PWM 输出推挽驱动，两边直接打架。

Keil 里设置：`Options for Target → Debug → Settings`

- **Port = SW**（不是 JTAG）
- **Connect = under Reset**（建议固定成这样，省得每次手动按复位）
- Reset = Autodetect（或 HW RESET）；线长/杜邦线时把 SWD 时钟降到 1.8MHz

`BSP_Debug_Init()` 做三件事，目标是 **只保留 SWD，JTAG 彻底不在**：

1. **钉住 SWD**（`BSP_Debug_ConfigSwdPins()`）：PA13/PA14 显式配成 AF0，
   取值与复位默认值完全一致 —— **速度用 Low（复位默认）、SWDIO 上拉、SWCLK 下拉**，
   不加大边沿速度，避免长排线振铃。可用 `BSP_DEBUG_CONFIG_SWD_PINS = 0` 跳过。
2. **释放 JTAG**（`BSP_Debug_ReleaseJtag()`）：

   | 引脚 | JTAG 功能 | 本工程 | 结果 |
   | --- | --- | --- | --- |
   | PA13 | JTMS/SWDIO | **SWD** | 保留 |
   | PA14 | JTCK/SWCLK | **SWD** | 保留 |
   | PA15 | JTDI | 蜂鸣器 TIM2_CH1（默认高阻输入） | 已释放 |
   | PB3 | JTDO | 普通输入 + 下拉 | 已释放 |
   | PB4 | NJTRST | 普通输入 + 下拉 | 已释放 |

3. **调试冻结**：内核被暂停时 TIM2~TIM5、IWDG、WWDG 一起停住，
   否则单步调试时蜂鸣器会一直响、看门狗还可能把芯片复位。

> **STM32F1 和 F4 的区别**：F1 用
> `GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE)` 关 JTAG；
> **F4 没有 AFIO / SWJ_CFG**（本工程标准库里也没有 `GPIO_PinRemapConfig`），
> "关掉 JTAG"就是把脚从 AF0(JTAG) 换成普通 IO 或别的复用功能。

实测下发的配置（桩函数抓的）：

```
[GPIOA 时钟]
PA13 <- AF  PULL-UP   speed=0   PA13 <- AF0  (SWD 正确)
PA14 <- AF  PULL-DOWN speed=0   PA14 <- AF0  (SWD 正确)
[GPIOB 时钟]
PB3  <- IN  PULL-DOWN
PB4  <- IN  PULL-DOWN
```

还可以运行时自检 JTAG 到底关没关干净：

```c
if (BSP_Debug_JtagReleased()) { /* PA15/PB3/PB4 都不是 AF0，JTAG 已关 */ }
else                          { /* 还有脚挂着 JTAG */ }
```

判据：`MODER` 不是"复用"→ 肯定不是 JTAG；是复用但 `AFR != 0`→ 是别的外设（如 TIM2），
也不是 JTAG。

另外提供了两个查询函数：

```c
if (BSP_Debug_IsAttached()) { /* 有调试器连着 */ }
if (BSP_Debug_IsHalted())   { /* 内核被暂停 */ }
```

> ⚠️ **SW / JTAG 这个选项不在工程文件里**：`project.uvoptx` 里只存了
> `pMon = STLink\ST-LINKIII-KEIL_SWO.dll`、`uTrg=1`（硬件目标）这类信息，
> 端口选择是 ST-Link 驱动自己的全局设置。所以换电脑/换工程后要重新确认一次。

### 连不上 / 只能下载一次怎么办

按这个顺序，基本第 1、2 步就解决：

1. **Port 确认是 SW** —— 用 JTAG 时 PA15(蜂鸣器) 会和 JTDI 打架，
   典型现象就是"复位瞬间能连上、一放开工件代码跑就再也连不上、只能下载一次"；
2. **Connect 改成 `under Reset`** —— 让 Keil 每次下载都自动"复位时连"，
   不用再手按复位键；
3. **板子用自己电源供电**。ST-Link 的 3V3 只有 100mA 左右，OLED 电荷泵 + 蜂鸣器
   一开，电压一塌就掉链接（现象同样是"刷完就失联"）。此时 ST-Link 只接
   SWDIO/SWCLK/GND 三根线即可，3V3 不用接；
4. ST-Link 拔插一次（克隆器容易自己卡死），SWD 时钟降到 1.8MHz；
5. 用 **STM32CubeProgrammer / ST-LINK Utility**：Connect under reset →
   **Full chip erase**；
6. 兜底：**BOOT0=1 → 上电 → 全片擦除 → 断电 → BOOT0=0**。

另外提供了两个查询函数，方便写"只在调试时"生效的代码：

```c
if (BSP_Debug_IsAttached()) { /* 有调试器连着 */ }
if (BSP_Debug_IsHalted())   { /* 内核被暂停 */ }
```

`bsp_clock.c` 会**覆盖**工程模板 `system_stm32f4xx.c` 里的 PLL 结果：
模板的 PLL 参数是按 25MHz 晶振写的（`PLL_M=25, PLL_P=2`），而本板是 8MHz 晶振，
按模板跑只有 53.76MHz。`BSP_Clock_Init()` 重新配置 RCC 并直接给
`SystemCoreClock` 赋 84MHz，所以调用之后 `SystemCoreClock` 才是对的。

时钟树：`SYSCLK 84MHz / AHB 84MHz / APB1 42MHz / APB2 84MHz`，
APB1 定时器时钟 = 84MHz（TIM2 蜂鸣器用它算频率）。

---

## 4. OLED 驱动（相对 `drivers/oled` 的改动）

移植来源：`drivers/oled/OLED.c`（STM32F1 标准库 + 软件 I2C）。

改了什么：

1. **引脚**从 PB8/PB9 换到 PA8/PC9，取自 `bsp_pinout.h`；
2. **补了 I2C 时序延时**。原驱动一个延时都没有，靠 F1@72MHz 的指令周期凑时钟；
   换到 F4@84MHz 后 SCL 会跑到好几 MHz，超出 SSD1306 的 400kHz 规格。现在用
   `BSP_Delay_Us()` 控制半周期，默认 1µs ≈ 420kHz（贴规格上限，整屏刷新 ≈23ms）；
   排线长/干扰大就改回 2 ≈ 250kHz，运行中也能用 `OLED_SetI2CDelay(2)` 临时降速；
3. **加了 1KB 显存（framebuffer）**。原来每写一个字符就立刻发一次 I2C，整屏刷新
   会看到明显的撕裂；现在所有绘图只改内存，由 `OLED_Refresh()` 统一刷屏；
4. **整页连续写**。刷新一页只发一次 Start/Stop + 128 字节，而不是原来的
   "每个字节一次 Start/Stop"，速度约 4 倍；
5. **初始化命令逐个发送**（一个字节一帧，和原驱动一致），外加电荷泵打开后等
   100ms 再写显存——这两点是为了最大程度兼容 SSD1315 这类"仿 SSD1306"的屏；
6. **检查从机 ACK**：`OLED_Init()` 返回非 0 说明屏没应答（带 IDR 自检，读不到
   引脚电平就自动放弃判定，不会误报）；
7. 新增画点/画线/矩形/贴图/浮点数/`printf`/自检图等接口。

### 屏控制器 / 列偏移

本板屏是 **HS96L03W2C03（0.96" 128×64，SSD1315）**，与 SSD1306 指令兼容，
默认配置即可（列偏移 0）。

如果换上 1.3" 的 **SH1106**（GDDRAM 是 132 列，可见区是第 2~129 列），把
`bsp_oled.h` 里的 `OLED_CONTROLLER` 改成 `OLED_CTRL_SH1106`，或者运行中调用
`OLED_SetColumnOffset(2)`：否则整屏会左移 2 像素、右边多一条竖线、字符像被切断。

### 显示不正常时怎么查

先跑自检图：

```c
OLED_TestPattern();     /* 外框 + 满 16 字符一行 + 4 像素竖条 + 当前偏移 */
OLED_Refresh();
```

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 外框有一边不是 1 像素、整体偏 1~3 像素、右边多一条竖线 | 列偏移不对（132 列屏） | `OLED_SetColumnOffset(2)` |
| 边框/竖条边缘毛刺、随机噪点、字符缺笔画 | I2C 太快或上拉太弱 | `OLED_SetI2CDelay(10)`（≈50kHz） |
| **内容/位置都对，但笔画是一串"点"、隔行发暗** | **初始化参数和这块屏不匹配（0xD9/0xDB/0xDA/0xD5）** | **`OLED_ApplyVariant()` 逐组试，见下** |
| 只有半屏有内容 / 上下重影 | 多路复用率或 COM 配置不匹配 | 屏不是 128×64 |
| 完全黑屏 | 没 ACK / 没供电 / 电荷泵 | 看 `OLED_Init()` 返回值 |

`OLED_Init()` 返回 `OLED_OK(0)` 表示收到了从机应答，返回值本身就是第一道体检。

### 初始化参数组（屏幕显示"隔行/点阵"时用）

0.96" 128×64 I2C OLED 市面至少有 SSD1306 / SSD1315 / SH1106 / SSD1309 几种
控制器，指令集一样但 `0xDA`(COM 引脚配置)、`0xD9`(预充电)、`0xDB`(VCOMH)、
`0xD5`(显示时钟) 取值不同。

**本板 HS96L03W2C03(SSD1315) 已上板确认：用第 0 组 `0xDA = 0x12`**，也就是
数据手册给 128×64 屏的标准值。

`0xDA` 这个参数决定"用多少行"：

| 参数 | 含义 | 用在 128×64 上会怎样 |
| --- | --- | --- |
| `0x12` (A[4]=1) | 64 行全用 | ✅ 正常 |
| `0x02` (A[4]=0) | 只用偶数行 0,2,…,62 | ❌ 只用了一半行：**笔画变成一串点、屏幕上一道道横空行、外框下边(第 63 行)看不到** |

这个"隔行"现象是真的会碰到的（论坛里叫"0.96 OLED 隔行不亮"），排查时记住：
**先看自检图的下边框**——它画在第 63 行，属于奇数行；下边框不见了基本就是这个问题。

`bsp_oled.c` 里给了 8 组（`s_variants`），运行中可切，用来排查换屏的情况：

```c
OLED_ApplyVariant(0);   /* 0 = COM 12，本板默认 */
OLED_DisplayOn();
```

`main.c` **不再**内置那套按键调参界面（OLED 参数已定稿）。需要再排查屏时，
直接调接口即可，例如：

```c
OLED_ApplyVariant(1);       /* 换成第 1 组参数（0x02，会隔行） */
OLED_DisplayOn();
OLED_TestPattern();         /* 画自检图 */
OLED_Refresh();
OLED_Fill(0xFF);            /* 全白，判断 64 行是否都在工作 */
OLED_Refresh();
```

> 判断"行有没有全亮"最快的方法是看**全白**那一屏：
> 一整片白 = 64 行都正常；出现一道道横条纹 = 还在隔行点亮。

| 组 | 名字 | 0xDA | 0xD9 | 0xDB | 0xD5 | 备注 |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | **COM 12** | **0x12** | 0xF1 | 0x30 | 0x80 | **本板默认，已确认正常** |
| 1 | COM 02 | 0x02 | 0xF1 | 0x30 | 0x80 | 128×32 屏的配置，本板会隔行 |
| 2 | COM 22 | 0x22 | 0xF1 | 0x30 | 0x80 | A[5]=1 重映射 |
| 3 | COM 32 | 0x32 | 0xF1 | 0x30 | 0x80 | A[5]=A[4]=1 |
| 4 | SH1106 | 0x12 | 0x22 | 0x35 | 0x80 | 改用 0xAD/0x8B + 0x32 开 DC-DC |
| 5 | PRE 22 | 0x12 | 0x22 | 0x35 | 0x80 | 只改预充电/VCOMH |
| 6 | CLK 20 | 0x12 | 0xF1 | 0x30 | 0x20 | 慢时钟 |
| 7 | CLK F0 | 0x12 | 0xF1 | 0x30 | 0xF0 | 快时钟 |

### API 速查


```c
uint8_t rc = OLED_Init();          /* 0=OK, 1=无应答 */

OLED_Clear();                      /* 清显存（不清屏） */
OLED_ShowString(1, 1, "HELLO");    /* 行1~4，列1~16，8x16 字体 */
OLED_Printf(2, 1, "%d %.2f", 42, 3.14f);
OLED_ShowFloat(3, 1, 3.14159f, 1, 3);
OLED_DrawRectangle(0, 0, 128, 64, OLED_WHITE);
OLED_DrawLine(0, 0, 127, 63, OLED_WHITE);
OLED_ShowImage(40, 24, 48, 16, logo);   /* 1bpp 位图，高位在左 */

OLED_Refresh();                    /* 整屏刷新 */
OLED_RefreshLines(3, 4);           /* 只刷第 3~4 行（每行 16 像素） */
OLED_RefreshPage(0);               /* 只刷第 0 页（8 像素） */

OLED_DisplayOff(); / OLED_DisplayOn();
OLED_SetContrast(0xCF);
OLED_SetInvert(1);

OLED_TestPattern();                /* 自检图：外框+满行字符+竖条 */
OLED_SetColumnOffset(2);           /* 132 列屏(SH1106) 用 2 */
OLED_SetI2CDelay(10);              /* 花屏时先降速到 ~50kHz 试试 */
```

> 注意：所有绘图函数**只改显存**，不刷新就看不见，这是和其它"直接写屏"的
> OLED 驱动最大的区别。

---

## 5. 按键驱动

```c
Key_Init();

/* 主循环里周期调用 */
Key_Scan();

KeyEvent_t evt;
while (Key_GetEvent(&evt)) {
    switch (evt.Type) {
        case KEY_EVENT_PRESS:      /* 按下（已去抖，约 20ms） */ break;
        case KEY_EVENT_RELEASE:    /* 抬起 */ break;
        case KEY_EVENT_LONG_PRESS: /* 按住 800ms */ break;
        case KEY_EVENT_REPEAT:     /* 长按后自动连发（可关） */ break;
    }
    evt.Id;   /* KEY_ID_UP / DOWN / OK / BACK */
}

Key_IsPressed(KEY_ID_OK);      /* 当前是否按住 */
Key_GetPressedMask();          /* 位图 bit0=UP */
Key_GetPressCount(KEY_ID_UP);  /* 累计次数 */
```

- 采样周期 10ms、去抖 2 次，参数都在 `bsp_key.h` 顶部；
- 事件队列深度 16，满了丢最老的，不会因为主循环卡顿漏按键；
- `Key_Scan()` 内部按 `BSP_Tick_Get()` 限速，主循环调多快都不会乱。

---

## 6. 蜂鸣器驱动

PA15 → S8050(Q1) → BUZ1。用 TIM2_CH1 输出 PWM 方波驱动（2.8kHz 谐振点，
占空比 50% 最响）；无源/有源都能出声，有源的话把占空比给 100% 更干净。

```c
Buzzer_Init();                       /* 初始化后静音 */

Buzzer_BeepDefault(30);              /* 2.8kHz 响 30ms，非阻塞 */
Buzzer_Beep(1800, 120);              /* 指定音调 */
Buzzer_Task();                       /* 主循环里调用，到点自动停 */

Buzzer_On();  Buzzer_Off();  Buzzer_Toggle();
Buzzer_SetFreq(2800);                /* 20~20000Hz */
Buzzer_SetDuty(50);                  /* 0~100，50% 最响 */
```

### ★ 按需接管 PA15（重要）

本板实测：**固件只要一驱动 PA15，SWD 下载/调试就可能失败**（PA15 与 PA14(SWCLK)
相邻，而且 PA15 本身就是 JTAG 的 JTDI）。所以驱动层不在初始化时接管这个脚：

| 时机 | PA15 状态 | SWD |
| --- | --- | --- |
| 复位后 → `Buzzer_Init()` | **输入 + 下拉**（高阻、静音、完全不驱动） | ✅ 干净 |
| 第一次 `Buzzer_On/Beep` | 这时才配成 **AF1 / TIM2_CH1**，之后一直保持 | 可能断 |

也就是：**上电到第一次响之间，调试口是干净的**，下载、单步都不受影响。
`main.c` 里的开机提示音默认关掉（`APP_BEEP_ON_BOOT = 0`），正是为了不破坏这个窗口。

实现要点：

- TIM2 计数时钟从 `RCC->CFGR` 的 APB1 分频推算，不依赖 `HSE_VALUE` 宏，改主频不会跑调；
- ARR 限制在 16 位内，频率低时自动加大 PSC；
- `CCR = 0` 表示静音（计数器常开，不用反复启停 TIM）；
- **TIM2 时基归蜂鸣器所有**：电机 B 通道的 PWMB 是 TIM2_CH2(PA1)，写电机驱动时
  只要 `TIM_OC2Init()` 配 CH2，不要再 `TIM_TimeBaseInit(TIM2, ...)`，否则会改掉
  蜂鸣器的频率。

### 为什么"上电 / 下载时会叫一声"

PA15 的复位默认状态是 **AF0(JTDI) + 内部上拉**，这个上拉会把 S8050 基极顶高、
让蜂鸣器导通。所以：

| 场景 | 现象 | 处理 |
| --- | --- | --- |
| 上电/复位后、`Buzzer_Init()` 之前（几十 ms） | 叫一声 | `Buzzer_EarlyOff()` 放在 main 第一句，把窗口压到 µs 级 |
| 芯片被调试器**按在复位里**（Connect under Reset） | 整个下载过程一直响 | 软件管不了（固件没运行），需要**硬件兜底** |
| 下载时"啸叫"（跟着数据变调） | 调试器在用 **JTAG**，TDI(PA15) 在高速翻转 | Port 改成 **SW** |

**硬件兜底建议**：PA15 对地加一个 **10k 下拉**（或三极管基极对地 10k）。
这样只要固件没主动驱动，蜂鸣器就一定是关的——芯片在复位里、在 ISP 模式、
在调试器手里都安静。现在板上没有这个下拉，完全靠 JTAG 脚自带的弱上拉。

> 反过来说：如果蜂鸣器在"PA15 只被弱上拉"这种微安级基极电流下就能响，
> 那它多半是**有源蜂鸣器**（自带振荡）。验证：`Buzzer_SetDuty(100); Buzzer_On();`
> 给出干净持续音 = 有源（该用直流驱动）；什么都不响 = 无源（该用 2.8kHz 方波）。

### ⚠ PA15 会打断 SWD —— 本板实测

本板实测结论：**固件只要一驱动 PA15，SWD 下载/调试就失败**；把蜂鸣器相关代码去掉，
下载立刻恢复正常。原因是这个脚同时背着三件事：

1. **PA15 = JTAG 的 JTDI** —— 调试器若用 JTAG，会和固件抢这个脚；
2. **PA15 与 PA14(SWCLK) 是相邻脚（LQFP64 第 50 / 49 脚）** —— 手工焊容易连锡，
   连上就是两个推挽输出对推，SWD 边沿被毁；
3. 长杜邦线上，PA15 的强驱动也可能串扰到隔壁的 SWCLK。

所以驱动层做了**按需接管**：

| 时机 | PA15 状态 |
| --- | --- |
| 复位后 ~ `Buzzer_Init()` | `Buzzer_EarlyOff()` 配成 **输入 + 下拉**（高阻、静音、不驱动） |
| 第一次发声（`Buzzer_On/Beep`） | 这时才配成 **AF1 / TIM2_CH1**，之后一直保持 |

也就是说：**上电到第一次响之间，调试口是干净的**，下载、单步都不受影响。
`main.c` 里的开机提示音默认关掉（`APP_BEEP_ON_BOOT = 0`），正是为了不破坏这个窗口。

需要单步调试"会响的那段代码"时，把 `bsp_buzz.h` 里的

```c
#define BSP_BUZZER_ENABLE   0    /* 0 = 蜂鸣器彻底关闭，PA15 永远保持高阻 */
```

关掉即可。

> **硬件层面建议**：如果万用表量 PA14(49 脚) 和 PA15(50 脚) 是通的（几 Ω），
> 就是连锡，必须重新焊开——两个推挽对推会发热、长期会伤脚。
> 另外建议 PA15 对地加 10k 下拉，这样芯片在复位/ISP 模式时蜂鸣器也是关的。

---

## 7. 传感器与通信模块（SPI2 / BMI088 / NRF24L01 / BM16）

移植自 `drivers/` 下三份 F1 标准库工程，引脚全部改成 `bsp_pinout.h`，
通信层改成"带超时、不阻塞"的写法。

| 文件 | 内容 |
| --- | --- |
| `bsp_spi2.c/.h` | SPI2 主机（PC2 MISO / PC3 MOSI / PB10 SCK），**支持模式 0/3 动态切换** |
| `bsp_bmi088.c/.h` | 六轴 IMU：初始化、CHIP_ID、原始值、换算（g / °·s⁻¹ / °C） |
| `bsp_nrf24.c/.h` | 2.4G 收发：寄存器层 + 收发原语（不阻塞主循环） |
| `bsp_uart2.c/.h` | USART2 收/发双中断环形缓冲（各 256B）+ `UART2_Printf()` |
| `bsp_bm16.c/.h` | BM16 蓝牙模块：PWRC/STAT 控制 + 行文本收发 + 整帧发送 |
| `bsp_attitude.c/.h` | 姿态适配：100Hz 采样 BMI088 + 安装方向 + 标定状态机（见 7.8） |

### 7.1 共用 SPI2：两个器件都用模式 0

| 器件 | SPI 模式 | CPOL/CPHA | 时钟 |
| --- | --- | --- | --- |
| BMI088 | **0** | 0 / 0（SCK 空闲**低**） | ≤10MHz |
| NRF24L01 | **0** | 0 / 0（SCK 空闲**低**） | ≤10MHz |

> ⚠ **BMI088 必须用模式 0，不要改成模式 3。**
> Bosch 手册写"模式 0 和模式 3 都支持"，但本板实测（同一条 SPI2、5.25MHz、同一块模块）：
>
> ```
> 模式 0 -> ChipID 读回 1E/0F   正常
> 模式 3 -> ChipID 读回 FE/FE   两颗芯片都不应答（SDO 全程不驱动 = 浮空值）
> ```
>
> 模式 3 时驱动"看起来在通信"（时钟有、字节有来有回），但芯片锁不到命令字节，
> 所以怎么改哑字节、改时序、改重试都没用。要复验这一点，调驱动里的
> `BMI088_Probe(BSP_SPI2_MODE_3, &acc, &gyro)`（**两边都读到才是真的对**）。

`SPI2_SetMode()` 会缓存当前模式，只有真正变化时才重配（`SPI2_ForceMode()` 绕过缓存）。

**BMI088 用软件 SPI（bit-bang，约 500kHz），NRF24L01 用硬件 SPI2**，两者共用
PC2/PC3/PB10，靠 `SPI2_AttachBus()` 分时切换引脚模式：

```
SPI2_AttachBus(0)  -> PC2=输入上拉，PC3/PB10=推挽输出   （BMI088 的软件 SPI）
SPI2_AttachBus(1)  -> 三根线回到 AF 复用                （NRF24 的硬件 SPI）
```

切换是**有缓存**的（重复调用零开销），而且硬件 SPI 的底层函数
（`SPI2_SwapByte` / `SPI2_SetMode` / `SPI2_ForceMode`）会自动切回复用模式，
所以 NRF24 那边一行都不用改。

**为什么 BMI088 不用硬件 SPI**：这颗模块（尤其是陀螺那颗 die）的 SDO 在
"字节与字节之间"余量很小，硬件 SPI 两个字节只隔几十 ns，从机来不及准备 →
读出来是错位数据（静态时是假常数、一动就乱）。官方驱动 (`drivers/bmi088_driver`)
就是纯软件 SPI、每 bit 有微秒级间隔，所以从来没这个问题。

代价：读一次三轴+温度约 **500µs**（原来 30µs）。菜单 200ms 刷新完全无感；
如果以后做 100Hz 姿态，占 5% CPU，也可以接受。想再快就改
`bsp_bmi088.c` 里的 `BMI_BB_HALF_US`（默认 1µs，改成 0 就是"能跑多快跑多快"）。

**两个 CS 必须互斥**：一次只能选中一个，而且 CS 拉高到下一次拉低之间要留空隙，
驱动里每次事务后补了 `BSP_Delay_Us(2)`。

### 7.2 BMI088 的四个坑

1. **加速度计读寄存器要多一个哑字节**
   发完 `reg|0x80` 后，第一个字节是无效的，真数据从第 2 个字节开始。
   陀螺仪没有这个问题。驱动里 `Bmi_ReadAcc()` 已经吃掉它 —— 这是"ID 读出来是 0x00
   或 0xFF"的头号原因。
2. **SPI 模式必须是 0**（见 7.1 的实测表），改成 3 会读回 `FE/FE`。
3. **★ 初始化里不要写软复位（0xB6）——这是"每次 RESET 结果不一样"的真正原因**

   `SOFTRESET` 会把 die 的接口模式**推回 I2C / 未定义**，之后必须靠一个 **CS 下降沿**
   才能切回 SPI。如果这个下降沿落得比"die 内部重启完成"更早，切换就不生效 ——
   这颗 die 会**一直停在 I2C**，整次会话读回的全是 `0xFF` / `0xFE`。

   现象非常有欺骗性：**同一块板、反复按 RESET，结果每次都可能不同** ——
   `1E/0F`、`1E/FF`、`FF/FF` 随机出现，看起来像接触不良或"上电抽签"，
   实际上是我们自己每开机都复位了一次芯片。

   **解决办法：初始化时不发软复位**（`BMI088_SKIP_SOFTRESET` 默认 **1**，
   见 [bsp_bmi088.h](bsp_bmi088.h)）。芯片上电后寄存器本来就是默认值，
   写 CONF/RANGE/PWR_CTRL 完全不依赖复位 —— 复位只是"清场"，
   而它恰好是引入 I2C 回退的那一步。

   > 实测：改成跳过软复位后，反复按 RESET 稳定出 `1E/0F`。
   >
   > 只有在调试"芯片状态被外部改乱、需要强制清场"时才临时改回 0。

   换 SPI/I2C 硬切换（模块上的 PS 焊盘）仍然**必须断电重上电**，这一点没变。
4. **★ 第 7 脚 `PS` 必须硬接到 3V3（这是最坑的一条）**

   BMI088 里面是**两颗独立的 die**，各自在**上电瞬间**采样 `PS` 决定走 SPI 还是 I2C：

   | PS | 该 die 的接口 |
   | --- | --- |
   | 3V3 | SPI |
   | GND | I2C |
   | 悬空（≈1.65V） | **随机** |

   而很多模块的 PS 是"10k 上拉 + 10k 下拉 + 一个焊桥"选出来的：**焊桥不焊就是 1.65V**，
   正好卡在门限上。于是同一块模块会出现：

   - 某次上电两颗都抽到 SPI → `ChipID = 1E/0F`，`GyroStat` 能到 `288/300`；
   - 另一次上电陀螺那颗抽到 I2C → `ChipID = 1E/FF`，`GyroStat = 0/300`；
   - 加速度计那颗阈值偏一点，所以它往往一直正常 —— 表现就是"只有陀螺不通"。

   **这种"要么几乎全对、要么全错"的二分现象，是 PS 悬空的指纹**；
   接触不良只会给出持续的中间比例，不会 0/100 来回跳。

   **修法**：模块上标 `IIC` 的焊盘按官方驱动 README「图 8」焊到 SPI 位置，
   或者直接飞线 `PS → VCC`。**改完必须断电重上电**（按复位不够，PS 只在上电时采样）。

   菜单里 `Devices → BMI088 → GyroStat` 就是给这条用的：连读 300 次陀螺 ID，
   显示 `读对/FF/00`。改之前它会随机在 `0/300/0` 和 `≈290/…/…` 之间跳，
   改之后应该稳定在高位。

换算系数按 Bosch 手册：

```
加速度  LSB/g   = 32768 / 量程        (3g/6g/12g/24g)
陀螺仪  LSB/dps = 32768 / 量程        (125~2000dps)
温度    °C      = raw*0.125 + 23      (11 位有符号)
```

> 原工程用的 4096/2048/1024/512（LSB/g）与手册的 32768/量程 对不上，
> 移植时按手册改了 —— 否则 6g 量程下算出来的 g 值会差 2.7 倍。

CHIP_ID：加速度 `0x1E`，陀螺仪 `0x0F`。`BMI088_Init()` 先校验 ID 再配置，
返回 `BMI088_ERR_ACC_ID` / `BMI088_ERR_GYRO_ID` 能直接定位是哪个没通。

### 7.3 NRF24L01

- **不用 IRQ 引脚**：PA15 被蜂鸣器占了（而且驱动 PA15 会影响 SWD），
  改成轮询 `STATUS` 的 `RX_DR` 位；
- 收发是"两段式"：`NRF24_Send()` 立即返回，之后用 `NRF24_TxResult()` 查结果

  ```
  0 = 还在发    1 = 成功(TX_DS)    2 = 失败(MAX_RT 重传超限)
  ```
- 在线探测：写 `CONFIG` 再读回来比对，`NRF24_Init()` 返回 0 就是没插好/没供电；
- 默认参数：通道 40（2440MHz）、1Mbps、0dBm、5 字节地址、8 字节包、重试 15 次。

> 供电一定要 10µF + 0.1µF 去耦，否则典型现象就是"寄存器读得到、数据发不出去"。

### 7.4 BM16 蓝牙（USART2）

- 引脚：PD2 `PWRC`（输出，电源控制）、PC12 `STAT`（输入，就绪状态）；
- 协议按"一行"处理（`\r\n` 结尾），默认 **9600** 8N1；
- 极性做成了宏，模块不一样只改这两行：

  ```c
  #define BM16_PWRC_ON_LEVEL      1U   /* PWRC 输出高 = 上电 */
  #define BM16_STAT_READY_LEVEL   1U   /* STAT 读到高 = 就绪 */
  ```
- `BM16_Init()` 会等 800ms；没插模块就返回 `BM16_ERR_NOT_READY`，不会卡死。

**菜单**：`Devices → BT`

```
BT
 |- Status      -> OFF / ON / SEND 20Hz
 |- Stat        -> PWRx STATx（引脚原始电平，诊断用）
 |- Connect     -> 给模块上电
 |- Disconnect  -> 停止发送 + 断电
 \- Send        -> 开关：按一下开始发 FireWater，再按一下停
```

> ⚠ **STAT 不能当"能不能发"的判据。**
> 很多蓝牙模块的 STAT 是**"已配对"输出**：LED 在闪 = 已上电但未配对，STAT 一直是低；
> 本板实测插着模块、LED 在闪，STAT 仍然读 0。所以现在的分工是：
>
> - **能不能发** → 看 `PWRC` 是否真的在给模块上电（`BM16_IsPowered()`，读输出寄存器，
>   不是猜的）；
> - **就绪与否** → 看 `STAT`（`BM16_IsReady()`），只显示、不拦截发送。
>
> `Stat` 那一行显示原始电平，用来判断这个脚到底接到了什么：
> 插着模块时一直 `STAT0` ⇒ 脚没接到模块，或模块 STAT 低有效（改
> `BM16_STAT_READY_LEVEL`）；跟着 LED 一起闪 ⇒ 这脚接的是 LED 信号，不能当就绪用。

**发送格式 = VOFA+ 的 FireWater 协议**（[main.c](../user/main.c) 里的 `AppBtTask()`）：

```
accX,accY,accZ,gyroX,gyroY,gyroZ\n        例： -0.012,0.004,1.001,0.32,-0.11,0.05
```

- 纯 ASCII、逗号分隔、`\n` 结尾；通道顺序固定（加速度 g，陀螺 °/s），共 **6 通道**；
- 上位机 VOFA+ 里把串口协议选 **FireWater**、通道数设 **6**、波特率与本工程一致；
- 每帧自己读一次 SPI（不依赖菜单停在 IMU 页），缓冲放不下一整帧就丢这一帧，绝不发半行；
- 带宽账（9600 波特 ≈ 960 字节/秒）：6 通道 × 10Hz ≈ 400 字节/秒，余量充足；
  想更快就把 `APP_BT_BAUD` 改成 115200（模块也要用 AT 指令改）；

> ★ **本板上的蓝牙模块是 BLE，不是经典蓝牙（SPP）。**
>
> | | 经典蓝牙（HC-05） | BLE（本板） |
> | --- | --- | --- |
> | Windows 配对后 | 生成"标准串行 over 蓝牙链接" COM 口 | **不生成 COM 口** |
> | VOFA+ 直连 | 能 | **不能** |
> | 数据通道 | SPP 透明串口 | GATT characteristic + notify |
>
> 固件这一段（USART2 → 模块 → 空中）是好的，缺的是"BLE → 虚拟串口 → VOFA+" 这一跳。
> 用 `tools/ble_vofa_bridge.py` 桥接（见 [tools/README.md](../../tools/README.md)）：
>
> ```bat
> python ble_vofa_bridge.py --probe --name BM16                 :: 先确认能收到数据
> python ble_vofa_bridge.py --name BM16 --port COM10 --baud 9600 :: 转发给 VOFA+(COM11)
> ```
>
> 不想折腾的话，换一块**经典蓝牙**模块（HC-05/JDY-31）最省事：固件一行都不用改，
> `PWRC/STAT` 两个脚空着即可，VOFA+ 直接连配对后出现的 COM 口。

**速率**（`main.c` 顶部两个宏）：`APP_BT_BAUD = 9600`、`APP_BT_PERIOD_MS = 100`（10Hz）。
**本板是 BLE**，带宽比有线串口紧：默认 MTU 20 字节一包、连接间隔几十 ms，
实际有效吞吐约 1~2 KB/s，所以 10Hz（一行约 40 字节 → 400 B/s）比较稳。
确认不丢包再往 50ms 试。

> ⚠ **发送是"整帧"的**：`BM16_SendFrame()` 先查发送缓冲空位，放不下一整行就整帧丢掉。
> 绝不发半行 —— 半行会让上位机解析出一个错误的点，看起来像"数据偶尔跳一下"。

### 7.5 USART2 收发中断

`USART2_IRQHandler()` 在 `user/stm32f4xx_it.c` 里，实际处理在 `bsp_uart2.c` 的
`UART2_IrqHandler()`：

- **接收**：只负责往 256 字节环形缓冲塞字节，主循环慢慢取，
  `UART2_ReadLine()` 凑不齐一行时不消耗任何数据；
- **发送**：也是 256 字节环形缓冲 + `TXE` 中断。`UART2_SendArray()` 只是把数据塞进
  缓冲就返回，所以 9600 波特下发一行 40 字符**不会卡住主循环 40ms**（否则菜单会顿、
  按键会丢）。要发"整帧"时用 `UART2_TxFree()` 或 `BM16_SendFrame()` 先确认放得下。

### 7.6 上板验证

菜单里加了 **Devices** 子菜单（第一次进入时才初始化三个外设）：

```
Devices
 |- BMI088   -> 子菜单（超过 4 行自动滚动）
 |              Status / ChipID / GyroStat / Reinit
 |              AccX / AccY / AccZ / GyroX / GyroY / GyroZ
 |              GyroRaw / GyroReg / Temp
 |- NRF24    -> OK / --
 \- BT       -> 子菜单：Status / Connect / Disconnect / Send（见 7.4）

Attitude
 |- Status   -> OK / ZEROED / NO IMU / CAL 45% / SEND 20Hz / SENDQ 20Hz / OK CAL / CAL FAIL
 |- Roll / Pitch / Yaw -> 解算结果（度）
 |- Zero     -> 调零：当前姿态记为 0,0,0（消安装倾斜）
 |- ClearZero-> 取消调零，恢复绝对角
 |- Calib    -> 陀螺零偏标定（放平别动，2 秒）
 |- Send     -> 开/关 欧拉角 FireWater 回传（3 通道，见 7.8）
 \- SendQuat -> 开/关 四元数 FireWater 回传（4 通道，见 7.8）
```

这些行用的是 UI 新加的 **数据显示条** `UI_ITEM_DATA`：只读、200ms 自动刷新、
右对齐显示数值 + 单位（`0.183g`、`-18.3dps`、`25.0C`）。
`Reinit` 是 `UI_ITEM_ACTION`：**初始化那次没读通（GYR ERR）时按 OK 重试**，
不用断电重来。`GyroStat` 是健康度压测（见下）。

**ChipID 排障顺序**（`1E/0F` 才是对）：

| Status | ChipID | 结论 / 处理 |
| --- | --- | --- |
| OK | `1E/0F` | 正常 |
| GYR ERR | `1E/FF` | 加速度计通、陀螺仪没通 -> 先确认 `BMI088_SKIP_SOFTRESET` 是 1（7.2 坑 3），再按 `Reinit` |
| ACC CFG | `1E/0F` | ID 都对，卡在加速度计配置回读 -> 查 `Bmi_InitAccel()` 的写入时序 |
| ACC ERR | `FF/FF` | 两颗都没应答：先看是不是有人把软复位打开了（7.2 坑 3），再断电重上电 |

**`GyroStat`（健康度压测）**：连读陀螺 ID 300 次，显示 `读对/FF/00`。

| 显示 | 含义 |
| --- | --- |
| `300/0/0` | 完全正常 |
| `0/300/0` | 陀螺全程不应答（接口在 I2C / 走线断） |
| `288/10/2` | 边缘状态（时序/接触），少于 `300/0/0` 就值得查 |

排查"软复位是不是抽签源"时它就是判据：把 `BMI088_SKIP_SOFTRESET` 在 0/1 之间切，
`GyroStat` 从随机跳变变成稳定 `300/0/0` 就说明找到了。

驱动里还保留了三个 bring-up 用的诊断函数（菜单里已经删掉，需要时临时加一行调用即可）：

| 函数 | 用途 |
| --- | --- |
| `BMI088_Probe(Mode, &acc, &gyro)` | 强制重配 SPI2 后按指定模式读 ID（复验模式问题） |
| `BMI088_BusScan(Out[4])` | 只拉 CSA / 只拉 CSG / 两路一起 的对比 + MISO 上下拉探测 |
| `BMI088_CsHold(IsAccel, Ms)` | 把某一路 CS 常低若干毫秒，配万用表量走线通断 |

> ⚠ `BMI088_Probe()` 每次都 `SPI_I2S_DeInit()` 整个复位 SPI2，
> **别把它挂到 200ms 自动刷新上**，否则总线会被反复重启，数值会偶尔跳一下。

**关于"偶发 ACC ERR / GYR ERR"**：两层机制配合 ——

1. **正常初始化路径不发软复位**（`BMI088_SKIP_SOFTRESET=1`，见 7.2 坑 3），
   这样"复位后接口回 I2C、又赶上不合适的 CS 时机"这个不稳定来源被彻底去掉；
2. **抢救循环 `Bmi_ReviveLoop()`**：只要有一颗没通（比如陀螺锁在 I2C、读回 FF），
   就最多重试 **`BMI088_REVIVE_ROUNDS = 5` 轮**，每轮只做：

   ```
   打 CS 唤醒（两颗）→ 重读 ID → 重配一次 SPI 外设
   ```

   **抢救循环里故意不发软复位** —— 这是踩出来的结论：软复位会把接口推回 I2C，
   连着发多次反而会让芯片一直卡在 I2C（实测"20 轮复位抢救"直接变成持续 `GYR ERR`）。
   `Reinit` 会重跑整个初始化，所以"偶尔没读到按一下 Reinit"仍然是最省事的手段。

> 初始化失败时**换算系数仍然会被设好**（用默认量程），所以数据行显示的是 `--`
> 而不是 `0.000g` —— 那是"没数据"，不是"读到了 0"。

### 7.7 最小测试模式（只跑 BMI088 + OLED）

排障时最怕"一次改十处"。所以留了一个**完全独立的测试入口**
[user/main_test.c](../user/main_test.c)，它：

- **不用硬件 SPI**，改用**软件 bit-bang**（和 103 测试板上那版时序一致）；
- **运行时把 SPI 模式 0/1/2/3 全扫一遍**，不预设模式；
- 不初始化菜单 / 按键 / 蜂鸣器 / NRF24 / 蓝牙，只留 OLED；
- 屏上第一屏列 4 个模式的 ID，之后显示实时数据。

**怎么切**（不用改代码）：Keil → `Options for Target → C/C++ → Define` 加一句

```
APP_USE_IMU_TEST=1
```

`main.c` 开头会把整个菜单程序跳过、直接转到 `imu_test_main()`。改回 `0` 就恢复。

这个测试的价值：如果**软件 SPI 能读到 `1E/0F`、硬件 SPI 读不到**，问题就锁定在
`bsp_spi2` 那一层（模式/时序/外设配置）；如果**两种都读不到**，问题在硬件
（CSG 走线、座子接触、模块）。103 测试工程能读到，就是用它对比出来的结论。

### 7.8 姿态解算（lib/attitude + bsp_attitude）

这次按"算法和传感器彻底分开"重做了一遍：

```
lib/attitude/attitude.c     纯算法：Mahony / Madgwick、低通、零偏标定、四元数->欧拉角
                            只有 <math.h>/<stdint.h>，**不知道 BMI088 存在**
bsp/bsp_attitude.c          适配层：100Hz 读 BMI088、芯片轴->机体轴、上电对齐、
                            标定状态机（不阻塞主循环）
lib/firewater/firewater.c   把姿态拼成一行 FireWater CSV（欧拉角或四元数）
main.c                      AppAttTask()：每 50ms 查一次整帧，USART2 发出去
```

**为什么这么分**：上一版把算法和 BMI088 揉在一个文件里，上板不通过时无法判断
是"陀螺数据不对"还是"融合参数不对"，最后只能整块移除。现在算法可以在 PC 上
用假数据跑回归（[tools/host_test](../../tools/host_test/lib_test.c)，70 项；适配层另有
[bsp_test.c](../../tools/host_test/bsp_test.c) 44 项，用假 BMI088 + 假时钟驱动真实代码），
传感器问题则用 `Devices -> BMI088` 的原始数据单独查，两边互不干扰。

#### 数据流

```
BMI088 (g / dps)
  -> Bsp_Att_Map()         安装方向（BSP_ATT_MOUNT）
  -> Att_Update()          低通 -> 减零偏 -> |a| 检查 -> Mahony/Madgwick -> 四元数
  -> Att_GetEuler()        roll / pitch / yaw（度）      -> Send     (3 通道)
  -> Att_GetQuat()         q0,q1,q2,q3 (w,x,y,z)         -> SendQuat (4 通道)
  -> FW_SendLine()         一行 ASCII CSV
  -> UART2 (PA2)           VOFA+ FireWater
```

- 采样周期 `BSP_ATT_SAMPLE_MS = 10`（100Hz），由 `BSP_Att_Task()` 内部按
  `BSP_Tick_Get()` 限速，主循环调多快都不会超频；dt 用**实测**的毫秒差，
  主循环偶尔卡一下也不会把积分算错（单次最多补 50ms）。
- 上电后**第一帧有效加速度**直接对齐 roll/pitch（`Att_ResetToAccel`），
  不需要"等一秒让它慢慢收敛"。
- 降级：陀螺不通 -> 只用加速度算倾角（yaw 保持 0）；加速度不通 -> 只积分陀螺；
  两个都不通 -> `valid = 0`，菜单显示 `--`，姿态流自动停。

#### 参数（算法默认值在 `lib/attitude/attitude.h`，`BSP_ATT_*` 在 `bsp/bsp_attitude.h`，都能用 Keil Define 覆盖）

| 宏 | 默认 | 作用 |
| --- | --- | --- |
| `BSP_ATT_ALGO_MADGWICK` | 0 | 0 = Mahony（默认），1 = Madgwick |
| `BSP_ATT_MOUNT` | 0 | 安装方向：0 默认 / 1 绕Z+90° / 2 倒装(Z朝下) / 3 立装(X朝上) |
| `ATT_DEFAULT_KP` | 5.0 | Mahony 跟随加速度计的速度(1/s)，越大越灵敏也越抖 |
| `ATT_DEFAULT_KI` | 0.0 | Mahony 积分项，默认关：零偏用显式标定更准 |
| `ATT_DEFAULT_BETA` | 0.10 | Madgwick 增益 |
| `ATT_DEFAULT_ACC_TAU` | 0.02s | 加速度计低通 |
| `ATT_DEFAULT_GYRO_TAU` | 0.004s | 陀螺仪低通 |
| `ATT_DEFAULT_ACC_REJECT` | 0.20 | 加速度模长偏离 1g 超过 20% 就只信陀螺（撞击/加速时） |

> 六轴的固有限制：没有磁力计，**yaw 是陀螺积分的相对角度，会漂**；
> roll/pitch 有重力校正，长期稳定。别拿 yaw 当绝对航向做长时间定位。

#### 调零（把当前姿态当 0,0,0）

菜单 `Attitude -> Zero`：把**当前姿态**记为参考，`Roll / Pitch / Yaw` 立刻变成 0；
`ClearZero` 取消调零，恢复绝对角（roll/pitch 对重力）。

- 实现上只存一个参考四元数 `q_ref`，输出按 `q_rel = conj(q_ref) ⊗ q` 算；
  滤波器内部仍按绝对姿态运行，所以**不影响零偏标定，也不影响下次上电**；
- 典型用途：装车/装机后，把机械安装的倾斜和初始朝向一次消掉，之后菜单和
  FireWater 看到的都是从"调零那一刻"开始的姿态变化；
- 调零参考本身是倾斜的话，相对角是在那个倾斜坐标系里表达的；
  六轴的 **yaw 漂移不会因为调零消失**（调零只换参考，不改变陀螺积分）。

#### 零偏标定

菜单 `Attitude -> Calib`，**把板子放平、别动**，2 秒后 `Status` 显示：

| 显示 | 含义 |
| --- | --- |
| `CAL 45%` | 正在采样本（100Hz × 200 个 = 2 秒） |
| `OK CAL` | 标定可信，零偏已生效 |
| `CAL FAIL` | 标定期间板子在动（三轴极差 > 2dps），**保留原零偏** |

标定是**非阻塞**的：进度、按键、OLED 都正常跑。想重新标定再按一次即可。
标定的原始数据走 `Att_CalFeed()`，标定期间姿态流暂停发送，避免上位机看到半截数据。

#### 回传上位机（FireWater / UART）

两种格式，各自一个菜单开关，每 `APP_ATT_PERIOD_MS`（默认 50ms = 20Hz）发一行：

| 菜单 | 帧格式 | 通道数 |
| --- | --- | --- |
| `Send` | `roll,pitch,yaw\n` 例：`-12.34,5.67,89.01` | 3 |
| `SendQuat` | `q0,q1,q2,q3\n` 即 `w,x,y,z` 例：`0.987,-0.123,0.045,0.012` | 4 |

- VOFA+ 里：串口协议选 **FireWater**，通道数按上表填 **3** 或 **4**，
  波特率与 `APP_BT_BAUD` 一致；
- 四元数默认用 **3 位小数**（0.001 分辨率，帧更短）；调过零之后发的是
  **相对调零姿态**的四元数，调零瞬间是 `1.000,0.000,0.000,0.000`；
- 物理链路就是 USART2（PA2 TX / PA3 RX）：接 BM16 蓝牙模块，或者直接接 USB-TTL
  都行（对面是什么不影响协议）；
- **三条流互斥**：`Devices -> BT -> Send`（IMU 原始 6 通道）、`Attitude -> Send`
  （3 通道）、`Attitude -> SendQuat`（4 通道）同时只能开一个。FireWater 每行
  通道数必须固定，混在一起上位机会把数据错位接到同一组变量上；
- 带宽：3 通道 × 20Hz ≈ 500 B/s；四元数 4 通道 × 20Hz ≈ 550 B/s，
  9600 波特（960 B/s）都够用。想更快把 `APP_BT_BAUD` 和模块一起改到 115200，
  再把 `APP_ATT_PERIOD_MS` 降到 20。

#### 上板验证顺序（别跳步）

1. `Devices -> BMI088`：静止时 `AccZ ≈ ±1.000g`（看安装方向）、`GyroX/Y/Z ≈ 0`；
2. `Attitude -> Roll/Pitch`：把板子倾斜 30°，读数应在 0.5° 内跟住（上电已自动对齐）；
3. 绕竖直轴慢慢转 90°，`Yaw` 变化应 ≈ 90°（相对值，允许几度误差）；
4. 静止按 `Calib`，等 `OK CAL`；再看静止 1 分钟，yaw 漂移应明显变小；
5. 装车/装到机构上后按 `Zero`，确认三个角变成 `0.00`；按 `ClearZero` 能回到
   绝对角（roll/pitch 跟重力）；
6. 打开 `Send`（3 通道）或 `SendQuat`（4 通道），VOFA+ 选 FireWater 和对应通道数，
   看曲线/四元数。

> ⚠ 如果第 3 步"一转就乱、三个轴一起转"，先别怀疑这个库（它在 PC 上已经用
> 纯数据验证过），回到 7.6 / 7.7 检查**陀螺原始数据**：静止时 `GyroRaw` 是否
> 稳定、转动时 `GyroZ` 是否和实际角速度对得上、`GyroStat` 是否 `300/0/0`。
> 上一版就是卡在这里；把"数据不对"和"算法不对"分开，才不会再整块推倒重来。

> 菜单里同时保留了 `Devices -> BMI088` 的原始值和压测项：它们是"数据读得对不对"
> 的判据，和姿态解算完全独立。


## 8. 已知限制 / 下一步

- **代码已通过 Keil ARMCC 编译 + 链接**（`UV4 -b`，0 Error；Warning 全部来自
  `cmsis/stm32f4xx.h` 的宏重定义，与业务代码无关），但**还没上板实测**。
  首次上板请按这个顺序确认：
  1. 上电是否正常（`BSP_Clock_Init` 里的 PLL 起振，看到 LED/串口有动静）；
  2. `OLED_Init()` 返回值（万用表/AX 寄存器看 `oled_state`）；
  3. 按键电平方向和 `KEY_ACTIVE_LOW` 是否一致（按一下看第 4 行计数有没有加）。
- 源码是 **UTF-8** 编码。Keil 里如果中文注释显示乱码，把
  `Edit → Configuration → Encoding` 设成 UTF-8 就行，不影响编译。
- 已上板验证通过：OLED、按键、蜂鸣器、SPI2 + BMI088、NRF24L01。
- **姿态解算**：已随工程编译链接通过；`lib/attitude` 的算法在 PC 上跑过 70 项回归
  （静态/倾斜/纯陀螺积分/坏数据/标定/组帧），但**整机**（真实 BMI088 噪声、安装方向、
  振动）还没上板确认；按 7.8 的"上板验证顺序"走一遍再上台架。
- BMI088 目前走**软件 SPI（bit-bang）**，NRF24L01 走硬件 SPI2，两者分时切换引脚。
- 已上板验证通过：灰度传感器还没接，**电机 TB6612 + 编码器 TIM3/TIM4 已随工程编译
  链接通过（见 §9），但还没上板实测**；I2C3 硬件模式没做（`bsp_pinout.h` 里留好了
  AF 和时钟宏）。


## 9. 电机驱动（TB6612 + 编码器 + 1kHz 闭环）

### 9.1 引脚，以及为什么 PWMB 是 TIM5_CH2

| 功能 | 引脚 | 资源 | 说明 |
| --- | --- | --- | --- |
| A 通道方向 | PB8 / PB9 | GPIO 输出 | IN1/IN2，`1/0` 正转、`0/1` 反转、`0/0` 滑行、`1/1` 刹车 |
| B 通道方向 | PC0 / PC1 | GPIO 输出 | 同上 |
| PWMA / PWMB | PA0 / PA1 | **TIM5_CH1 / TIM5_CH2** | 20kHz，占空比 -1000‰~+1000‰ |
| STBY | PB5 | GPIO 输出 | 高 = 使能，低 = 整片待机 |
| 编码器 A | PB7 / PB6 | TIM4_CH1/CH2 | TI12 四倍频，输入滤波 fDTS/8+N=6 |
| 编码器 B | PA7 / PA6 | TIM3_CH1/CH2 | 同上 |
| 控制节拍 | — | SysTick 更新中断 | 1kHz，只跑电机闭环 |

**PA1 没有用 pinout.ioc 里的 TIM2_CH2**：TIM2 的时基归蜂鸣器（PA15 = TIM2_CH1，
发声时要按 2.8kHz 动态改 PSC/ARR）。同一个定时器的两路共用 ARR，
蜂鸣器一改 ARR，CH2 的占空比和频率就跟着跑 —— 电机上听得到、也看得见抖。
PA1 在 F401 上还能复用成 **TIM5_CH2**，于是两路 PWM 都挂 TIM5（一个固定 20kHz 的
时基、两个通道），蜂鸣器照旧用 TIM2，互不干扰。

> ⚠ 以后若用 CubeMX 重新生成 `pinout.ioc`，记得把 PA1 从 `S_TIM2_CH2`
> 改成 `S_TIM5_CH2`，否则生成出来的初始化代码会把 PA1 抢回 TIM2。

### 9.2 分层：谁负责什么

```
lib/pid/pid.c            纯算法：位置式 / 增量式 PID（不 include 任何 BSP）
        ↑ 误差 + 增益
user/motor_app.c         应用层：模式切换、限幅、前馈、死区、堵转保护（**不碰寄存器**）
        ↑ Motor_SetPwm / Motor_GetCount / Motor_GetSpeed
bsp/bsp_motor.c          硬件层：TIM5 PWM、方向脚、TIM3/TIM4 编码器、1kHz 采样
        ↑ SysTick 1kHz 中断
user/stm32f4xx_it.c      SysTick_Handler -> MotApp_ControlIsr()
```

`motor_app.c` 不碰寄存器的好处在 §9.4 之后：它能在 PC 上用假电机跑回归
（`tools/host_test/pid_test.c`），改增益先看数字再上板。

> ⚠ **1kHz 节拍为什么用 SysTick，而不是单独开一个定时器**
>
> 最早用的是 TIM6，结果上板后 `Loop` 一直是 0、编码器不计数、PWM 也不输出，
> 而且**没有任何报错**。原因：**STM32F401 没有 TIM6/TIM7** —— 它没有 DAC，
> 自然没有这两个"基本定时器"（`pinout.ioc` 里也只有 TIM2/3/4/5）。
> 往一个不存在的外设写寄存器不会报错，中断当然也永远不来。
>
> 现在直接复用 SysTick（1ms，按键/蜂鸣器/所有超时本来就靠它），
> 少一个外设就少一类问题。代价：控制循环跑在最低优先级（SysTick = 15），
> 会被 UART 中断抢占几微秒 —— 对机械闭环完全无所谓。
>
> 教训：给新 MCU 加外设前，先在手册/CubeMX 里确认**这颗芯片到底有没有它**。

### 9.3 菜单：两个实验

`Motor` 页就是两个实验，和需求一一对应：

```
Motor
├── Speed   实验一：M1 / M2 各设一个速度，各自闭环转（增量式 PID）
├── Follow  实验二：位置式 PID 传动系统 —— 手转 M1，M2 跟同样的角度
└── Stop    两路滑行（开环占空比一起清 0）
```

#### 实验一 `Speed`：M1 / M2 各自调速（增量式 PID）

```
M1Set(counts/s) ──► 增量式PID(1kHz) ──► PWM(M1)
M2Set(counts/s) ──► 增量式PID(1kHz) ──► PWM(M2)     ← 两路并行，互不干扰
        ↑ 实际速度（编码器 4 倍频 + 20ms 低通）
```

- 开环（`M1PWM`/`M2PWM` 直接给占空比）转速会随电池电压、负载变；闭环以后
  `M1Set`/`M2Set` 说多少就是多少，加载也不会垮；
- 某一格设 0 就是"按 0 转速闭环"（基本刹住），所以想只转一路，把另一路设 0；
- 增量式的输出是 **Δu**，天然记着上一次的占空比，所以换模式时要 `Run` 一下
  （内部会 `PidInc_Reset()`），否则会接着上次的占空比往下算。

#### 实验二 `Follow`：位置式 PID 的传动系统（M2 跟随 M1）

```
M1 的计数 ──(+)──► 位置式PID(200Hz) ──► 速度指令(counts/s) ──► 增量式PID(1kHz) ──► PWM(M2)
             ↑-                ↑ + Kff × M1转速（前馈）
        M2 的计数
```

- 两个轮胎同一位置贴上标志；`Align` 把"现在"当作对齐点，`Start` 开始跟随，
  之后用手转 M1，M2 跟着转同样的角度（`Err` 就是两者差多少个计数）；
- **为什么要串级**，而不让位置环直接出 PWM：小减速电机的"电压→转速"有摩擦、
  死区、齿隙，位置环直接出 PWM 时想不震就必须把增益压得很低，于是又慢又拖。
  串上速度内环后，被控对象变成"速度指令→实际速度"这个近似积分环节，
  位置环增益可以放心开大：**精度（积分消静差）、响应（增益大）、
  震荡（内环自带阻尼）** 三件事同时满足；
- **内环必须比外环快**：内环 1kHz、外环 200Hz（`MOT_APP_OUTER_DIV = 5`）。
  调反了会明显抖，这是串级 PID 的硬规矩；
- **前馈 `FF`**：M1 正以 v1 转的时候，M2 光靠"位置误差"永远差一拍；
  把 `Kff × v1` 直接加到速度指令上，跟随"正在转"的 M1 几乎没有滞后
  （PC 回归里 FF=1 的 RMS 误差比 FF=0 小 20%）；
- **`Mirror`**：两个电机机械上镜像安装、但希望两个标志**视觉上同向**转时设 1
  （目标 = −M1 计数）；差速车那种"同向前进"保持 0；
- **死区**：误差进到 ±1 计数就认为到位，输出 0 并清位置环积分，避免在目标附近
  一格一格地爬；
- **斜率限幅**：PWM 每毫秒最多变 4%（`MOT_APP_SLEW_PER_MS`），启动电流小。

### 9.4 菜单怎么用

**`Motor -> Speed`（实验一）**

| 菜单 | 说明 |
| --- | --- |
| `Status` | `OFF` / `RUN` / `STALL` / `LOST`（后两个是保护动作，按 `Stop` 清） |
| `M1Set` / `M2Set` | 目标速度(counts/s)。1560 计数 ≈ 一圈，1200 ≈ 46 转/分 |
| `Run` | 两路各自闭环转；`Stop` 停 |
| `M1PWM` / `M2PWM` | **开环占空比**，只用来验证"正占空比 -> 计数变大"的方向。改完自动切手动模式 |
| `M1Spd` / `M2Spd` | 实测速度(counts/s) |
| `M1Out` / `M2Out` | 实际占空比(%)。稳速时约 30~70%，顶到 100% 说明带不动或方向反了 |
| `SpdKp/SpdKi/SpdKd` | 速度环增益（增量式）。默认 0.70 / 0.020 / 0.00 |
| `SpdFltr` | 测速低通(ms)，默认 20。**抖就调大**（30/40），反应慢就调小 |
| `Zero` | 编码器清零（想验证"手转一圈 = 1560"用它） |
| `Loop` | 1kHz 控制中断跑了多少秒 —— **不涨说明中断没跑，别怀疑电机** |
| `M1Raw` / `M2Raw` | 编码器定时器原值：手转时乱跳才对；一点都不动就是没脉冲 |

**`Motor -> Follow`（实验二）**

| 菜单 | 说明 |
| --- | --- |
| `Status` | `OFF` / `FOLLOW` / `STALL` / `LOST` |
| `Start` | 开始跟随（会自动对齐，不会一按就冲）；`Stop` 停 |
| `Align` | 以"现在"为基准重新对齐（两个标志转到同一位置后按一下） |
| `Mirror` | 0 = 同向计数，1 = 镜像（目标 = −M1 计数）。改完自动重新对齐 |
| `Err` | 位置误差(计数)，**跟随好不好一眼看这个**：转动时 < 10，停手后 ≤ ±2 |
| `Tgt` / `M1Cnt` / `M2Cnt` | M2 目标位置 / M1 实际 / M2 实际 |
| `M1Spd` / `M2Spd` | 两路实测速度 |
| `Out` | M2 实际占空比(%)，一直顶 100 说明堵了或增益不够 |
| `PosKp/PosKi/PosKd` | 位置环增益（位置式）。默认 25 / 0.80 / 0.0 |
| `FF` | 速度前馈，默认 1.0 |
| `Zero` | 编码器清零（目标和偏移一起归零） |

**上手顺序（两个实验都要先做第 1 步）**

1. `Speed` -> `M1PWM = 20` / `M2PWM = 20`：两个轮子都转，`M1Cnt`、`M2Cnt`
   都**变大**（反了就去 `bsp_motor.h` 改 `MOT_ENC_A_SIGN` / `MOT_ENC_B_SIGN`）；
2. `M1PWM`/`M2PWM` 回 0 -> `Run`：`M1Spd`、`M2Spd` 都稳在设定值（±5%）。
   抖就减 `SpdKp`，稳态差得多就加 `SpdKi`（每次 0.005）；
3. 两个轮子标志转到同一位置 -> `Motor -> Follow` -> `Align` -> `Start`；
4. 手慢慢转 M1（一圈 3~4 秒）：`Err` 转动时 < 10、停手 ≤ ±2 就算成功。
   滞后 -> 加 `PosKp`；到位置来回摆 -> 减 `PosKp`；停手差几格回不去 -> 加 `PosKi`。

> ⚠ 两个保护：输出 > 30% 却 100ms 不动 -> `STALL`；跟随误差 > ±300 计数
> 连续 200ms -> `LOST`（几乎都是方向接反）。都只是停机，不会飞车。

### 9.5 参数表

| 宏/变量 | 默认 | 作用 |
| --- | --- | --- |
| `BSP_MOTOR_PWM_HZ` | 20000 | PWM 频率（TB6612 支持到 100kHz） |
| `MOT_ENC_PPR` | 13 | 电机轴每转 A 相脉冲数（只影响"计数↔角度"换算） |
| `MOT_ENC_GEAR` | 30 | 减速比 |
| `MOT_ENC_A_SIGN` / `MOT_ENC_B_SIGN` | +1 | 编码器方向，正反馈时改 -1 |
| `MOT_SPEED_TAU_MS` | 20 | 速度估计低通。**别小于 15ms**：1ms 采样量化 ±1 计数，滤不够会让增量式的 P 项在斜率限幅上被不对称削掉，稳态偏 1~2% |
| `MOT_APP_OUTER_DIV` | 5 | 位置环分频 = 200Hz（内环 1kHz 必须更快） |
| `MOT_APP_VEL_MAX` | 3000 | 速度指令限幅(counts/s)，限制大误差时的"地板油" |
| `MOT_APP_DEADBAND` | 2 | 位置死区(计数 ≈ 0.46°)：到位后**连内环一起清零** |
| `MOT_APP_VMIN` | 60 | 最小有效速度(counts/s)：速度指令低于它就不动，避免低速测不准导致的乱抖 |
| `MOT_APP_SLEW_PER_MS` | 40 | PWM 斜率限制(‰/ms)，启动电流与抖动 |
| `MOT_APP_POS_INT_MAX` | 800 | 位置环积分项(Σe)限幅 |
| `MOT_APP_STALL_PWM/MS` | 300 / 100 | 堵转判据：输出 > 30% 且 100ms 不动，连续 2 个窗口 -> 停机（`STALL`） |
| `MOT_APP_ERR_MAX/MS` | 300 / 200 | 跑飞判据：跟随误差 > ±300 计数（≈69°）连续 200ms -> 停机（`LOST`，多半是方向接反） |
| `MOT_APP_DIR_PWM/MS/VEL` | 300 / 200 / 200 | 方向判据：速度环输出 > 30% 却在持续倒转 200ms -> 停机（`LOST`，接反） |
| `MotApp_CfgSpKp/Ki` | 0.70 / 0.020 | 速度环（菜单可改，改完下一拍生效） |
| `MotApp_CfgPoKp/Ki` | 25 / 0.80 | 位置环 |
| `MotApp_CfgFF` | 1.00 | 速度前馈 |
| `MotApp_CfgMirror` | 0 | 跟随取反：0 同向计数 / 1 镜像（M2 目标 = -M1 计数） |

> 增益没有"放之四海而皆准"的值：电机转速常数、减速比、轮子惯量一变就得重调。
> 上面这套是在 PC 的假电机模型上调出来的起点（Kp 从 5 扫到 40 都稳），
> 实机按 §9.4 的 4 步微调即可。

### 9.6 常见问题

| 现象 | 原因 / 处理 |
| --- | --- |
| M1 给正占空比却反转 | AIN1/AIN2 接反了，交换 PB8/PB9；或者不改硬件，把 `MOT_ENC_A_SIGN` 改成 -1 并把 `M1Set` 给负值（不推荐，容易把自己绕晕） |
| 电机不转、`M1Cnt` 一直是 0 | STBY(PB5) 没拉高 / VM 没电 / 编码器没接 |
| 电机转、`M1Cnt` 不变 | 编码器 A/B 接反到"同相"了，或者编码器没供电 |
| `Status` = `STALL` | 堵转保护（占空比 > 30% 而 100ms 没动）已经切了输出。查机械卡死/编码器，然后按 `Stop` 清标志 |
| **手转 M1，`M1Cnt` 一直是 0** | 先看 `Loop`：不涨 = 1kHz 中断没跑（问题在定时器/中断，不是电机）；涨了再看 `M1Raw`：<br>· `M1Raw` 在变、`M1Cnt` 不变 -> 累计/中断里读计数器的问题；<br>· `M1Raw` 也不变 -> **没有脉冲**：编码器 VCC/GND、A/B 线、插头方向；<br>· 转 M1 时变的是 `M2Raw` -> **两个电机的编码器插头插反了** |
| 编码器接 5V 时 `PA6/PA7` 有 5V 电平 | F401 的 PA6/PA7 **不是 5V 容忍脚**（PB6/PB7 才是）。编码器尽量用 3.3V 供电，或串 1kΩ + 3.3V 钳位 |
| 跟随一开就冲 | 没按 `Start` 之前的（两轮标志）位置变了；按 `Align` 重新对齐，或直接重按 `Start`（它自己会对齐） |
| 电机吱吱叫 / 高频抖（`M2Spd` 也在跳） | 速度环把测速噪声放大成了占空比抖动。依次试：<br>1) `SpdFltr` 20 -> 30/40（最有效，代价是略慢）<br>2) `SpdKp` 0.70 -> 0.30<br>3) `SpdKd` 保持 0<br>4) 还抖就查编码器：手转一圈 `M2Cnt` 是否 ≈1560（≈780 = 丢了一路脉冲，测速会非常不稳） |
| 跟随像"两段式"（走走停停） | 静摩擦/齿隙：加 `PosKi`；机械上检查齿轮间隙 |
| **只有 Follow 抖，Speed 不抖** | 两个原因，代码里都已处理：<br>① 增量式速度环会**保持上一次的占空比**，位置环到位后只把指令给 0 不够，残压会一直推轮子 -> 现在到位/指令太小时会把内环一起清零并松掉电机（`s_hold`）；<br>② 速度指令 < `MOT_APP_VMIN`（60 counts/s）时测速分辨率不够（1ms 只有零点几个计数），内环必然乱跳 -> 现在低于它就不动，位置环攒够误差再走。<br>还抖：`MOT_APP_DEADBAND` 2 -> 3，或 `PosKp` 25 -> 15。 |
| 一进 `Follow`、一动 M1 就**疯转** | **M2 的「命令方向」和「计数方向」反了**（电机线、或编码器 A/B 任一处接反）-> 位置环变正反馈。<br>现在会连续 200ms 误差超 ±300 计数就停机并显示 `LOST`，不会飞车。<br>修法：`Stop` -> `M2PWM` 给 20 -> 看 `M2Cnt`：**变大**就对了；**变小**就把 `MOT_ENC_B_SIGN` 改成 `-1`（或把 M2 的 A/B 线对调 / 两根电机线对调），重新编译。<br>改完在 `Motor -> Speed` 里 `Run` 一下，确认 `M2Spd` 能稳在设定速度，最后才开 `Follow`。<br>`M1PWM` 那一路同样要确认（`M1Cnt` 应变大）。 |
| **插上 M2（或某个模块）后菜单自己一直往上滚** | UP 键在 **PA5**，M2 的编码器在 **PA6/PA7**（紧挨着）。三个原因：<br>① 插头插反/错位，GND 落到了 PA5 上（最常见）；<br>② 编码器用 5V 供电，PA6/PA7 被钳位，**相邻的 PA5 跟着受干扰**（F401 的 PA6/PA7 不是 5V 容忍脚）；<br>③ PCB 上 M2 的某根信号线实际接到了 PA5（和 pinout.txt 不一致）。<br>查法：`Display -> Keys` 那一行不碰键时应该是 `0000`；插上 M2 后 UP 位变 1 就是 PA5 被拉低了。`Display -> Key#` 是四个键的累计次数，手不碰时**应该完全不动**。<br>再用万用表：断电量 M2 插座各脚对 PA5 应断路；上电插着 M2 量 PA5 对地应 ≈3.3V（内部上拉）。
| 同一个 PWM 下两个轮子**视觉上反向转** | 镜像安装（差速车）本来就这样，**不用改**。控制器只认计数方向：<br>· 想让两个轮子"同向前进/同向计数" -> `Mirror = 0`（默认）<br>· 想让两个标志"视觉上同向转"（皮带/齿轮那种传动）-> `Mirror = 1` |

### 9.7 上板验证顺序

1. 只上电不使能：`Motor -> Speed`，`M1PWM = M2PWM = 0`，两个计数都不应该跳
   （跳 = 编码器受干扰/悬空，检查地线和 A/B 上拉）；
2. `M1PWM = 20`：M1 慢转，`M1Cnt` 单调变化；`-20` 时方向相反。
   再做一遍 `M2PWM = 20` -> `M2Cnt` 单调变化
   （**这一路不验证，Follow 一定飞车**）；
3. 两个 PWM 回 0，`M1Set = M2Set = 1200` -> `Run`：
   `M1Spd`/`M2Spd` 都应收敛到 1200 ± 60，`M1Out`/`M2Out` 在 30~70%；
   用手指轻按住轮子，对应 `Out` 应该自动加大（这就是闭环的意义）；
4. `Stop` -> `Motor -> Follow` -> 两个轮子标志转到同一位置 -> `Align` -> `Start`：
   手转 M1 一圈（约 2~4 秒），M2 跟住，`Err` < 10；
5. 松手：两个轮子都停住，`Err` ≤ ±2；
6. 拔掉 M1 编码器再 `Run`：200ms 内 `Status` 变 `STALL`、两路输出归零
   （保护功能自检）。

### 9.8 读数对照表（"正常大概是多少"）

先记三个换算：

```
1560 计数 = 1 圈 = 360°          1 计数 = 0.23°        4.33 计数 = 1°
转速(counts/s) ÷ 26  = 转/分      1200 counts/s = 0.77 转/秒 = 46 转/分
```

**实验一 `Speed`（`M1Set = M2Set = 1200`）**

| 菜单项 | `OFF`（静止） | `RUN` |
| --- | --- | --- |
| `Status` | `OFF` | `RUN`（保护动作时是 `STALL`/`LOST`） |
| `M1Set`/`M2Set` | 你设的值 | 1200 |
| `M1PWM`/`M2PWM` | 你设的值（0 = 不动） | 不生效，值保留 |
| `M1Spd`/`M2Spd` | 0（偶尔抖 ±50 是量化噪声） | **1200 ± 60** |
| `M1Out`/`M2Out` | 0%（开环时 = 你设的 PWM） | 30~70%（1200 counts/s 时约 45%） |
| `M1Cnt`/`M2Cnt` | 手转一圈 = **±1560** | 每秒 +1200 |
| `Loop` | 开机以来的秒数，+1/s | 同左 |
| `M1Raw`/`M2Raw` | 手转时乱跳（0~65535 循环） | 每 200ms 刷新一次约 +240 |

**实验二 `Follow`（手转 M1 一圈/2 秒）**

| 菜单项 | 静止 | 跟随中 | 停手后 |
| --- | --- | --- | --- |
| `Status` | `FOLLOW` | `FOLLOW` | `FOLLOW`（`LOST` = 方向反了） |
| `Err` | 0 | < 10 | ≤ ±2 |
| `M2Cnt` | = `M1Cnt` + 偏移 | 与 `M1Cnt` 差 < 10 | ≤ ±2 |
| `M1Spd` | 0 | 你转多快就是多少（慢转 100~300） | 0 |
| `M2Spd` | 0 | 与 `M1Spd` 差 < 100 | 0 |
| `Out`（M2 占空比） | 0% ±2 | ±10~60% | 0% ±2 |
| `Tgt` | = M2 当前计数 | 跟着 `M1Cnt` 走 | 停住 |
| `PosKp/PosKi/PosKd` | 25.0 / 0.80 / 0.0 | 同左 | 同左 |
| `FF` | 1.00 | 同左 | 同左 |

几个"一看就知道对不对"的数：

- **`Loop` 不涨** -> 1kHz 中断没跑，下面所有数都没意义；
- **手转一整圈 `M1Cnt` 不是 1560** ->
  约 780 = A/B 只进来一路（一根线断/没接）；
  约 52 = 编码器其实装在输出轴上，或减速比填错（改 `MOT_ENC_GEAR`）；
  乱跳几千 = 干扰，检查地线和上拉；
- **`M1Out` 有 30~70% 而 `M1Cnt` 不动** -> 电机/驱动器那边的问题（VM、STBY、A 通道线）；
- **`Err` 一直是 0 但 `M2Cnt` 不跟** -> 不在 `FOLLOW` 模式，或 `Align`/`Start` 没按；
- **`Out` 顶在 ±100% 不动** -> 堵转或增益太小，看 `Status` 是不是 `STALL`。
