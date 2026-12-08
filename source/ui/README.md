# source/ui —— 菜单 UI

128×64 OLED 上的 4 行菜单系统，带滚动条、反白选中、编辑闪烁、
**UP/DOWN 高亮条滑动动画**。
只依赖 `bsp_oled`（画图）、`bsp_key`（按键）、`bsp_clock`（节拍）。

---

## 0. 刷新率与动画

软件 I2C 420kHz（`OLED_I2C_HALF_US = 1`）下的实测/理论值：

| 刷新范围 | 字节数 | 耗时 | 等效帧率 |
| --- | --- | --- | --- |
| 整屏 8 页 | ~1080 | **≈ 23 ms** | 43 fps |
| 1 行文本（2 页） | ~270 | **≈ 5.8 ms** | 170 fps |
| 动画 1 帧（重画 1~2 行） | ~270~540 | **≈ 6~12 ms** | 85~170 fps |

> 半周期改成 2µs（≈250kHz）时，三项分别变成 39ms / 9.7ms / 10~20ms。
> `OLED_I2C_HALF_US = 1` 已经贴着 SSD1306 的 400kHz 规格上限，排线长或有干扰时
> 若出现花屏，改回 2 即可（或运行中 `OLED_SetI2CDelay(2)`）。

所以整屏重画是"能用"，**动画只重画受影响的 1~2 行**，一次按键移动只要 **≈23ms**。

### 进/退菜单：左右滑动

进入下一级、退回上一级时，整屏横向滑一下：

| 动作 | 效果 |
| --- | --- |
| OK 进入子菜单 | 新菜单**从右边滑进来** |
| BACK 退回上一级 | 上一级菜单**从左边滑进来** |

同样是 ease-out，`UI_SLIDE_DIST = 64` 像素、`UI_SLIDE_FRAMES = 4` 帧，
剩余位移量是 **64 → 36 → 16 → 4 → 0**。仿真量到的右边缘位置（x=80..127）：

```
静止:      ###############################################.
帧1(off36) ###########.....................................   ← 右边缘缩到 x=90
帧2(off16) ###############################.................   ← x=110
帧3(off 4) ###########################################.....   ← x=122
帧4(off 0) ###############################################.   ← 归位
```

实现上**不重新打点，而是把显存整体搬列**：

```c
void OLED_ShiftX(int16_t Pixels);   /* >0 右移，<0 左移 */
```

> SSD1306 页格式里"一个字节 = 一列的 8 个纵向像素"，所以水平平移就是
> **整列搬移**（`dst[col] = src[col - N]`）——纯内存操作、几十微秒，不产生 I2C 流量。
> 一帧的开销就是一次整屏刷新（≈23ms）。

滑动期间不处理按键（事件留在按键队列里，滑完立刻响应），避免连按把动画打乱。

### 高亮条滑动动画（ease-out：先快后慢）

按 UP/DOWN 时，选中框不再瞬移，而是**在行与行之间滑过去**，并且按
**ease-out 曲线**运动——起步快、接近目标时慢下来：

```
pos = From + (To - From) * (1 - (1-t)^2)      t = 帧号 / 总帧数
```

16px 一行、`UI_ANIM_FRAMES = 4` 帧，实际位移和步长是：

| 帧 | 位置 | 步长 |
| --- | --- | --- |
| 0 | 0 | — |
| 1 | 7 | **7** |
| 2 | 12 | **5** |
| 3 | 15 | **3** |
| 4 | 16 | **1** |

往上移动完全对称：`16 → 9 → 4 → 1 → 0`。

- 4 帧 × 每帧 6~12ms ≈ **25~50ms** 走完一格；
- `UI_ANIM_FRAMES` 可以调：6 帧更细腻（步长 5,4,3,2,1,1），2 帧就是"跳"；
- 只在"窗口没滚动"时做动画（纯选中移动）；列表真的滚动了就整屏重画（≈23ms）；
- 长按连发时动画从当前位置接着走，看起来是连续滑动。

### 实现原理：XOR 绘制

如果按"整行填白 + 反相画字"来做，跨两行的中间帧就没法处理（一行被切成
两半，上半正常、下半反白）。所以改成：

1. 每行背景填黑；
2. **高亮条是一个可以放在任意 y 的白色矩形**（`OLED_FillRect`）；
3. 文字用 `OLED_GLYPH_XOR` 方式画 —— 黑底出白字、白条上出黑字。

于是同一份字符自动适配"下面是什么背景"，中间帧天然正确，不需要特殊分支。

---

## 1. 屏幕布局

```
+--------------------------------+--+
| Status                    OFF  |##|  <- 第 1 行（选中 = 高亮条反白）
+--------------------------------+  |
| M1Run                      >   |# |  <- 第 2 行
+--------------------------------+  |
| Follow                     >   |# |  <- 第 3 行
+--------------------------------+  |
| Stop                       >   |  |  <- 第 4 行
+--------------------------------+--+
                                  ^
                      最右 1 列像素 = 滚动条
```

> 上面是本工程 `Motor` 页（条数比 4 行多，右侧滚动条会显示）的一屏。

- 文字最多 15 列（120 px），第 16 列（x=127）整列让给滚动条；
- 标题左对齐、值右对齐（值太长时从左边截断）；
- 菜单条右侧显示 `>`，执行条不显示值；
- **编辑条不显示类型**：有小数点就是 float，没有就是 int。

## 2. 操作

| 模式 | UP | DOWN | OK | BACK |
| --- | --- | --- | --- | --- |
| 浏览 | 上一条（到顶循环到最后一条） | 下一条（到底循环回第一条） | 菜单条→进入子菜单；执行条→执行；编辑条→开始编辑 | 返回上一级菜单（根菜单无动作） |
| 编辑 | 数值 + Step | 数值 - Step | **确认保存**并退出 | **放弃修改**并退出 |

- 编辑时超范围会夹在 `Min` / `Max` 上，不会回绕；
- 编辑时显示的是**临时值**，没按 OK 之前变量不会变；
- 选中行整行反白；进入编辑后该行按 `UI_BLINK_MS`（默认 400ms）**反白/正常交替**；
- 长按产生的 `KEY_EVENT_REPEAT` 也算一次操作，所以长按可以快速滚动/快速改数值。

### 过渡锁 `UI_LOCKOUT_MS`

进/出菜单、进出编辑的那一瞬间（默认 200ms 内），**紧跟的 OK / BACK 会被忽略**，
`UP/DOWN` 不受影响。

这是为了吃掉"同一次按键产生两个事件"的情况。最典型的是 **OK 和 BACK 两个按键脚在
硬件上短在一起**（PC4/PC5 是相邻脚，焊锡容易搭桥）：按一次 OK 会同时产生 `OK` 和
`BACK` 两个事件，没有锁的话表现就是**"菜单一进去马上就退出来"**。

> 如果屏上出现这个现象，除了靠这层锁，还应该用万用表量一下 **PC4 ↔ PC5**：
> 正常是 MΩ 级开路，连锡就只有几 Ω，得焊开——和之前 PA14/PA15 那个桥接是一类问题。

## 3. 三种条目

| 类型 | 含义 | 需要填的字段 |
| --- | --- | --- |
| `UI_ITEM_MENU` | 选项条，进入子菜单 | `SubItems` + `SubCount` |
| `UI_ITEM_ACTION` | 执行条，执行动作，**执行完立刻重画菜单** | `Action` |
| `UI_ITEM_SCREEN` | 全屏画面条，执行后**保留动作画的画面**，任意键才回菜单 | `Action` |
| `UI_ITEM_INT` | 编辑条，整数 | `IntValue` / `IntMin` / `IntMax` / `IntStep` |
| `UI_ITEM_FLOAT` | 编辑条，浮点 | `FloatValue` / `FloatMin` / `FloatMax` / `FloatStep` / `Precision` |
| `UI_ITEM_DATA` | **数据显示条**，只读、定时刷新 | `FloatValue`+`Precision`+`Suffix`，或 `DataText` |

- `Precision` = 小数位数（0~4），显示成 `%.Precisionf`；
- `FloatStep` 填 0 时自动取 `10^-Precision`（精度 2 → 步进 0.01）；
- `Changed` 可选：按 OK 确认后回调，用来立刻把值写进硬件（比如对比度）。

### 数据显示条 `UI_ITEM_DATA`

只显示、不能编辑，按 `UI_DATA_REFRESH_MS`（默认 200ms）自动刷新。
按 OK 没反应，UP/DOWN 照样能停在它上面。

三种取值方式，任选其一：

```c
/* 1. 指向一个 float：自动按 Precision 格式化并追加单位 */
{ .Name = "AccX", .Type = UI_ITEM_DATA,
  .FloatValue = &s_imu.acc_x, .Precision = 3, .Suffix = "g",
  .Refresh = AppImuRefresh },          /* 显示前先读一次传感器 */

/* 2. 整数 */
{ .Name = "Count", .Type = UI_ITEM_DATA, .IntValue = &g_count },

/* 3. 完全自定义文字（状态、十六进制 ID 之类） */
{ .Name = "Status", .Type = UI_ITEM_DATA,
  .Refresh = AppImuRefresh, .DataText = AppImuStatusText },   /* 输出 "OK" / "ACC ERR" */
```

- `Refresh` 在**每次格式化之前**调用，用来读传感器 / 查模块状态；
- 同一屏有多个数据项时 `Refresh` 会被调多次，建议在里面加"同一毫秒只读一次"的缓存：

  ```c
  static void AppImuRefresh(void)
  {
      uint32_t now = BSP_Tick_Get();
      if (now != s_imu_tick) { s_imu_tick = now; BMI088_ReadScaled(&s_imu); }
  }
  ```
- **刷新只重画含数据项的行并局部刷新**，不含数据项的菜单完全不受影响；
- 一屏全是数据项时（比如 BMI088 页），一次刷新就是整屏 ≈23ms，每 200ms 一次 ≈11% 的
  I2C 带宽；觉得占得多就把 `UI_DATA_REFRESH_MS` 调大到 300~500。

### 动作里画了自己的画面，必须用 `UI_ITEM_SCREEN`

`UI_ITEM_ACTION` 执行完会立刻 `UI_Draw()` 重画菜单——如果动作自己画了满屏
（自检图、波形、图表…），画完当场就被菜单盖掉，现象就是**"一进去马上就退出来"**。

这种条目要用 `UI_ITEM_SCREEN`：执行后 UI 不重画，进入"全屏画面"状态，
**下一次按键只用来退出画面**（不会再当成菜单操作），然后才回到菜单：

```c
static void AppTestPattern(void) { OLED_TestPattern(); OLED_Refresh(); }

/* 用 SCREEN 而不是 ACTION */
{ .Name = "TestPattern", .Type = UI_ITEM_SCREEN, .Action = AppTestPattern },
```

仿真验证的时序：

```
1) 进 Display 后          depth=1
2) 执行 TestPattern 后    depth=1  called=1   ← 画面保留
3) 按任意键后             depth=1              ← 这次按键只退出画面
4) 再按 BACK              depth=0              ← 恢复正常导航
```


## 4. 定义一棵菜单

子菜单先定义，父菜单才能引用（都是 `static const`，常驻 Flash，不占 RAM）：

```c
/* 电机页（真实定义见 user/main.c，这里只留几条说明写法） */
static const UiItem_t menu_motor[] =
{
    /* 执行条：按 OK 就跑动作，菜单不显示值 */
    { .Name = "M1Run", .Type = UI_ITEM_ACTION, .Action = AppMotorRun1 },

    /* 编辑条 int：有符号、步进 5、超范围夹紧 */
    { .Name = "M1Vel", .Type = UI_ITEM_INT, .IntValue = &MotApp_CfgM1Vel,
      .IntMin = -6000, .IntMax = 6000, .IntStep = 100 },

    /* 编辑条 float：显示 2 位小数，步进 0.01 */
    { .Name = "SpdKp", .Type = UI_ITEM_FLOAT, .FloatValue = &MotApp_CfgSpKp,
      .FloatMin = 0.0f, .FloatMax = 2.0f, .FloatStep = 0.01f, .Precision = 2 },

    /* 数据条：Refresh 先取最新值，DataText 优先自定义文字，ValidFlag 为 0 显示 "--" */
    { .Name = "Status", .Type = UI_ITEM_DATA,
      .Refresh = AppMotorRefresh, .DataText = AppMotorStatusText },
    { .Name = "M1Cnt", .Type = UI_ITEM_DATA, .IntValue = &s_m1_cnt,
      .Refresh = AppMotorRefresh },
};

static const UiItem_t menu_root[] =
{
    { .Name = "Motor", .Type = UI_ITEM_MENU, .SubItems = menu_motor,
      .SubCount = COUNT_OF(menu_motor) },
    /* ... */
};
```

> ⚠ 数据条每 `UI_DATA_REFRESH_MS`（200ms）才刷一次，**不要把实时性要求高的东西
> 塞进菜单回调**。电机闭环就因此跑在 TIM6 的 1kHz 中断里，菜单只负责显示。

启动和在主循环里接管：

```c
UI_Init(menu_root, COUNT_OF(menu_root));

while (1) {
    Key_Scan();
    Buzzer_Task();
    UI_Task();          /* 取按键事件 + 处理编辑闪烁 */
}
```

## 5. 配置项（`ui_menu.h`）

| 宏 | 默认 | 说明 |
| --- | --- | --- |
| `UI_ROW_NUM` | 4 | 可见行数（4×16 = 64 正好整屏） |
| `UI_COL_NUM` | 15 | 文字用到的最后一列 |
| `UI_SCROLLBAR_X` | 127 | 滚动条像素列 |
| `UI_BLINK_MS` | 400 | 编辑闪烁周期 |
| `UI_STACK_DEPTH` | 6 | 菜单层数上限 |
| `UI_ANIM_FRAMES` | 4 | 竖向高亮条动画帧数（ease-out） |
| `UI_SLIDE_DIST` | 64 | 进/退菜单横向滑动距离(像素) |
| `UI_SLIDE_FRAMES` | 4 | 横向滑动帧数 |
| `UI_DATA_REFRESH_MS` | 200 | 数据显示条刷新周期(ms) |

## 6. 实现要点

- **滚动**：`s_stack_top[]` 记录每层菜单的起始项，选中项离开可见窗口时自动跟随；条目
  不超过 4 条时不画滚动条；
- **滚动条几何**：拇指长度 `h = 4*64/总数`（最短 3 px），位置
  `y = (64-h) * top / (总数-4)`；
- **反白**：`OLED_FillRect()` 把整行填白，再用 `OLED_ShowCharEx(..., Invert=1)`
  把字符反相画上去（驱动层新增的两个接口）；
- **每层独立记忆**：返回上一级时，光标位置和滚动位置都还在原处；
- **整屏刷新**：一次 `UI_Draw()` 是 8 页 ≈ 38ms（250kHz 软件 I2C），按键和闪烁都走它，
  反应够用；要更快就把 `OLED_I2C_HALF_US` 调小。
