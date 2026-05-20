# STM32-UWB-standard 从 0 到源码级完全学习手册（超详细 Markdown 最终版 v3）

> **只输出 Markdown 版本。**  
> 项目范围：`UWB_CAR-main/STM32-UWB-standard`  
> 目标：让你从 0 开始，真正读懂这个 UWB 定位固件，而不是只知道“怎么用”。  
> 写法：每个核心问题都按“这是什么 → 为什么要用 → 怎么用 → 源码怎么实现 → 实现了什么 → 容易错在哪里 → 如何调试”的顺序讲。  
> 本版原则：**宁可写长，不要省略。宁可啰嗦，也不能让初学者跳台阶。**

---

## 你这次反馈指出的问题，我在本版如何处理

你指出上一版的问题非常准确：上一版把很多内容压成了概要，例如卡尔曼滤波只讲了“用来平滑距离”，却没有讲清楚“卡尔曼滤波是什么、为什么用、公式是什么意思、代码里每个变量是什么、当前项目为什么滤波没有生效、应该怎么改”。这对从 0 学项目的人是不够的。

因此本版做了四件事：

1. **保留并修订原 Q&A 的详细讲解风格**：原文档里 Q1~Q4 的答案很细，一个问题拆十几个点，这是适合学习的。本版不再把它压缩掉，而是在它基础上修正错误并继续扩展。
2. **先修错误，再补新内容**：明确修正“一轮延迟”“卡尔曼计数器未递增”“`valid >= 0x07` 判断不严谨”“CAN 注释不准”等问题。
3. **补齐 STM32-UWB-standard 的学习入口**：增加启动流程、目录职责、GPIO、SPI、Decawave 驱动移植层、中断链路、CAN 通信、调试路线、阅读任务。
4. **强化从 0 学习所需的背景知识**：比如什么是 SPI、什么是 CAN、什么是中断回调、什么是状态机、什么是 TWR、什么是 ToF、什么是卡尔曼滤波、什么是三边定位。

---

## 全文建议阅读顺序

不要从 `instance_tag.c` 第一行开始硬啃。这个项目像一台机器，必须先看“电源开关”和“传动路线”，再看里面每个齿轮。

```text
第 0 步：先看本文“总地图”：知道这个项目到底在做什么
第 1 步：看 USER/main.c：知道程序从哪里开始跑
第 2 步：看 HARDWARE/gpio.c / spi.c / can.c：知道 STM32 的外设怎么配置
第 3 步：看 DRIVERS/platform/deca_spi.c / port.c：知道 Decawave 驱动怎么接到 STM32
第 4 步：看 DRIVERS/application/dw_main.c：知道 UWB 主循环怎么组织
第 5 步：看 instance.h：知道消息格式、状态、宏定义
第 6 步：看 instance_tag.c：知道 Tag 如何发 Poll、收 Response、发 Final
第 7 步：看 instance_anch.c：知道 Anchor 如何收 Poll、发 Response、收 Final、算 ToF
第 8 步：看 instance_common.c：知道事件队列和 ToF→距离
第 9 步：看 trilateration.c：知道距离怎么变成坐标
第 10 步：看 kalman.c：知道滤波是什么，以及当前代码为什么没真正用上滤波输出
第 11 步：看 CAN：知道 UWB 板如何把结果发给 F103 小车主控
```

---

## 总地图：这个工程到底是什么

`STM32-UWB-standard` 可以理解为一个“UWB 定位黑盒”：

```text
输入：DW1000 通过无线 UWB 脉冲收到的收发时间戳
处理：STM32F407 运行 TWR 状态机、距离计算、三边定位、滤波、打包
输出：通过 CAN 发送给 F103 小车主控
```

更形象一点：

```text
DW1000      像一只非常精准的耳朵和嘴巴，负责发/收 UWB 脉冲，并给每次收发打时间戳
STM32F407   像大脑，负责安排什么时候发、什么时候收、怎么算距离、怎么算坐标
CAN         像车内对讲机，把“我在哪里”告诉小车主控板
F103 主控    像驾驶员，拿到坐标后再决定小车怎么走
```

完整数据链路：

```text
STM32F407 上电
  ↓
main.c 初始化系统时钟、GPIO、SPI、CAN、IWDG、OLED
  ↓
dw_main.c 读取拨码开关
  ↓
决定自己是 Tag 还是 Anchor
  ↓
通过 SPI 初始化 DW1000
  ↓
注册 DW1000 中断回调
  ↓
进入 while(1)
  ↓
如果是 Tag：tag_run() 推进 Tag 状态机
如果是 Anchor：anch_run() 推进 Anchor 状态机
  ↓
Tag 和 Anchor 通过 Poll / Response / Final 完成 DS-TWR
  ↓
Anchor 根据 Final 计算 ToF，并在下一轮 Response 中带回给 Tag
  ↓
Tag 从 Response 中取出 ToF，转成距离
  ↓
Tag 根据 4 个距离做三边定位，得到 x/y
  ↓
Tag 通过 CAN 发送 0x100 距离帧和 0x101 坐标帧
```

---

## 本版重点修正结论，先放在最前面

### 修正 1：CAN 不是没写，而是之前没有完整讲

源码中已经有：

```c
#define CAN_ID_UWB_DIST    0x100
#define CAN_ID_UWB_LOC     0x101
CAN1_SendData(CAN_ID_UWB_DIST, can_buf, 8);
CAN1_SendData(CAN_ID_UWB_LOC,  can_buf, 8);
```

但原文档只写了帧格式，没有把 CAN 从硬件、GPIO、初始化、波特率、发送函数、F103 接收、调试方法完整串起来。本版会单独用一个超详细 Q5 讲。

### 修正 2：Tag 收到的 ToF/距离通常有“一轮延迟”

最容易误解的是：

```text
不是：Tag 发 Poll → Anchor 回 Response → Tag 发 Final → Tag 立刻获得本轮距离
而是：Anchor 收到 Final 后才计算本轮 ToF；这个 ToF 通常下一轮 Response 再发给 Tag
```

源码证据：

```c
// instance_anch.c
memcpy(&(inst->msg_f.messageData[TOFR]), &inst->tof[tof_idx], 4);

// instance_tag.c
memcpy(&inst->tofArray[tof_idx], &(messageData[TOFR]), 4);
```

### 修正 3：卡尔曼滤波当前没有真正参与定位输出

`dw_main.c` 中有：

```c
uint8_t A0_count = 0, A1_count = 0, A2_count = 0, A3_count = 0;

if (ANC_DIST[0] > 0) {
    if (A0_count > 20)
        ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);
    else
        kalman_filter(ANC_DIST[0], 0, taddr);
}
```

问题：`A0_count` 没有递增。于是 `A0_count > 20` 永远不成立。结果是：

```text
kalman_filter() 被调用了
滤波器内部状态更新了
但是返回值没有覆盖 ANC_DIST[]
所以定位和 CAN 输出仍然使用原始距离
```

本版会把卡尔曼从 0 讲到公式、代码、缺陷、修法。

### 修正 4：`valid >= 0x07` 不等于“至少 3 个基站有效”

`valid` 是 bit mask，不是数量。

```text
0x08 = 1000b，只表示 A3 有效，但它 >= 0x07
0x09 = 1001b，只表示 A0 和 A3 有效，也 >= 0x07
```

应改为统计 bit 数：

```c
static uint8_t count_valid_anchors(uint8_t valid)
{
    uint8_t count = 0;
    for (uint8_t i = 0; i < 4; i++) {
        if (valid & (1U << i)) count++;
    }
    return count;
}
```

---

# 第一部分：从 0 建立工程知识地基

## Q0-1：我完全从 0 学，这个项目里有哪些“必须先懂”的概念？

你不需要一开始就精通所有东西，但必须知道每个概念在项目里扮演什么角色。

### 1. STM32 是什么

STM32 是一类单片机。你可以把它看作一个“小电脑”，但它不像电脑那样有操作系统和文件系统。它上电后会从固定地址开始执行程序。

在这个项目里，STM32F407 负责：

```text
1. 通过 SPI 控制 DW1000
2. 通过 GPIO 控制 DW1000 复位、片选、读拨码开关
3. 通过中断接收 DW1000 的事件通知
4. 在主循环里运行 Tag/Anchor 状态机
5. 计算距离和坐标
6. 通过 CAN 把结果发出去
```

### 2. DW1000 是什么

DW1000 是 UWB 射频芯片。它不是普通无线模块，它能做一件非常关键的事情：

```text
在 UWB 帧真正发出去或真正收到的瞬间，硬件自动记录高精度时间戳。
```

这就是 UWB 能测距的根本。STM32 自己的软件延迟太大，不能用普通 `timer` 去记录无线收发的纳秒级时间点。

### 3. SPI 是什么

SPI 是 STM32 和 DW1000 之间的“有线通信协议”。STM32 想让 DW1000 做任何事情，都要通过 SPI 读写 DW1000 的寄存器。

在本项目里：

```text
STM32F407            DW1000
PA5  SPI1_SCK   →    SCK
PA6  SPI1_MISO  ←    MISO
PA7  SPI1_MOSI  →    MOSI
PA4  GPIO CS    →    NSS/CS
```

### 4. 中断是什么

中断可以理解为“硬件敲门”。DW1000 收到一帧、发送完成、接收超时、接收错误时，会把 IRQ 引脚拉高。STM32 看到这个边沿后，暂停当前执行，进入中断服务函数。

但这个工程不是在中断里直接完成所有逻辑，而是：

```text
中断回调只记录事件
主循环再根据事件推进状态机
```

### 5. 状态机是什么

状态机就是“程序当前处于哪个步骤，只允许根据事件跳到下一个步骤”。

Tag 测距不是一行代码完成的，而是：

```text
等待时隙 → 发 Poll → 等发送完成 → 收 Response → 发 Final → 等发送完成 → 下一轮
```

每一步都是一个状态。

### 6. TWR 是什么

TWR = Two-Way Ranging，双向测距。核心思想是：

```text
我发一个包给你
你回一个包给我
我们根据无线信号飞行时间算距离
```

本项目用的是 DS-TWR，也就是三帧：

```text
Poll → Response → Final
```

### 7. ToF 是什么

ToF = Time of Flight，飞行时间。也就是无线信号从 Tag 到 Anchor 或从 Anchor 到 Tag 在空中飞了多久。

距离公式：

```text
距离 = ToF × 光速
```

### 8. 三边定位是什么

你知道 Tag 到多个基站的距离，也知道基站坐标，就可以求 Tag 坐标。

```text
到 A0 的距离形成一个圆
到 A1 的距离形成一个圆
到 A2 的距离形成一个圆
多个圆的交点就是 Tag 位置
```

### 9. 卡尔曼滤波是什么

卡尔曼滤波是一种“相信测量，但不完全相信测量”的算法。UWB 距离会抖动，滤波的作用是平滑这些抖动。

### 10. CAN 是什么

CAN 是工业和车载常用通信总线。UWB 板算出坐标后，通过 CAN 发给 F103 小车主控。

---

## Q0-2：这个工程目录从 0 应该怎么理解？

你可以把 `STM32-UWB-standard` 看成一个分层系统。

```text
STM32-UWB-standard/
├── CORE/                 Cortex-M4 内核启动和 CMSIS
├── USER/                 main.c、系统中断、工程入口
├── HARDWARE/             STM32 外设：GPIO、SPI、CAN、USART、I2C、IWDG、LED
├── DRIVERS/
│   ├── decadriver/       DW1000 官方底层寄存器驱动
│   ├── platform/         Decawave 驱动移植层：SPI、IRQ、Reset、Sleep
│   ├── application/      UWB TWR 应用层：dw_main、tag、anchor、common
│   ├── trilateration/    三边定位算法
│   ├── kalmanfilter/     卡尔曼滤波
│   ├── OLED/             OLED 显示
│   └── e2prom/           EEPROM，当前主线学习可先略过
└── DSP_LIB/              CMSIS DSP 库，当前主线学习可先略过
```

### `CORE/`：启动地基

`startup_stm32f40_41xxx.s` 最终会跳到 `main()`。初学阶段只需要知道：

```text
单片机复位后不是直接随机运行，而是先跑启动文件，再进入 main.c。
```

### `USER/`：程序入口

`USER/main.c` 是第一优先级文件。它决定系统初始化顺序：

```text
SystemClock_Config()
NVIC_PriorityGroupConfig()
SysTick_Config()
delay_init()
GPIO_Configuration()
SPI1_Init()
USART2_Init()
I2C1_Init()
IWDG_Configuration()
CAN1_Init()
setup_DW1000RSTnIRQ(0)
dw_main()
```

### `HARDWARE/`：STM32 自身外设

这些文件不懂，后面 UWB 也读不顺，因为 DW1000 的 SPI、IRQ、CAN 输出都依赖它们。

### `DRIVERS/platform/`：胶水层

这是非常容易被初学者忽略的一层。Decawave 官方驱动里会调用 `readfromspi()`、`writetospi()`，但官方驱动并不知道你的 STM32 SPI 是 SPI1，片选是 PA4。所以 `deca_spi.c` 负责把“官方驱动的抽象接口”接到“本项目硬件实现”。

### `DRIVERS/application/`：主菜

这里才是 UWB TWR 的核心。不要一开始就读 `deca_device.c`，它太底层。先读 `dw_main.c`，再读 `instance_tag.c` 和 `instance_anch.c`。

---

## Q0-3：从上电到 `dw_main()`，每一步到底为什么要做？

源码：`USER/main.c`

```c
int main(void)
{
    SystemClock_Config();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTick_Config(SystemCoreClock / 1000);
    delay_init((u8)(SystemCoreClock / 1000000U));

    GPIO_Configuration();
    SPI1_Init();
    USART2_Init(115200);
    I2C1_Init();
    IWDG_Configuration();
    CAN1_Init();

    LED_Off(LED_ALL);
    SSD1306_Init();
    setup_DW1000RSTnIRQ(0);
    dw_main();

    while (1) {}
}
```

### 1. `SystemClock_Config()`：给整块板子定节拍

STM32 内部所有外设都依赖时钟。这个项目把系统时钟配到 168MHz。

```text
HSE 8MHz → PLL → SYSCLK 168MHz
APB1 = 42MHz
APB2 = 84MHz
```

为什么你要关心 APB1/APB2？

因为：

```text
SPI1 在 APB2 上，时钟相关
CAN1 在 APB1 上，波特率计算相关
SysTick 和 delay 也依赖 SystemCoreClock
```

### 2. `NVIC_PriorityGroupConfig()`：设置中断优先级分组

这个项目会用到多个中断：

```text
SysTick
EXTI9_5  // DW1000 IRQ
CAN1_RX0
```

中断优先级决定多个中断同时来时谁先执行。

### 3. `SysTick_Config(SystemCoreClock / 1000)`：建立 1ms 系统时间

`portGetTickCnt()`、超时检测、LCD 刷新、slot 监控都需要毫秒计时。

比喻：

```text
SysTick 是整个工程的手表，每 1ms 跳一次。
```

### 4. `GPIO_Configuration()`：让引脚有身份

上电后引脚默认没有你想要的功能。你必须告诉 STM32：

```text
PA4 是 DW1000 片选
PA5/PA6/PA7 是 SPI1
PB5 是 DW1000 IRQ
PB8/PB9 是 CAN1
PB1/PB2/PB10~PB15 是拨码开关
```

### 5. `SPI1_Init()`：准备和 DW1000 通信

没有 SPI，就读不到 DW1000 Device ID，也无法配置 UWB 参数。

### 6. `CAN1_Init()`：准备发送定位结果

UWB 板不是最终执行小车运动的板子。它算出结果后要通过 CAN 发给 F103。

### 7. `setup_DW1000RSTnIRQ(0)`：释放 DW1000 复位

DW1000 需要复位脚和 IRQ 引脚。这个函数会根据参数设置复位或中断相关 GPIO。

### 8. `dw_main()`：进入 UWB 应用主循环

`main.c` 只是搭舞台，真正演戏的是 `dw_main.c`。

---


# 第二部分：修订并保留原 Q&A 的详细讲解（Q1~Q4）

> 说明：这一部分保留原文档中大量细节，因为它的讲解粒度适合从 0 学习。本版在关键位置加入修正说明，避免带着旧误解读源码。

> **项目**：STM32-UWB-standard（油罐内自主导航小车 — UWB 定位模块）
> **学习者**：嵌入式软件工程师
> **日期**：2026-05-16

---

## 问题列表

### Q1: UWB 模块的完整数据流 —— 从 STM32 与 DW1000 通信开始，到获取真实距离数据并发送给小车，整个过程是怎样的？

**原问题**：这个UWB模块中的UWB是如何实现的，先说明步骤流程，从STM32与DW1000通信开始，到STM32获取到真实的UWB数据发送给小车结束，这一过程。我需要这个流程然后根据流程一步一步往下深入的学习。

**回答**：

#### 一、全局架构总览

先看一张完整的数据流图，建立整体直觉：

```
┌─────────────────────────────────────────────────────────────────────────┐
│                        UWB 模块整体数据流                                │
│                                                                         │
│  ┌──────────┐   SPI    ┌──────────┐   UWB脉冲   ┌──────────┐          │
│  │  STM32   │◄════════►│  DW1000  │◄═══════════►│  基站×4  │          │
│  │  F407    │  (PA5-7) │  UWB芯片 │   (射频)    │ A0~A3    │          │
│  └────┬─────┘          └──────────┘             └──────────┘          │
│       │                                                                 │
│       │  内部处理流程                                                    │
│       ▼                                                                 │
│  ┌──────────────────────────────────────────────────────────────┐      │
│  │  Step1: TWR 测距状态机                                        │      │
│  │    tag_run() → tag_app_run() → 7 个状态轮转                   │      │
│  │    Poll → Response → Final → 休眠 → 下一轮                    │      │
│  │                           │                                   │      │
│  │                           ▼                                   │      │
│  │  Step2: DS-TWR 公式计算飞行时间                                │      │
│  │    ToF = (Ra×Rb - Da×Db) / (Rb+Db+Ra+Da)                     │      │
│  │    距离 = ToF × 光速                                          │      │
│  │                           │                                   │      │
│  │                           ▼                                   │      │
│  │  Step3: 数据处理                                               │      │
│  │    卡尔曼滤波(可选) → 三边定位 GetLocation()                   │      │
│  │                           │                                   │      │
│  │                           ▼                                   │      │
│  │  Step4: CAN 总线输出                                           │      │
│  │    帧0x100: 4个基站距离(mm)                                    │      │
│  │    帧0x101: 标签坐标(x,y) + 解算状态                           │      │
│  └──────────────────────────────────────────────────────────────┘      │
│       │                                                                 │
│       │  CAN 总线 (PB8/PB9, 500Kbps)                                   │
│       ▼                                                                 │
│  ┌──────────┐                                                           │
│  │  主控板   │  F103 接收 CAN 数据，驱动小车运动                       │
│  │  (小车)   │                                                          │
│  └──────────┘                                                           │
└─────────────────────────────────────────────────────────────────────────┘
```

下面按 6 个步骤，逐步深入拆解。

> **本版重要修正：Tag 读到的距离通常不是“刚刚这一轮 Final 之后立刻计算出来的距离”，而是 Anchor 在上一轮收到 Final 后计算好，并在下一轮 Response 帧里带回来的 ToF。** 这点非常重要。为了从 0 学懂源码，你可以先记住这个比喻：
>
> ```text
> 第 N 轮：Tag 发 Poll → Anchor 回 Response（带第 N-1 轮结果）→ Tag 发 Final
>         Anchor 收到 Final 后，才计算第 N 轮 ToF 并存起来
>
> 第 N+1 轮：Anchor 在 Response 中把第 N 轮 ToF 带给 Tag
> ```
>
> 也就是说，源码里存在“一轮延迟”。这个机制来自 `instance_anch.c:anch_prepare_anc2tag_response()` 把 `inst->tof[tof_idx]` 写入 `TOFR`，以及 `instance_tag.c` 收到 `RTLS_DEMO_MSG_ANCH_RESP` 后从 `TOFR` 取出 ToF。


---

#### 二、Step 1：STM32 ↔ DW1000 硬件通信层

STM32 和 DW1000 之间通过 **SPI（串行外设接口）** 通信。这是所有 UWB 功能的基础——没有 SPI，STM32 就无法控制 DW1000。

**硬件连接**：

```
STM32F407                          DW1000
─────────                          ──────
PA5 (SPI1_SCK)  ────────────────  SCK    (时钟)
PA6 (SPI1_MISO) ────────────────  MISO   (主入从出)
PA7 (SPI1_MOSI) ────────────────  MOSI   (主出从入)
PA4 (GPIO)      ────────────────  NSS    (片选，低电平选中)
PA0 (GPIO)      ────────────────  RSTN   (复位，低电平有效)
PB5 (EXTI5)     ────────────────  IRQ    (中断输出，上升沿)
```

**SPI 配置**（`spi.c:SPI1_Init()`）：

```c
SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;  // 全双工
SPI_InitStructure.SPI_Mode = SPI_Mode_Master;                        // 主机模式
SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;                    // 8位数据
SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;                           // 空闲时SCK低
SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;                         // 第一个边沿采样
SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;                            // 软件控制片选
SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;                   // MSB先发
```

**为什么 CPOL=0, CPHA=0？** 这是 SPI Mode 0，DW1000 数据手册规定必须使用此模式。DW1000 在 SCK 上升沿采样数据。

**两种速率切换**（`spi.c`）：

```
阶段              速率              原因
────────────────────────────────────────────────
初始化阶段        2.625MHz          DW1000 PLL 未锁定，只能慢速
配置完成后        21MHz             PLL 锁定后切快速，提高通信效率
```

切换函数直接操作 SPI1 的 CR1 寄存器的 BR[2:0] 位（波特率分频器）：

```c
void SPI1_SetSlowRate(void) {
    SPI_Cmd(SPI1, DISABLE);                    // 必须先关闭 SPI
    SPI1->CR1 &= ~SPI_CR1_BR;                 // 清除 BR 位
    SPI1->CR1 |= SPI_BaudRatePrescaler_32;    // 84MHz/32 = 2.625MHz
    SPI_Cmd(SPI1, ENABLE);
}
```

**一次 SPI 读写的过程**（`spi.c:SPI1_ReadWriteByte()`）：

```
STM32 发送 0xAB 给 DW1000，同时接收 DW1000 返回的 0xCD：

时序图：
SCK:   ___|‾|_|‾|_|‾|_|‾|_|‾|_|‾|_|‾|_|‾|___
MOSI:  ── 1 0 1 0 1 0 1 0 ──   (0xAB = 10101011)
MISO:  ── 1 1 0 0 1 1 0 1 ──   (0xCD = 11001101)
CS:    ‾‾‾|_______________________|‾‾‾‾‾‾‾‾‾

代码实现（全双工，发送同时接收）：
uint8_t SPI1_ReadWriteByte(uint8_t txdata) {
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);  // 等待发送缓冲区空
    SPI_I2S_SendData(SPI1, txdata);                                    // 写数据启动传输
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);  // 等待接收完成
    return SPI_I2S_ReceiveData(SPI1);                                   // 返回接收到的数据
}
```

**片选控制**（`gpio.c`）：PA4 是 DW1000 的 NSS 引脚，由软件手动控制。在 `deca_spi.c` 的 `writetospi()` 和 `readfromspi()` 中，通信前拉低 PA4（选中），通信后拉高 PA4（释放）。

---

#### 三、Step 2：DW1000 初始化与角色配置

上电后，STM32 需要先"认识"DW1000 芯片，然后告诉它"你是谁、用什么频率、怎么通信"。这个过程在 `dw_main.c:inittestapplication()` 中完成。

**初始化流程**：

```
上电
 │
 ▼
读取拨码开关状态（8位，PB1/PB2/PB10~PB15）
 │  s1switch = switch_is_on(SW_1) | ... | switch_is_on(SW_8) << 7
 │
 ▼
读取 DW1000 设备 ID（通过 SPI 读寄存器）
 │  devID = instance_readdeviceid()
 │  if (devID != DWT_DEVICE_ID) → 重试一次 → 失败则报错
 │
 ▼
判断角色：拨码开关中的 `SWS1_ANC_MODE` 位决定 TAG 还是 ANCHOR
 │  if ((s1switch & SWS1_ANC_MODE) == 0)  instance_mode = TAG;
 │  else                                   instance_mode = ANCHOR;
 │
 │  注意：在当前项目代码里，`SWS1_ANC_MODE = 0x08`，也就是拨码 bit3，而不是 bit0。
 │
 ▼
初始化 DW1000（注册回调函数、配置中断）
 │  instance_init(instance_mode)
 │  ├── 注册 tx_conf_cb    → 发送完成回调
 │  ├── 注册 rx_ok_cb      → 接收成功回调
 │  ├── 注册 rx_to_cb      → 接收超时回调
 │  └── 注册 rx_err_cb     → 接收错误回调
 │
 ▼
配置地址（拨码开关决定设备编号）
 │  addressconfigure(s1switch, instance_mode)
 │  基站地址 = 0x8000 | 编号（如 A0=0x8000, A1=0x8001）
 │  标签地址 = 编号（如 T0=0x0000）
 │
 ▼
配置通信模式（拨码开关决定信道+速率）
 │  dr_mode = decarangingmode(s1switch)
 │  0=CH2+110K, 1=CH5+110K, 2=CH2+6.8M, 3=CH5+6.8M
 │
 ▼
配置 DW1000 信道、速率、功率、天线延迟
 │  instance_config(&chConfig[dr_mode], &sfConfig[dr_mode], s1switch)
 │
 ▼
切换 SPI 到快速模式（21MHz）
 │  port_set_dw1000_fastrate()
 │
 ▼
初始化完成，进入主循环
```

**拨码开关的 8 位含义**：

```
位     名称           功能
──────────────────────────────────
bit0   SWS1_CHA_MODE  0=Channel2, 1=Channel5
bit1   SWS1_SHF_MODE  0=110Kbps, 1=6.8Mbps
bit2   SWS1_HPR_MODE  0=20dB功率, 1=30dB功率
bit3   SWS1_ANC_MODE  0=TAG, 1=ANCHOR
bit4   SWS1_A1A_MODE  地址位1
bit5   SWS1_A2A_MODE  地址位2
bit6   SWS1_A3A_MODE  地址位3
bit7   SWS1_KAM_MODE  0=无滤波, 1=卡尔曼滤波
```

---

#### 四、Step 3：TWR 测距状态机（核心）

这是整个 UWB 模块最核心的部分。测距不是"发一个包、收一个包"这么简单，而是一个精心设计的状态机。

**TWR（Two-Way Ranging，双向测距）原理**：

```
Tag（标签）                          Anchor（基站）
    │                                    │
    │──── Poll ──────────────────────►│  (1) Tag 广播："我要测距"
    │                                    │
    │◄──── Response ─────────────────│  (2) Anchor 回复："我在这里"
    │                                    │
    │──── Final ──────────────────────►│  (3) Tag 发送："我记录了所有时间戳"
    │                                    │
    │                                    │  (4) Anchor 用时间戳算距离
```

**为什么需要 Final 帧？** 因为 DW1000 的时钟精度虽高（纳秒级），但 Tag 和 Anchor 的时钟存在微小偏差。单次 TWR 只能测出"往返时间"，无法消除时钟偏差。DS-TWR（双边双向测距）通过 4 个时间差的交叉乘法消除偏差。

**Tag 端状态机**（`instance_tag.c:tag_app_run()`）：

```
┌─────────────────────────────────────────────────────────────────────────┐
│                      Tag 状态机（7 个状态）                               │
│                                                                         │
│  TA_INIT ──► TA_TXPOLL_WAIT_SEND ──► TA_TX_WAIT_CONF                   │
│      │              │                         │                         │
│      │              │ 发送 Poll 帧            │ 等待 DW1000 发送完成中断 │
│      │              │                         │                         │
│      │              │                         ▼                         │
│      │              │                  TA_RX_WAIT_DATA                   │
│      │              │                    │  │  │  │                     │
│      │              │                    │  │  │  │ 接收 A0~A3 的       │
│      │              │                    │  │  │  │ Response 帧         │
│      │              │                    │  │  │  │ (每个基站一个)       │
│      │              │                    ▼  ▼  ▼  ▼                     │
│      │              │            TA_TXFINAL_WAIT_SEND                   │
│      │              │                         │                         │
│      │              │ 发送 Final 帧           │ (包含所有时间戳)         │
│      │              │                         │                         │
│      │              │                         ▼                         │
│      │              │                  TA_TX_WAIT_CONF                   │
│      │              │                         │                         │
│      │              │                         ▼                         │
│      │              │                  TA_SLEEP_DONE                    │
│      │              │                         │                         │
│      │              │                         ▼                         │
│      └──────────────┴──────────────── TA_TXE_WAIT                       │
│                              │                                          │
│                              │ 等待超帧时隙到来                          │
│                              │ (sfPeriod_ms)                            │
│                              │                                          │
│                              └──── 回到 TA_TXPOLL_WAIT_SEND             │
│                                                                         │
└─────────────────────────────────────────────────────────────────────────┘
```

**逐状态详解**：

**状态 1：TA_TXPOLL_WAIT_SEND — 发送 Poll 帧**

```c
// instance_tag.c:510
case TA_TXPOLL_WAIT_SEND:
    inst->msg_f.messageData[FCODE] = RTLS_DEMO_MSG_TAG_POLL;  // 功能码=POLL
    inst->msg_f.destAddr[0] = 0xff;   // 广播地址（所有基站都要收到）
    inst->msg_f.destAddr[1] = 0xff;

    dwt_writetxdata(inst->psduLength, (uint8 *)&inst->msg_f, 0);  // 写数据到DW1000
    dwt_setrxaftertxdelay(inst->tagRespRxDelay_sy);  // 发送后延迟开启接收
    dwt_setrxtimeout(inst->fwto4RespFrame_sy);        // 设置接收超时
    inst->rxResponseMask = 0;                          // 清空已收到的Response掩码
    inst->wait4ack = DWT_RESPONSE_EXPECTED;            // 发送后自动等待应答
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);  // 发送！

    inst->AppState = TA_TX_WAIT_CONF;                  // 等待发送完成中断
```

**关键设计**：
- `destAddr = 0xFFFF`：Poll 是广播，所有基站都会收到
- `dwt_setrxaftertxdelay()`：发送 Poll 后不立即开接收机，而是延迟一小段时间（给基站处理时间）
- `dwt_starttx(DWT_RESPONSE_EXPECTED)`：告诉 DW1000 "发完后自动切换到接收模式"
- `rxResponseMask`：位掩码，记录收到了哪些基站的 Response（bit0=A0, bit1=A1, ...）

**状态 2：TA_RX_WAIT_DATA — 接收 Response 帧**

这个状态不是简单的"等一个包"，而是要**依次接收 4 个基站的 Response**。

```
时间线：
Tag 发 Poll ──► 等待 ──► 收到 A0 的 Response ──► 收到 A1 的 Response
                         │                        │
                         │ rx_ok_cb_tag()         │ rx_ok_cb_tag()
                         │ 设置 rxResponseMask    │ 设置 rxResponseMask
                         │ |= (1<<0)              │ |= (1<<1)
```

接收回调函数 `rx_ok_cb_tag()` 在 DW1000 中断中被调用：

```c
// instance_tag.c:265
void rx_ok_cb_tag(const dwt_cb_data_t *rxd) {
    dwt_readrxtimestamp(rxTimeStamp);  // 读取接收时间戳（精确到纳秒）
    // 解析帧头，提取源地址和功能码
    // 如果是 Response 帧：
    //   记录该基站的响应时间戳
    //   设置 rxResponseMask 对应位
    //   重新开启接收机等待下一个基站的 Response
}
```

**超时处理**（`tag_process_rx_timeout()`）：

```
情况                          处理
────────────────────────────────────────────────────
收到 0 个 Response            直接休眠，下一轮重试
收到部分 Response（≥1个）     照常发送 Final（部分数据也比没有好）
全部收到                      正常发送 Final
```

**状态 3：TA_TXFINAL_WAIT_SEND — 发送 Final 帧**

```c
// instance_tag.c:537
case TA_TXFINAL_WAIT_SEND:
    inst->msg_f.messageData[FCODE] = RTLS_DEMO_MSG_TAG_FINAL;  // 功能码=FINAL
    inst->msg_f.messageData[VRESP] = inst->rxResponseMask;  // 哪些Response有效
    // Final 帧中包含所有时间戳，供基站计算 ToF
    dwt_writetxdata(inst->psduLength, (uint8 *)&inst->msg_f, 0);
    instance_send_delayed_frame(inst, DWT_START_TX_DELAYED);  // 延时发送
    inst->instToSleep = TRUE;  // 发完就休眠
```

**为什么 Final 要延时发送？** 因为 Final 必须在精确的时间点发出，基站需要根据 Final 的发送时间来计算 Da（Tag 侧的 Resp 收到到 Final 发出的时间差）。

---

#### 五、Step 4：基站端处理与 DS-TWR 距离计算

基站（Anchor）的状态机与 Tag 镜像对称。基站的工作是"配合 Tag 完成测距"。

**基站端状态机**（`instance_anch.c:anch_app_run()`）：

```
TA_INIT ──► TA_RX_WAIT_DATA ──► TA_TXRESPONSE_SENT_ARESPRX
                  │                       │
                  │ 接收 Tag 的 Poll       │ 发送 Response + 接收 Final
                  │                       │
                  │                       ▼
                  │              计算 ToF（calc_tof）
                  │                       │
                  │                       ▼
                  └───────────── TA_RX_WAIT_DATA（等待下一轮）
```

**基站发送 Response 的调度逻辑**：

```
Tag 发 Poll 后，4 个基站依次发送 Response：
                    ┌─── 固定延迟 × 基站序号
                    │
                    ▼
A0: Poll收到 + 0×delay ──► 发 Response
A1: Poll收到 + 1×delay ──► 发 Response
A2: Poll收到 + 2×delay ──► 发 Response
A3: Poll收到 + 3×delay ──► 发 Response

每个 delay = slotDuration_ms（110K 模式下约 28ms，6.8M 模式下约 10ms）
```

**DS-TWR 公式计算 ToF**（`instance_anch.c:calc_tof()`）：

这是整个测距的数学核心。用 4 个时间差的交叉乘法消除时钟偏差：

```
时间线：

Tag:    发Poll ──────────── 收Resp ──── 发Final ────
           │←──── Ra ────→│←── Da ──→│
           │←─────── Rb ─────────────│
Anchor: 收Poll ──── 发Resp ───────────── 收Final ────
           │← Db →│

Ra = anchorRespRxTime - tagPollTxTime   (Tag 侧：Poll发出 → Resp收到)
Db = anchorRespTxTime - tagPollRxTime   (Anchor 侧：Poll收到 → Resp发出)
Rb = tagFinalRxTime - anchorRespTxTime  (Anchor 侧：Resp发出 → Final收到)
Da = tagFinalTxTime - anchorRespRxTime  (Tag 侧：Resp收到 → Final发出)

DS-TWR 公式：
                Ra × Rb - Da × Db
    ToF = ─────────────────────────────
              Rb + Db + Ra + Da

    距离 = ToF × 光速（299702547 m/s）
```

**为什么这样能消除时钟偏差？**

假设 Tag 时钟比 Anchor 快 ε 倍（即 Tag 的 1 秒 = Anchor 的 (1+ε) 秒）：
- Ra 和 Da 是 Tag 侧测量的，包含 ε 偏差
- Rb 和 Db 是 Anchor 侧测量的，不包含 ε
- 当计算 `Ra×Rb - Da×Db` 时，ε 项在分子中被抵消
- 结果是：即使两个时钟不完全同步，测出的 ToF 误差也极小

**代码实现**（`instance_anch.c:calc_tof()`）：

```c
int32 calc_tof(uint8 *messageData, uint64 anchorRespTxTime,
               uint64 tagFinalRxTime, uint64 tagPollRxTime, uint8 shortAdd_idx)
{
    int64 Rb, Da, Ra, Db;

    // 从 Final 帧数据中提取 Tag 侧的时间戳
    memcpy(&tagPollTxTime, &messageData[PTXT], 5);        // Poll 发送时间
    memcpy(&anchorRespRxTime, &messageData[index], 5);    // Resp 接收时间
    memcpy(&tagFinalTxTime, &messageData[FTXT], 5);       // Final 发送时间

    // 计算 4 个时间差（40 位时间戳，MASK_40BIT 防溢出）
    Ra = (int64)((anchorRespRxTime - tagPollTxTime) & MASK_40BIT);
    Db = (int64)((anchorRespTxTime - tagPollRxTime) & MASK_40BIT);
    Rb = (int64)((tagFinalRxTime - anchorRespTxTime) & MASK_40BIT);
    Da = (int64)((tagFinalTxTime - anchorRespRxTime) & MASK_40BIT);

    // DS-TWR 公式
    RaRbxDaDb = (double)Ra * (double)Rb - (double)Da * (double)Db;
    RbyDb = (double)Rb + (double)Db;
    RayDa = (double)Ra + (double)Da;
    tof = (int32)(RaRbxDaDb / (RbyDb + RayDa));

    return tof;
}
```

**时间戳精度**：DW1000 的时间戳精度约为 15.65ps（DWT_TIME_UNITS），对应距离精度约 ±10cm。

---

#### 六、Step 5：STM32 主循环获取测距结果

回到 Tag 端。TWR 状态机在 `dw_main.c` 的 `while(1)` 主循环中被驱动：

```c
// dw_main.c:310
while (1)
{
    IWDG_Feed();                    // 喂看门狗

    // 1. 驱动 TWR 状态机
    if (instance_mode == TAG)
        tag_run();                  // Tag 状态机前进一步
    else
        anch_run();                 // Anchor 状态机前进一步

    // 2. 检查是否有新的测距结果
    rx = instance_newrange();
    if (rx != TOF_REPORT_NUL)       // 有新结果！
    {
        taddr = instance_newrangetagadd() & 0xff;  // 获取标签地址
        valid = instance_validranges();              // 获取有效掩码

        // 3. 读取 4 个基站的距离值（单位：毫米）
        int ANC_DIST[MAX_ANCHOR_LIST_SIZE] = {0};
        for (int i = 0; i < MAX_ANCHOR_LIST_SIZE; i++)
            ANC_DIST[i] = instance_get_idist_mm(i);

        // 4. 标记无效距离（valid 掩码中对应位为 0 的）
        for (int i = 0; i < MAX_ANCHOR_LIST_SIZE; i++) {
            if ((temp_valid & 0x01) == 0x00)
                ANC_DIST[i] = -1;   // -1 表示无效
            temp_valid = temp_valid >> 1;
        }
```

**`instance_newrange()` 的工作机制**：

```
DW1000 中断 → rx_ok_cb_tag() → 设置 inst->newRange 标志
                                      │
主循环 instance_newrange() 检查 ──────┘
    if (inst->newRange == TOF_REPORT_T2A)
        return TOF_REPORT_T2A;   // 有新的 Tag-to-Anchor 测距结果
```

**`instance_get_idist_mm(i)` 做了什么**：

```
内部存储的是 ToF 原始值（DW1000 的 40 位时间戳差值）
→ instance_calculate_rangefromTOF() 将 ToF 转换为米
→ 距离 = ToF × DWT_TIME_UNITS × 光速
→ 再乘以 1000 转换为毫米
→ 应用距离偏差校准（查表修正系统误差）
```

---

#### 七、Step 6：数据处理 + CAN 总线输出

获取到 4 个基站的距离后，STM32 还要做两件事：**滤波** 和 **定位**，然后通过 CAN 总线发给小车。

**卡尔曼滤波**（可选，由 `SWS1_KAM_MODE` 控制；当前代码中它是拨码 bit7）：

```c
// dw_main.c:396
if (s1switch & SWS1_KAM_MODE)  // 开启了卡尔曼滤波
{
    if (ANC_DIST[0] > 0) {
        if (A0_count > 20)  // 预热完成后：使用滤波输出覆盖原始距离
            ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);
        else
            kalman_filter(ANC_DIST[0], 0, taddr);  // 预热阶段：只更新滤波器内部状态，不改 ANC_DIST
    }
    // A1, A2, A3 同理...
}
```

**为什么要预热？** 卡尔曼滤波器需要一段时间来“收敛”——初始状态不确定，滤波结果不准。设计意图是前若干次只更新滤波器内部状态，等估计稳定后再把滤波值写回 `ANC_DIST`。

> 注意：本版已对当前源码进行核对，`A0_count/A1_count/A2_count/A3_count` 在 `dw_main.c` 中只初始化为 0，并没有递增逻辑。因此 `A0_count > 20`、`A1_count > 20` 等条件永远不成立。实际效果是：`kalman_filter()` 被调用，内部状态会更新，但滤波返回值不会覆盖 `ANC_DIST[]`，所以当前版本的定位和 CAN 输出使用的仍然是原始距离。这不是卡尔曼算法本身的问题，而是 `dw_main.c` 调用逻辑的问题。后文会给出推荐修法。

**三边定位**（`trilateration.c:GetLocation()`）：

```c
// dw_main.c:416
anchorArray[0].x = 0; anchorArray[0].y = 0;  // A0 在坐标原点
anchorArray[1].x = 2; anchorArray[1].y = 0;  // A1 在 (2,0)
anchorArray[2].x = 2; anchorArray[2].y = 2;  // A2 在 (2,2)
anchorArray[3].x = 0; anchorArray[3].y = 2;  // A3 在 (0,2)

if (valid >= 0x07)  // 代码原写法：尝试判断“至少 3 个基站有效”
{
    Range_deca[0] = ANC_DIST[0];
    Range_deca[1] = ANC_DIST[1];
    Range_deca[2] = ANC_DIST[2];
    Range_deca[3] = ANC_DIST[3];

    if (valid == 0x0f)  // 4 个都有效
        result = GetLocation(&report, 1, &anchorArray[0], &Range_deca[0]);
    else                // 只有 3 个有效
        result = GetLocation(&report, 0, &anchorArray[0], &Range_deca[0]);
}
```

**三边定位原理**：已知 4 个基站的坐标和距离，求标签坐标。数学上是解多个圆/球面的交点，并在有冗余距离时选择更合理的解。

> 注意：`valid` 是位掩码，不是普通整数计数。`valid >= 0x07` 在常见“低位连续有效”的情况下能工作，但严格来说并不等价于“至少 3 个基站有效”。更严谨的判断应统计 bit 数量，例如 `popcount(valid) >= 3`，或显式判断 `0x07/0x0B/0x0D/0x0E/0x0F`。

**CAN 总线输出**（`dw_main.c:444`）：

```c
// 帧 1 (ID=0x100)：4 个基站的距离值
can_buf[0] = (ANC_DIST[0] >> 8) & 0xFF;  // A0 距离高字节
can_buf[1] = ANC_DIST[0] & 0xFF;          // A0 距离低字节
can_buf[2] = (ANC_DIST[1] >> 8) & 0xFF;  // A1 距离高字节
can_buf[3] = ANC_DIST[1] & 0xFF;          // A1 距离低字节
can_buf[4] = (ANC_DIST[2] >> 8) & 0xFF;  // A2 距离高字节
can_buf[5] = ANC_DIST[2] & 0xFF;          // A2 距离低字节
can_buf[6] = (ANC_DIST[3] >> 8) & 0xFF;  // A3 距离高字节
can_buf[7] = ANC_DIST[3] & 0xFF;          // A3 距离低字节
CAN1_SendData(0x100, can_buf, 8);

// 帧 2 (ID=0x101)：标签坐标 + 解算状态
can_buf[0] = taddr;                        // 标签地址
can_buf[1] = valid;                        // 有效掩码
int16_t loc_x = (int16_t)(report.x * 100); // X 坐标（cm）
int16_t loc_y = (int16_t)(report.y * 100); // Y 坐标（cm）
can_buf[2] = (loc_x >> 8) & 0xFF;
can_buf[3] = loc_x & 0xFF;
can_buf[4] = (loc_y >> 8) & 0xFF;
can_buf[5] = loc_y & 0xFF;
can_buf[6] = solve_ok;                     // 解算是否成功
can_buf[7] = g_uwb_can_seq++;              // 序列号（防丢帧）
CAN1_SendData(0x101, can_buf, 8);
```

**CAN 帧格式总结**：

```
帧 ID    内容                    字节布局
──────────────────────────────────────────────────────
0x100    4 个基站距离            [A0_hi][A0_lo][A1_hi][A1_lo]
         (各 2 字节 int16,       [A2_hi][A2_lo][A3_hi][A3_lo]
          单位 mm)

0x101    标签坐标+状态           [taddr][valid][x_hi][x_lo]
                                 [y_hi][y_lo][solve_ok][seq]
```

---

#### 八、完整时序图（一轮测距的完整时间线）

```
时间 ──────────────────────────────────────────────────────────────────────►

Tag (STM32):
  │ tag_run() │ 发Poll │ 等待... │ 收A0Resp │ 收A1Resp │ 收A2Resp │ 收A3Resp │ 发Final │ 休眠 │
  │           │────────│─────────│──────────│──────────│──────────│──────────│────────│──────│
  │           │        │         │          │          │          │          │        │      │
Anchor A0:    │        │ 收Poll  │ 发Resp   │          │          │          │        │      │
  │           │        │─────────│──────────│          │          │          │        │      │
  │           │        │         │          │          │          │ 收Final  │        │      │
  │           │        │         │          │          │          │ 算ToF    │        │      │
Anchor A1:    │        │ 收Poll  │          │ 发Resp   │          │          │        │      │
  │           │        │─────────│──────────│──────────│          │          │        │      │
Anchor A2:    │        │ 收Poll  │          │          │ 发Resp   │          │        │      │
  │           │        │─────────│──────────│──────────│──────────│          │        │      │
Anchor A3:    │        │ 收Poll  │          │          │          │ 发Resp   │        │      │
  │           │        │─────────│──────────│──────────│──────────│──────────│        │      │

主循环 (dw_main.c while(1)):
  │ instance_newrange() → 有新结果 → 卡尔曼滤波 → 三边定位 → CAN发送 → 清空距离表 │
```

---

#### 九、涉及的关键文件和函数索引

| 步骤 | 文件 | 关键函数 | 作用 |
|------|------|---------|------|
| SPI 通信 | `HARDWARE/spi.c` | `SPI1_ReadWriteByte()` | SPI 读写一个字节 |
| GPIO 配置 | `HARDWARE/gpio.c` | `GPIO_Configuration()` | 配置所有引脚（DW1000/LED/开关） |
| DW1000 初始化 | `DRIVERS/application/dw_main.c` | `inittestapplication()` | 读 ID、配置角色、信道、速率 |
| 地址配置 | `DRIVERS/application/dw_main.c` | `addressconfigure()` | 根据拨码开关设置 16 位短地址 |
| TWR 状态机 | `DRIVERS/application/instance_tag.c` | `tag_app_run()` | Tag 端 7 状态轮转 |
| 基站状态机 | `DRIVERS/application/instance_anch.c` | `anch_app_run()` | Anchor 端状态轮转 |
| DS-TWR 计算 | `DRIVERS/application/instance_anch.c` | `calc_tof()` | 用 4 个时间差算 ToF |
| ToF→距离 | `DRIVERS/application/instance_common.c` | `instance_calculate_rangefromTOF()` | ToF × 光速 → 米 |
| 中断回调 | `DRIVERS/application/instance_tag.c` | `rx_ok_cb_tag()` | 接收 Response 后记录时间戳 |
| 事件队列 | `DRIVERS/application/instance_common.c` | `instance_putevent()` / `instance_getevent()` | 中断→主循环通信 |
| 卡尔曼滤波 | `DRIVERS/kalmanfilter/kalman.c` | `kalman_filter()` | 平滑距离噪声 |
| 三边定位 | `DRIVERS/trilateration/trilateration.c` | `GetLocation()` | 由距离算坐标 |
| CAN 输出 | `HARDWARE/can.c` | `CAN1_SendData()` | 发送距离和坐标数据 |
| 主循环 | `DRIVERS/application/dw_main.c` | `dw_main()` | 串联所有步骤 |

---

#### 十、知识点总结

| 知识点 | 用途 | 面试要点 |
|--------|------|---------|
| SPI Mode 0 | STM32 ↔ DW1000 通信 | CPOL=0, CPHA=0，DW1000 数据手册规定 |
| 片选（NSS） | 选中 DW1000 芯片 | 软件控制，拉低=选中，拉高=释放 |
| 中断回调链 | DW1000 → STM32 的事件传递 | IRQ → EXTI → 回调 → 事件队列 → 主循环 |
| 状态机模式 | TWR 测距流程控制 | Tag 7 个状态，每个状态处理一件事 |
| DS-TWR 公式 | 消除时钟偏差测距 | ToF = (Ra×Rb - Da×Db) / (Rb+Db+Ra+Da) |
| 位掩码 | 记录哪些基站有效 | rxResponseMask 的每一位对应一个基站 |
| 卡尔曼滤波 | 平滑 UWB 测距噪声 | 设计意图是先预热再使用滤波值；需核对计数器是否递增 |
| 三边定位 | 由距离算坐标 | 至少 3 个圆求交点，4 个提供冗余 |
| CAN 总线 | UWB 板→主控板通信 | 500Kbps，帧 ID 0x100/0x101 |

---

#### 十一、设计亮点

1. **中断驱动 + 状态机**：DW1000 的收发都通过中断回调通知，主循环只负责推进状态机，不忙等待
2. **广播 Poll + 顺序 Response**：一次 Poll 触发 4 个基站依次回复，效率最高
3. **部分有效也能用**：即使只收到 1~3 个基站的 Response，也发送 Final 并尝试定位
4. **DS-TWR 消除时钟偏差**：用纯数学方法解决硬件时钟不精确的问题
5. **CAN 两帧分离**：距离和坐标分开发送，接收端可以按需处理
6. **看门狗保护**：每个循环都喂狗，DW1000 通信超时有复位机制（`NVIC_SystemReset()`）
7. **超帧时隙调度**：多个标签不冲突，每个标签有分配的时隙（`sfConfig` 中的 `tagPeriod_ms`）

---

### Q2: UWB TWR 测距原理 —— 从"山谷喊话"到"纳秒级精确测距"

**原问题**：UWB TWR 测距原理。原文档写的太草率了，我需要非常的详细去写这个答案，以通俗的话语去写，最好带点比喻且需要结合项目代码。

**回答**：

#### 一、用"山谷喊话"理解测距的本质

想象你站在山谷的一边，对面有一个朋友。你想知道你们之间有多远，最直觉的办法是：

> **你大喊一声 → 朋友听到后喊回来 → 你听到回声**

如果你知道声音传播的速度（约 340m/s），再精确测量"从你喊到你听到回声"的时间差，就能算出距离：

```
距离 = 声速 × (往返时间 / 2)
```

UWB TWR 测距的原理**完全一样**，只不过：
- "喊话"变成了"发送 UWB 脉冲信号"
- "声音速度 340m/s"变成了"光速 299,702,547 m/s"
- "耳朵听回声"变成了"DW1000 芯片自动记录精确到 15.65 皮秒的时间戳"

**一句话总结：Tag 喊一声"你在哪"（Poll），Anchor 回一声"我在这"（Response），通过信号往返时间乘以光速算出距离。**

---

#### 二、SS-TWR：最简单的"一问一答"

最简单的测距方式叫 **SS-TWR（Single-Sided TWR，单边双向测距）**：

```
Tag                                    Anchor
 │                                      │
 │──── Poll ──── T1(发) ──────────────►│ T2(收)
 │                                      │
 │                                      │ 处理延迟 d
 │                                      │
 │◄─── Response ── T3(发) ─────────────│
 │                                      │
 T4(收)                                 │

ToF = ((T4 - T1) - (T3 - T2)) / 2
距离 = ToF × 光速
```

看起来很简单对吧？**但这里有一个致命问题：Tag 和 Anchor 的时钟不同步。**

想象你和朋友各有一块手表，但你的表每天快 1 秒。对于人类来说这不算什么，但在 UWB 测距中，**1 秒的时钟偏差对应的距离误差是 30 万公里**（光速 × 1 秒）！即使偏差只有 1 微秒（百万分之一秒），距离误差也有 300 米。

所以 SS-TWR 在高精度定位工程中通常不作为主方案；它可以用于简单演示或低精度场景，但本项目采用 DS-TWR 来降低时钟不同步带来的误差。

---

#### 三、DS-TWR：用"两次喊话"消除时钟偏差

**DS-TWR（Double-Sided TWR，双边双向测距）** 的核心思想是：**喊两次话，用数学方法把时钟偏差抵消掉。**

```
Tag                                    Anchor
 │                                      │
 │──── Poll ────── T1 ────────────────►│ T2
 │                                      │
 │◄─── Response ── T4 ◄────────────────│ T3
 │                                      │
 │──── Final ───── T5 ────────────────►│ T6
 │                                      │
```

这次有 **6 个时间戳**：

| 时间戳 | 位置 | 含义 | 谁记录的 |
|--------|------|------|---------|
| T1 | Tag | Poll 发出时间 | DW1000 硬件自动记录 |
| T2 | Anchor | Poll 收到时间 | DW1000 硬件自动记录 |
| T3 | Anchor | Response 发出时间 | DW1000 硬件自动记录 |
| T4 | Tag | Response 收到时间 | DW1000 硬件自动记录 |
| T5 | Tag | Final 发出时间 | DW1000 硬件自动记录 |
| T6 | Anchor | Final 收到时间 | DW1000 硬件自动记录 |

**关键：T1/T4/T5 是 Tag 侧时钟记录的，T2/T3/T6 是 Anchor 侧时钟记录的。两边的时钟可能有偏差。**

---

#### 四、4 个时间差：Ra、Rb、Da、Db

DS-TWR 不直接用 T1~T6，而是先算出 **4 个时间差**：

```
Tag:     T1 ──────────── T4 ──── T5
          │←──── Ra ────→│← Da →│
          │←────── Rb ──────────│
Anchor:  T2 ──── T3 ──────────────── T6
          │← Db →│

Ra = T4 - T1  (Tag 侧：从 Poll 发出到 Response 收到)
Db = T3 - T2  (Anchor 侧：从 Poll 收到到 Response 发出)
Rb = T6 - T3  (Anchor 侧：从 Response 发出到 Final 收到)
Da = T5 - T4  (Tag 侧：从 Response 收到到 Final 发出)
```

用比喻来说：
- **Ra** = 你喊完话到听到朋友回话的总时间（你的手表计时）
- **Db** = 朋友听到你喊话到他喊回话的间隔（朋友的手表计时）
- **Rb** = 朋友喊完回话到听到你第二次喊话的总时间（朋友的手表计时）
- **Da** = 你听到回话到你第二次喊话的间隔（你的手表计时）

---

#### 五、DS-TWR 公式：为什么能消除时钟偏差？

**核心公式**：

```
                Ra × Rb - Da × Db
    ToF = ─────────────────────────────
              Rb + Db + Ra + Da
```

**为什么这个公式能消除时钟偏差？**

假设 Tag 的时钟比 Anchor 快 ε 倍（即 Tag 的 1 秒 = Anchor 的 (1+ε) 秒）：

- Ra 和 Da 是 Tag 侧测量的 → 真实值应该是 Ra_real / (1+ε)
- Rb 和 Db 是 Anchor 侧测量的 → 就是真实值

当我们计算 `Ra × Rb` 时，得到的是 `Ra_real × Rb_real / (1+ε)`
当我们计算 `Da × Db` 时，得到的是 `Da_real × Db_real / (1+ε)`

两者相减：`(Ra_real × Rb_real - Da_real × Db_real) / (1+ε)`

分母 `Rb + Db + Ra + Da` 也包含 ε 的影响。

**最终结果：ε 在分子和分母中同时出现，相除后被抵消！**

这就是 DS-TWR 的数学之美——**不需要两个时钟同步，只要它们的偏差是稳定的，就能算出精确的 ToF**。

---

#### 六、代码实现：calc_tof() 逐行解析

在 `instance_anch.c:627` 中，基站收到 Tag 的 Final 帧后调用 `calc_tof()` 计算 ToF：

```c
int32 calc_tof(uint8 *messageData, uint64 anchorRespTxTime,
               uint64 tagFinalRxTime, uint64 tagPollRxTime, uint8 shortAdd_idx)
{
    int64 Rb, Da, Ra, Db;
    uint64 tagFinalTxTime  = 0;
    uint64 tagPollTxTime   = 0;
    uint64 anchorRespRxTime = 0;

    // ===== 第一步：从 Final 消息中提取 Tag 侧的时间戳 =====
    // Final 消息是一个"时间戳包裹"，Tag 把自己记录的时间戳都塞在里面发给 Anchor
    memcpy(&tagPollTxTime,    &(messageData[PTXT]), 5);  // T1: Tag 发 Poll 的时间
    memcpy(&anchorRespRxTime, &(messageData[index]), 5);  // T4: Tag 收到本基站 Response 的时间
    memcpy(&tagFinalTxTime,   &(messageData[FTXT]), 5);   // T5: Tag 发 Final 的时间
    // anchorRespTxTime = T3: 本基站发 Response 的时间（基站自己记录的）
    // tagFinalRxTime   = T6: 本基站收 Final 的时间（基站自己记录的）

    // ===== 第二步：计算 4 个时间差 =====
    Ra = (int64)((anchorRespRxTime - tagPollTxTime) & MASK_40BIT);
    // Ra = T4 - T1 = Tag 侧的"Poll发出 → Resp收到"
    // MASK_40BIT = 0x00FFFFFFFFFF，用于处理 40 位时间戳的溢出

    Db = (int64)((anchorRespTxTime - tagPollRxTime) & MASK_40BIT);
    // Db = T3 - T2 = Anchor 侧的"Poll收到 → Resp发出"

    Rb = (int64)((tagFinalRxTime - anchorRespTxTime) & MASK_40BIT);
    // Rb = T6 - T3 = Anchor 侧的"Resp发出 → Final收到"

    Da = (int64)((tagFinalTxTime - anchorRespRxTime) & MASK_40BIT);
    // Da = T5 - T4 = Tag 侧的"Resp收到 → Final发出"

    // ===== 第三步：DS-TWR 公式 =====
    double RaRbxDaDb = (double)Ra * (double)Rb - (double)Da * (double)Db;
    double RbyDb     = (double)Rb + (double)Db;
    double RayDa     = (double)Ra + (double)Da;
    int32 tof        = (int32)(RaRbxDaDb / (RbyDb + RayDa));

    return tof;  // 单位是 DW1000 的时间单位（约 15.65 皮秒）
}
```

**为什么用 `MASK_40BIT`？** DW1000 的时间戳是 40 位的（约 17.2 秒循环一次）。用掩码可以安全处理时间戳溢出（比如 T4 刚好跨过 40 位循环边界）。

**为什么转成 `double` 再算？** 因为 Ra×Rb 的结果可能超过 64 位整数的范围。double 虽然有精度损失，但对于测距计算来说足够了。

---

#### 七、时间戳是怎么来的？DW1000 的"自动打表"机制

你可能会问：T1、T2 这些时间戳精度要求到纳秒级，STM32 的定时器能做到吗？

**答案是：时间戳不是 STM32 记录的，而是 DW1000 芯片硬件自动记录的。**

DW1000 内部有一个 **40 位的高精度时钟**（精度约 15.65 皮秒）。每当 DW1000 发送或接收一个 UWB 帧时，它会**自动**把当前时钟值锁存到寄存器中。STM32 只需要通过 SPI 读取这些寄存器就行了。

```
DW1000 发送 Poll 帧的瞬间：
  硬件自动锁存 → TX_TIME 寄存器 = T1
  ↓
DW1000 收到 Response 帧的瞬间：
  硬件自动锁存 → RX_TIME 寄存器 = T4
  ↓
STM32 通过 SPI 读取这些寄存器
```

在代码中：

```c
// Tag 端发送 Poll 后，读取发送时间戳（T1）
// instance_tag.c:450 附近
inst->txu.tagPollTxTime = ...;  // 从 DW1000 的 TX_TIME 寄存器读取
inst->tagPollTxTime32h = dw_event->timeStamp32h;

// Tag 端收到 Response 后，读取接收时间戳（T4）
// instance_tag.c:305
dwt_readrxtimestamp(rxTimeStamp);  // 从 DW1000 的 RX_TIME 寄存器读取
```

**这就是 UWB 能做到厘米级精度的核心原因：时间戳由射频芯片硬件自动打，不受软件延迟影响。**

---

#### 八、Tag 状态机：如何驱动一轮完整的 TWR

Tag 的 TWR 流程由 `instance_tag.c:tag_app_run()` 中的 7 个状态驱动。下面逐状态拆解：

**状态 1：TA_INIT → TA_TXE_WAIT — 准备阶段**

```
TA_INIT: 初始化 DW1000，注册回调函数
  ↓
TA_TXE_WAIT: 等待超帧时隙到来
  ↓ (时隙到了)
TA_TXPOLL_WAIT_SEND: 准备发送 Poll
```

**状态 2：TA_TXPOLL_WAIT_SEND — 发送 Poll**

这是 TWR 的第一步：Tag 广播"我要测距"。

```c
// instance_tag.c:510
case TA_TXPOLL_WAIT_SEND:
    // 打包 Poll 帧
    inst->msg_f.messageData[FCODE] = RTLS_DEMO_MSG_TAG_POLL;  // 功能码=POLL
    inst->msg_f.destAddr[0] = 0xff;   // 广播地址（所有基站都收）
    inst->msg_f.destAddr[1] = 0xff;

    // 写数据到 DW1000 的发送缓冲区
    dwt_writetxdata(inst->psduLength, (uint8 *)&inst->msg_f, 0);

    // 设置发送后自动开启接收机（等待 Response）
    dwt_setrxaftertxdelay(inst->tagRespRxDelay_sy);
    dwt_setrxtimeout(inst->fwto4RespFrame_sy);  // 接收超时时间
    inst->rxResponseMask = 0;  // 清空"已收到哪些基站的Response"掩码
    inst->remainingRespToRx = MAX_ANCHOR_LIST_SIZE;  // 期望收到 4 个 Response

    // 发送！DW1000 会自动记录 T1 时间戳
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);
    // DWT_RESPONSE_EXPECTED = 发完后自动切换到接收模式

    inst->AppState = TA_TX_WAIT_CONF;  // 等待发送完成中断
```

**状态 3：TA_TX_WAIT_CONF — 等待发送完成**

```c
// instance_tag.c:567
case TA_TX_WAIT_CONF:
    // 等待 DW1000 的发送完成中断
    // 中断回调 tx_conf_cb() 会设置事件标志
    if (dw_event->type != DWT_SIG_TX_DONE) {
        // 还没发完，继续等
        break;
    }
    // 发送完成！记录 Poll 的发送时间戳（T1）
    inst->txu.tagPollTxTime = ...;  // 从 DW1000 TX_TIME 寄存器读取

    // 计算 Final 的发送时间 = Poll 发送时间 + 固定延迟
    // 这个"固定延迟"是给基站留处理时间的
    tagCalculatedFinalTxTime = inst->txu.txTimeStamp + inst->pollTx2FinalTxDelay;

    // 把 T1 和 T5 写入 Final 消息（后面发 Final 时用）
    memcpy(&(inst->msg_f.messageData[PTXT]), &inst->txu.tagPollTxTime, 5);  // T1
    memcpy(&(inst->msg_f.messageData[FTXT]), &tagCalculatedFinalTxTime, 5);  // T5

    inst->AppState = TA_RX_WAIT_DATA;  // 进入接收等待
```

**为什么 Final 的发送时间要提前算好？** 因为 Final 必须在精确的时间点发出（延迟发送），基站需要根据 T5 来计算 Da。如果 Final 随时发，基站就无法准确计算 Da。

**状态 4：TA_RX_WAIT_DATA — 依次接收 4 个基站的 Response**

这是最复杂的状态。Tag 需要**依次**接收 A0、A1、A2、A3 的 Response，每个 Response 都携带了该基站的 ToF 结果。

```
时间线：
Tag 发完 Poll → 等待 → 收到 A0 的 Response → 收到 A1 的 Response
                                              → 收到 A2 的 Response
                                              → 收到 A3 的 Response
                                              → 收齐了，发 Final
```

接收回调函数 `rx_ok_cb_tag()` 在 DW1000 中断中被调用：

```c
// instance_tag.c:265
void rx_ok_cb_tag(const dwt_cb_data_t *rxd)
{
    // 1. 读取接收时间戳（T4）
    dwt_readrxtimestamp(rxTimeStamp);  // DW1000 硬件自动记录

    // 2. 读取接收到的数据
    dwt_readrxdata((uint8 *)&dw_event.msgu.frame[0], rxd->datalength, 0);

    // 3. 识别功能码
    switch (dw_event.msgu.frame[fcode_index]) {
        case RTLS_DEMO_MSG_ANCH_RESP:  // 是基站的 Response！
            // 获取基站地址
            sourceAddress = ...;

            // 记录该基站的 Response 接收时间戳（T4）
            // 写入 Final 消息中（每个基站占 5 字节）
            index = RRXT0 + 5 * (sourceAddress);
            memcpy(&(inst->msg_f.messageData[index]), rxTimeStamp, 5);

            // 标记该基站有效
            inst->rxResponseMask |= (0x1 << sourceAddress);

            // 重新开启接收机，等待下一个基站的 Response
            tag_rx_reenable(sourceAddress, 0);
            break;
    }
}
```

**`tag_rx_reenable()` 的调度逻辑**：

```c
// instance_tag.c:102
uint8 tag_rx_reenable(uint16 sourceAddress, uint8 error)
{
    switch (sourceAddress) {
        case 0:  // 收到 A0 的 Response
            inst->remainingRespToRx = 3;  // 还要等 A1、A2、A3
            break;
        case 1:  // 收到 A1 的 Response
            inst->remainingRespToRx = 2;  // 还要等 A2、A3
            break;
        case 2:  // 收到 A2 的 Response
            inst->remainingRespToRx = 1;  // 还要等 A3
            break;
        case 3:  // 收到 A3 的 Response（最后一个！）
            return DWT_SIG_DW_IDLE;  // 收齐了，准备发 Final
    }
    // 还有基站没收到，重新开启接收机
    tag_enable_rx(inst->tagPollTxTime32h + (4 - inst->remainingRespToRx + 1) * inst->fixedReplyDelayAnc32h);
    return DWT_SIG_RX_PENDING;
}
```

**状态 5：TA_TXFINAL_WAIT_SEND — 发送 Final**

所有 Response 收齐后，Tag 发送 Final 帧。Final 帧是一个"时间戳包裹"，包含了所有基站需要的信息：

```c
// instance_tag.c:537
case TA_TXFINAL_WAIT_SEND:
    // 打包 Final 帧
    inst->msg_f.messageData[FCODE] = RTLS_DEMO_MSG_TAG_FINAL;  // 功能码=FINAL
    inst->msg_f.messageData[VRESP] = inst->rxResponseMask;      // 哪些 Response 有效

    // Final 消息中包含：
    // - PTXT: T1（Tag 发 Poll 的时间）
    // - FTXT: T5（Tag 发 Final 的时间）
    // - RRXT0~RRXT3: T4_a0~T4_a3（Tag 收到各基站 Response 的时间）
    // 这些时间戳在前面的状态中已经写入了

    dwt_writetxdata(inst->psduLength, (uint8 *)&inst->msg_f, 0);

    // 延迟发送！T5 是之前算好的精确时间
    instance_send_delayed_frame(inst, DWT_START_TX_DELAYED);

    inst->instToSleep = TRUE;  // 发完就休眠
    inst->AppState = TA_TX_WAIT_CONF;
```

**状态 6：TA_SLEEP_DONE → TA_TXE_WAIT — 休眠后开始下一轮**

```c
case TA_SLEEP_DONE:
    // 休眠结束
    if (inst->rxResponseMask != 0) {
        // 上一轮有有效结果，计算 ToF → 距离
        instance_calc_ranges(&inst->tofArray[0], ...);
    }
    // 等待下一个超帧时隙
    inst->AppState = TA_TXE_WAIT;
    inst->nextState = TA_TXPOLL_WAIT_SEND;
```

**完整的 Tag 状态机图**：

```
┌─────────────────────────────────────────────────────────────────────────┐
│                      Tag 状态机完整流程                                   │
│                                                                         │
│  TA_INIT                                                                │
│      │                                                                  │
│      ▼                                                                  │
│  TA_TXE_WAIT ◄─────────────────────────────────────────────────────┐    │
│      │ 等待时隙                                                     │    │
│      ▼                                                              │    │
│  TA_TXPOLL_WAIT_SEND                                                │    │
│      │ 发送 Poll (广播)                                             │    │
│      │ DW1000 自动记录 T1                                           │    │
│      ▼                                                              │    │
│  TA_TX_WAIT_CONF                                                    │    │
│      │ 等待发送完成中断                                              │    │
│      │ 计算 T5 = T1 + pollTx2FinalTxDelay                          │    │
│      ▼                                                              │    │
│  TA_RX_WAIT_DATA                                                    │    │
│      │ 收 A0 Response → 记录 T4_a0 → rxResponseMask |= (1<<0)     │    │
│      │ 收 A1 Response → 记录 T4_a1 → rxResponseMask |= (1<<1)     │    │
│      │ 收 A2 Response → 记录 T4_a2 → rxResponseMask |= (1<<2)     │    │
│      │ 收 A3 Response → 记录 T4_a3 → rxResponseMask |= (1<<3)     │    │
│      ▼                                                              │    │
│  TA_TXFINAL_WAIT_SEND                                               │    │
│      │ 发送 Final (包含 T1, T4_a0~a3, T5)                          │    │
│      │ 延迟发送，时间点 = T5                                        │    │
│      ▼                                                              │    │
│  TA_TX_WAIT_CONF                                                    │    │
│      │ 等待 Final 发送完成                                          │    │
│      ▼                                                              │    │
│  TA_SLEEP_DONE                                                      │    │
│      │ 休眠 (sfPeriod_ms - 已用时间)                                │    │
│      │ 期间基站计算 ToF                                             │    │
│      └──────────────────────────────────────────────────────────────┘    │
└─────────────────────────────────────────────────────────────────────────┘
```

---

#### 九、Anchor 状态机：基站如何配合测距

基站的状态机比 Tag 简单，因为基站是"被动响应"的角色：

```
TA_INIT → TA_RXE_WAIT → TA_RX_WAIT_DATA
                              │
                              │ 收到 Poll
                              ▼
                        TA_TXRESPONSE_WAIT_SEND
                              │ 发送 Response
                              ▼
                        TA_TX_WAIT_CONF
                              │ 发送完成
                              ▼
                        TA_TXRESPONSE_SENT_RESPRX
                              │ 等待 Final
                              ▼
                        TA_RX_WAIT_DATA
                              │ 收到 Final
                              ▼
                        calc_tof() → 计算距离
                              │
                              ▼
                        TA_RXE_WAIT（等待下一轮）
```

**基站收到 Poll 后的处理**（`instance_anch.c:490`）：

```c
case RTLS_DEMO_MSG_TAG_POLL:
    // 1. 记录 Poll 接收时间戳（T2）
    inst->tagPollRxTime = dw_event->timeStamp;

    // 2. 打包 Response 消息（包含上一轮的 ToF 结果）
    anch_prepare_anc2tag_response(sourceAddress, ...);

    // 3. 计算 Response 的延迟发送时间
    //    每个基站的发送时间不同，避免冲突
    inst->delayedTRXTime32h = dw_event.timeStamp32h;
    inst->remainingRespToRx = NUM_EXPECTED_RESPONSES;

    // 4. 发送 Response（延迟发送）
    dw_event.typePend = anch_txresponse_or_rx_reenable();
```

**基站收到 Final 后的处理**（`instance_anch.c:856`）：

```c
case RTLS_DEMO_MSG_TAG_FINAL:
    // 1. 记录 Final 接收时间戳（T6）
    // 2. 从 Final 消息中提取 T1、T4、T5
    // 3. 调用 calc_tof() 计算 ToF
    tof = calc_tof(messageData, inst->txu.anchorRespTxTime,
                   dw_event->timeStamp, inst->tagPollRxTime, inst->shortAdd_idx);

    // 4. 存储结果
    inst->tof[tag_index] = tof;
    inst->newRange = instance_calc_ranges(&inst->tofArray[0], ...);
```

---

#### 十、多基站调度：4 个基站如何不冲突？

如果 4 个基站同时回复 Response，信号会互相干扰。解决方案是**时隙调度**：A0 先发，然后 A1，然后 A2，最后 A3。

```
Tag 发 Poll ──► 等待 ──► A0 发 Response ──► A1 发 Response ──► A2 发 Response ──► A3 发 Response
                 │         │                  │                  │                  │
                 │← delay →│←── slotDuration ──→│←── slotDuration ──→│←── slotDuration ──→│
```

**每个基站的发送时间** = Poll 接收时间 + 固定延迟 × 基站序号

```c
// instance_anch.c 中
inst->delayedTRXTime32h = dw_event.timeStamp32h + inst->fixedReplyDelayAnc32h;
```

**`fixedReplyDelayAnc32h`** 的计算：

```
110K 模式：slotDuration = 28ms，delay = 28ms × 基站序号
6.8M 模式：slotDuration = 10ms，delay = 10ms × 基站序号
```

**Tag 端的接收超时**：

```c
// instance_tag.c:523
dwt_setrxtimeout((uint16)inst->fwto4RespFrame_sy);  // 超时时间覆盖所有基站的 Response
inst->remainingRespToRx = MAX_ANCHOR_LIST_SIZE;       // 期望收到 4 个
```

如果某个基站的 Response 丢失（超时），Tag 会跳过它继续等下一个：

```c
// tag_rx_reenable() 中
if (inst->remainingRespToRx > 0) {
    // 还有基站没收到，重新开启接收机
    tag_enable_rx(next_expected_time);
} else {
    // 收齐了或超时了，准备发 Final
    return DWT_SIG_DW_IDLE;
}
```

---

#### 十一、ToF → 距离：instance_calculate_rangefromTOF()

基站计算出 ToF 后，需要转换为距离（米）。这个函数在 `instance_common.c:72` 中：

```c
int instance_calculate_rangefromTOF(int idx, uint32 tofx)
{
    double distance;
    int32 tofi = (int32)tofx;  // 转为有符号数（处理负值）

    // ToF 转秒：tof_seconds = tof × DWT_TIME_UNITS
    // DWT_TIME_UNITS ≈ 15.65ps = 15.65e-12 秒
    double tof = (double)tofi * DWT_TIME_UNITS;

    // 距离 = ToF × 光速
    distance = tof * SPEED_OF_LIGHT;  // SPEED_OF_LIGHT = 299702547 m/s

    // 应用距离偏差校准（查表修正系统误差）
    // DW1000 在不同距离上有微小的系统误差，通过查表修正
    distance_to_correct = distance;
    distance = distance - dwt_getrangebias(inst->config.channelNumber, distance_to_correct, inst->config.pulseRepFreq);

    return (distance > 0) ? 1 : 0;  // 返回 1 表示有效
}
```

**`DWT_TIME_UNITS` 是什么？** DW1000 的时钟频率是 63.8976 GHz（1/15.65ps），所以每个时间单位对应 15.65 皮秒。

**距离偏差校准是什么？** DW1000 在不同距离上有微小的系统误差（几厘米），Decawave 在实验室中测量了这些误差并制成了查找表。校准后精度可以从 ±15cm 提升到 ±10cm。

---

#### 十二、天线延迟校准：为什么要加 ANT_DELAY？

即使 DS-TWR 消除了时钟偏差，还有一个误差来源：**信号从 DW1000 芯片到天线再到空中有固定延迟**。

```
DW1000 芯片 ──► 射频前端/PCB/天线 ──► 空中
                         │
                         └── 存在固定的系统延迟，需要写入天线延迟寄存器补偿
```

这里的延迟不是单纯“PCB 走线长度”造成的传播时间，而是 DW1000 射频链路、天线和参考设计共同形成的系统校准量。它的数值在 DW1000 时间单位里很大，如果完全不配置，会给测距带来很大的固定偏差。因此项目必须在初始化时设置 TX/RX antenna delay。

**校准方法**：在 `instance_calib.c` 中定义了默认天线延迟：

```c
const uint16 rfDelays[2] = {
    (uint16)((DWT_PRF_16M_RFDLY / 2.0f) * 1e-9f / DWT_TIME_UNITS),  // PRF 16M
    (uint16)((DWT_PRF_64M_RFDLY / 2.0f) * 1e-9f / DWT_TIME_UNITS)   // PRF 64M
};
```

`DWT_PRF_16M_RFDLY` 这类宏是 Decawave 参考设计给出的射频延迟校准量。代码会把它换算成 DW1000 时间单位，并在 `instance_config()` 中写入 TX/RX 天线延迟寄存器。

---

#### 十三、涉及的关键代码索引

| 概念 | 文件 | 函数/宏 | 作用 |
|------|------|---------|------|
| Tag 状态机 | `instance_tag.c` | `tag_app_run()` | 7 状态轮转 |
| Tag 接收回调 | `instance_tag.c` | `rx_ok_cb_tag()` | 收到 Response 后记录 T4 |
| 多基站调度 | `instance_tag.c` | `tag_rx_reenable()` | 收到 A0 后等 A1，收到 A1 后等 A2... |
| 超时处理 | `instance_tag.c` | `tag_process_rx_timeout()` | 部分收到也发 Final |
| 基站状态机 | `instance_anch.c` | `anch_app_run()` | 收 Poll → 发 Resp → 收 Final → 算 ToF |
| DS-TWR 公式 | `instance_anch.c` | `calc_tof()` | 4 个时间差交叉乘法 |
| ToF→距离 | `instance_common.c` | `instance_calculate_rangefromTOF()` | ToF × 光速 + 校准 |
| 天线延迟 | `instance_calib.c` | `rfDelays[]` | 默认天线延迟值 |
| 状态枚举 | `instance.h` | `TA_INIT ~ TA_TXRESPONSE_SENT_ARESPRX` | 所有状态定义 |
| 帧格式宏 | `instance.h` | `PTXT`, `FTXT`, `RRXT0`, `FCODE` | Final 消息中的字节偏移 |

---

#### 十四、知识点总结

| 知识点 | 用途 | 面试要点 |
|--------|------|---------|
| SS-TWR | 最简单的测距方式 | 时钟不同步导致误差大，工程中不可用 |
| DS-TWR | 消除时钟偏差的测距方式 | 用两次往返的交叉乘积消除偏差 |
| 4 个时间差 | Ra, Rb, Da, Db | 每个时间差的几何意义要能画出来 |
| DS-TWR 公式 | ToF = (Ra×Rb - Da×Db) / (Rb+Db+Ra+Da) | 能推导为什么能消除时钟偏差 |
| 40 位时间戳 | DW1000 硬件自动记录 | 精度 15.65ps，不受软件延迟影响 |
| 延迟发送 | Final 在精确时间点发出 | 基站需要 T5 来计算 Da |
| 时隙调度 | 4 个基站依次发 Response | 避免信号冲突，每个基站有分配的时间窗口 |
| 天线延迟 | 射频链路、PCB、天线共同造成的固定系统延迟 | 不校准会产生明显的固定距离偏差 |
| 距离校准 | 查表修正系统误差 | 提升精度从 ±15cm 到 ±10cm |

---

#### 十五、设计亮点

1. **硬件自动打时间戳**：时间戳由 DW1000 射频芯片在发送/接收的瞬间自动锁存，精度达到 15.65 皮秒，完全不受 STM32 软件延迟影响
2. **DS-TWR 消除时钟偏差**：不需要 Tag 和 Anchor 的时钟同步，只要偏差稳定就能算出精确 ToF
3. **Final 携带所有时间戳**：Tag 把所有基站需要的信息打包在 Final 消息中，基站只需读取就能算 ToF，无需额外通信
4. **时隙调度避免冲突**：4 个基站按固定延迟依次发送 Response，不会互相干扰
5. **部分有效也能用**：即使某个基站的 Response 丢失，其他基站的结果仍然有效
6. **延迟发送保证精度**：Final 帧在精确计算的时间点发出，确保 Da 的计算准确
7. **天线延迟硬件补偿**：在 DW1000 寄存器中设置天线延迟值，硬件自动补偿，软件无需处理

---

### Q3: 三边定位算法（trilateration.c）—— 从"三个圆的交点"到"精确坐标"

**原问题**：三边定位算法（trilateration.c）。我需要非常的详细的答案，以通俗的话语去写，最好带点比喻且需要结合项目代码。

**回答**：

#### 一、用"荒岛求生"理解三边定位

想象你被困在一个荒岛上，不知道自己在哪里。但你有一个收音机，能收到 3 个广播塔的信号，每个信号告诉你"你距离我 XX 公里"。

> **广播塔 A 说：你距离我 3 公里。**
> **广播塔 B 说：你距离我 4 公里。**
> **广播塔 C 说：你距离我 5 公里。**

如果你有一张地图，你可以在地图上：
- 以 A 为圆心、3 公里为半径画一个圆
- 以 B 为圆心、4 公里为半径画一个圆
- 以 C 为圆心、5 公里为半径画一个圆

**三个圆的交点，就是你所在的位置！**

```
        B (广播塔)
        ╱╲
       ╱  ╲
      ╱    ╲
     ╱  ★   ╲    ★ = 你（三个圆的交点）
    ╱   你    ╲
   A ───────── C
```

这就是 **三边定位（Trilateration）** 的全部数学原理。项目中的 `trilateration.c` 做的就是这件事——只不过"广播塔"变成了"UWB 基站"，"公里"变成了"米"，"收音机信号"变成了"UWB 测距"。

---

#### 二、从二维到三维：球面交点

在荒岛的例子中，我们假设所有东西都在一个平面上（二维）。但实际上，UWB 基站和标签可能在不同的高度（三维）。所以更准确的模型是：

> **每个基站定义一个球面（不是圆），标签在球面的交点上。**

```
3 个球面的交集：
  - 两个球面相交 → 一个圆
  - 三个球面相交 → 最多两个点
  - 四个球面相交 → 最多一个点（唯一解）
```

**为什么 3 个球只给两个点？** 想象两个气球相交，交线是一个圆。第三个气球和这个圆相交，最多交于两个点（圆的上方和下方各一个）。

**为什么需要第 4 个基站？** 因为 3 个球给出两个候选解（一个在"上方"，一个在"下方"），我们需要第 4 个球来"打破对称性"，选出正确的那个。

---

#### 三、核心思路：建立局部坐标系简化计算

直接在世界坐标系中解球面方程很复杂。算法的巧妙之处在于：**先建立一个以 p1 为原点的局部坐标系，在局部坐标系中解方程，再转回世界坐标系。**

比喻：你要在一张很大的地图上找一个点，但地图太大了计算很麻烦。于是你把地图裁剪一下，把 p1 放在左下角（原点），这样计算就简单多了。

**建立局部坐标系的步骤**：

```
世界坐标系：              局部坐标系（以 p1 为原点）：
     y                        ey (新 y 轴)
     │                        │
     │   p3                   │   p3
     │  ╱                     │  ╱
     │ ╱                      │ ╱
     │╱                       │╱
p1 ──┼── x            p1 ────┼──── ex (新 x 轴，指向 p2)
     │                        │
     │   p2                   │   p2

ex = (p2 - p1) / |p2 - p1|   → 指向 p2 的单位向量（新 x 轴）
ey = 去掉 p3 在 ex 方向投影后得到的垂直单位向量 → 在 p1-p2-p3 平面内
ez = ex × ey                  → 垂直于平面的法向量（新 z 轴）
```

在代码中（`trilateration.c` 的 `trilateration()` 函数）：

```c
// ex = (p2 - p1) / |p2 - p1|  → 指向 p2 的单位向量
ex = vdiff(p2, p1);           // 向量 p1→p2
h = vnorm(ex);                // |p1→p2| 的长度
ex = vdiv(ex, h);             // 归一化为单位向量

// t1 = p3 - p1，用于计算 p3 在新坐标系里的位置
t1 = vdiff(p3, p1);
i = dot(ex, t1);              // i = p3 在 ex 方向上的投影长度

// ey = (p3-p1) 去掉 ex 方向投影后剩下的垂直分量，再归一化
t2 = vmul(ex, i);             // t2 = p3-p1 在 ex 方向上的投影
ey = vdiff(t1, t2);           // ey = (p3-p1) - 投影 = 垂直分量
t = vnorm(ey);
ey = vdiv(ey, t);             // 归一化
j = dot(ey, t1);              // j = p3 在 ey 方向上的投影长度

// ez = ex × ey  → 垂直于 p1-p2-p3 平面的法向量
ez = cross(ex, ey);
```

> 这里容易写错：`ex` 应该由 `p2 - p1` 得到，而不是 `p3 - p1`。如果把 `ex` 直接取成 `p3 - p1`，再用 `p3 - p1` 去求垂直分量，`ey` 会退化为零向量，后面的三边定位公式就无法成立。

---

#### 四、核心公式：在局部坐标系中求交点

建立局部坐标系后，三个球的交点问题变成了一个简单的代数问题。

**已知**（在局部坐标系中）：
- p1 在原点 (0, 0, 0)
- p2 在 (h, 0, 0)（h = |p2-p1|）
- p3 在 (i, j, 0)（i = p3 在 ex 上的投影，j = p3 在 ey 上的投影）
- r1, r2, r3 是到三个基站的距离

**求解**：找一个点 (x, y, z) 使得到 p1、p2、p3 的距离分别是 r1、r2、r3。

**方程组**：

```
x² + y² + z² = r1²           ... (1) 到 p1 的距离
(x-h)² + y² + z² = r2²       ... (2) 到 p2 的距离
(x-i)² + (y-j)² + z² = r3²   ... (3) 到 p3 的距离
```

**解法**：

**(1) - (2)**：消去 y² 和 z²：

```
x² - (x-h)² = r1² - r2²
x² - x² + 2hx - h² = r1² - r2²
2hx = r1² - r2² + h²
x = (r1² - r2²) / (2h) + h/2
```

**(1) - (3)**：消去 z²，代入 x：

```
x² - (x-i)² + y² - (y-j)² = r1² - r3²
2ix - i² + 2jy - j² = r1² - r3²
y = (r1² - r3² + i²) / (2j) + j/2 - x*i/j
```

**代入 (1) 求 z**：

```
z² = r1² - x² - y²
z = ±sqrt(r1² - x² - y²)
```

**z 有两个值（正和负），对应两个候选解**——一个在 p1-p2-p3 平面的"上方"，一个在"下方"。

在代码中（`trilateration.c:346`）：

```c
// 核心公式
x = (r1*r1 - r2*r2) / (2*h) + h / 2;
y = (r1*r1 - r3*r3 + i*i) / (2*j) + j / 2 - x * i / j;
z = r1*r1 - x*x - y*y;

if (z < -maxzero) {
    return ERR_TRIL_SQRTNEGNUMB;  // 负数开方，无解（球面不相交）
} else if (z > 0.0)
    z = sqrt(z);                   // 两个解
else
    z = 0.0;                       // 恰好一个解（球面相切）

// 转回世界坐标系
t2 = vsum(p1, vmul(ex, x));       // p1 + x*ex
t2 = vsum(t2, vmul(ey, y));       // + y*ey
*result1 = vsum(t2, vmul(ez, z)); // + z*ez  → 候选解 1
*result2 = vsum(t2, vmul(ez, -z)); // - z*ez → 候选解 2
```

**一句话总结**：在局部坐标系中，x 和 y 由前两个球唯一确定，z 由第三个球确定（正负各一个解），然后转回世界坐标。

---

#### 五、第 4 个球的作用：打破对称性

3 个球给出两个候选解（result1 和 result2），第 4 个球的作用是**选出正确那个**。

```
              p4 (第 4 个基站)
              ╱╲
             ╱  ╲
            ╱    ╲
           ╱      ╲
    result1 ★───────★ result2
           （两个候选解）

    result1 到 p4 的距离 = d1
    result2 到 p4 的距离 = d2

    如果 d1 更接近 r4 → 选 result1
    如果 d2 更接近 r4 → 选 result2
```

在代码中（`trilateration.c:411`）：

```c
// 计算两个候选解到 p4 的距离
t3 = vdiff(*result1, p4);
i = vnorm(t3);                    // result1 到 p4 的距离
t3 = vdiff(*result2, p4);
h = vnorm(t3);                    // result2 到 p4 的距离

// 选距离更接近 r4 的那个
if (i > h) {
    *best_solution = *result1;    // result1 更近
} else {
    *best_solution = *result2;    // result2 更近
}
```

但实际中，由于 UWB 测距有误差，两个候选解到 p4 的距离可能都不严格等于 r4。这时候算法会做**误差修正**：在 result1-result2 连线上找一个点，使得到 p4 的距离最接近 r4。

```c
// sphereline() 求 result1-result2 连线与第 4 个球的交点
result = sphereline(*result1, *result2, p4, rr4, &mu1, &mu2);
```

---

#### 六、sphereline()：线段与球面的交点

`sphereline()` 是一个辅助函数，用于求**一条线段与一个球面的交点**。

**数学原理**：

线段的参数方程：`P = p1 + mu × (p2 - p1)`，mu ∈ [0,1]

球面方程：`|P - sc|² = r²`

联立得一元二次方程：`a×mu² + b×mu + c = 0`

用求根公式解出 mu1 和 mu2。

在代码中（`trilateration.c:176`）：

```c
int sphereline(const vec3d p1, const vec3d p2, const vec3d sc, double r,
               double *const mu1, double *const mu2)
{
    vec3d dp = vdiff(p2, p1);  // 线段方向向量

    // 一元二次方程的系数
    a = dp.x*dp.x + dp.y*dp.y + dp.z*dp.z;  // |dp|²
    b = 2 * (dp.x*(p1.x-sc.x) + dp.y*(p1.y-sc.y) + dp.z*(p1.z-sc.z));
    c = |sc|² + |p1|² - 2*(sc·p1) - r²;

    // 判别式
    bb4ac = b*b - 4*a*c;

    if (fabs(a) == 0 || bb4ac < 0) {
        return -1;  // 无交点（线段退化或球面不相交）
    }

    // 求根公式
    *mu1 = (-b + sqrt(bb4ac)) / (2*a);
    *mu2 = (-b - sqrt(bb4ac)) / (2*a);
    return 0;
}
```

**mu 的含义**：
- mu = 0 → 交点在线段起点 p1
- mu = 1 → 交点在线段终点 p2
- 0 < mu < 1 → 交点在线段内部
- mu < 0 或 mu > 1 → 交点在线段延长线上

---

#### 七、容错机制：扩大半径重试

UWB 测距有误差（±10cm），可能导致球面不严格相交（数学上无解）。算法的容错策略是：**逐步扩大半径重试，最多扩大 10 次，每次 +0.1m**。

```
第 1 次：用原始半径计算 → 无解
第 2 次：半径 +0.1m → 无解
第 3 次：半径 +0.2m → 无解
...
第 10 次：半径 +0.9m → 有解！使用这个结果
```

在代码中（`trilateration.c:592`）：

```c
do {
    result = trilateration(&o1, &o2, &solution,
                           p1, ovr_r1, p2, ovr_r2, p3, ovr_r3, p4, ovr_r4, MAXZERO);

    switch (result) {
        case TRIL_3SPHERES:
        case TRIL_4SPHERES:
            success = 1;  // 成功！
            break;

        case ERR_TRIL_CONCENTRIC:
            concentric = 1;  // 同心，无法定位
            break;

        default:  // 其他错误（无交点等）
            ovr_r1 += 0.10;  // 扩大半径
            ovr_r2 += 0.10;
            ovr_r3 += 0.10;
            ovr_r4 += 0.10;
            overlook_count++;
            break;
    }
} while (!success && (overlook_count <= CM_ERR_ADDED) && !concentric);
```

**为什么是 +0.1m？** 这是一个经验值。UWB 的典型测距误差是 ±10cm，扩大 0.1m 刚好覆盖一个标准差。最多扩大 10 次 = 1 米，超过这个范围说明测距已经严重失真，放弃定位。

---

#### 八、GDOP：评估基站布局质量

**GDOP（Geometric Dilution of Precision，几何精度因子）** 是一个评估"基站几何分布对定位精度影响"的指标。

**比喻**：如果你站在三个广播塔的正中间，三个方向的信号交叉角度很大，定位很精确。但如果你站在三个广播塔的连线上，信号几乎从同一个方向来，定位就很不精确。

```
好布局（GDOP 小）：           差布局（GDOP 大）：

    B                              A ──── B ──── C
   ╱ ╲                                    │
  ╱   ╲                                   │ 你站在这条线上
 ╱  ★  ╲                                  ★
A ───── C                         三个基站几乎共线
```

在代码中（`trilateration.c:134`）：

```c
double gdoprate(const vec3d tag, const vec3d p1, const vec3d p2, const vec3d p3)
{
    // 计算标签到三个基站的单位方向向量
    ex = vdiff(p1, tag);
    t1 = vdiv(ex, vnorm(ex));  // 标签→p1 的单位向量

    ex = vdiff(p2, tag);
    t2 = vdiv(ex, vnorm(ex));  // 标签→p2 的单位向量

    ex = vdiff(p3, tag);
    t3 = vdiv(ex, vnorm(ex));  // 标签→p3 的单位向量

    // 计算任意两个方向向量的点积（夹角的余弦值）
    gdop1 = fabs(dot(t1, t2));  // p1-p2 夹角
    gdop2 = fabs(dot(t2, t3));  // p2-p3 夹角
    gdop3 = fabs(dot(t3, t1));  // p3-p1 夹角

    // 返回最大值（最差的那个夹角）
    result = max(gdop1, gdop2, gdop3);
    return result;  // 0~1，越小越好
}
```

**为什么点积越小越好？** 点积 = cos(夹角)。当两个方向垂直时，cos(90°) = 0，定位最精确。当两个方向平行时，cos(0°) = 1，定位最不精确。

---

#### 九、deca_3dlocate()：组合优化 + 容错

`deca_3dlocate()` 是 `trilateration()` 的封装，增加了两个关键能力：

**1. 尝试不同的基站组合**

4 个基站中，每个都可以作为"第 4 个球"（用来打破对称性）。算法轮流尝试每种组合，选 GDOP 最小的：

```
组合 1：p1, p2, p3 为主，p4 为第 4 球 → 计算 GDOP
组合 2：p2, p3, p4 为主，p1 为第 4 球 → 计算 GDOP
组合 3：p3, p4, p1 为主，p2 为第 4 球 → 计算 GDOP
组合 4：p4, p1, p2 为主，p3 为第 4 球 → 计算 GDOP

选 GDOP 最小的组合作为最终结果
```

在代码中（`trilateration.c:667`）：

```c
// 轮换基站顺序：p1→p2→p3→p4→p1
ptemp = p1; p1 = p2; p2 = p3; p3 = p4; p4 = ptemp;
rtemp = r1; r1 = r2; r2 = r3; r3 = r4; r4 = rtemp;
combination_counter--;
```

**2. 容错重试**

每次尝试中，如果球面无交点，逐步扩大半径重试（最多 10 次）。

**3. GDOP 比较选最优**

```c
gdoprate_compare1 = gdoprate(solution, p1, p2, p3);

if (gdoprate_compare1 <= gdoprate_compare2) {
    // 这个组合更好，更新最佳结果
    *best_solution = solution;
    *best_gdoprate = gdoprate_compare1;
    gdoprate_compare2 = gdoprate_compare1;
}
```

---

#### 十、GetLocation()：入口函数

`GetLocation()` 是整个三边定位的入口，被 `dw_main.c` 调用。

```c
// trilateration.c:719
int GetLocation(vec3d *best_solution, int use4thAnchor,
                vec3d *anchorArray, int *distanceArray)
{
    vec3d p1, p2, p3, p4;
    double r1, r2, r3, r4;

    if (use4thAnchor == 0)  // 3 基站模式
    {
        // 根据哪个基站无效，选择剩余 3 个
        if (distanceArray[3] < 0)  // A3 无效，用 A0/A1/A2
        {
            p1 = anchorArray[0]; r1 = distanceArray[0] / 1000.0;  // mm → m
            p2 = anchorArray[1]; r2 = distanceArray[1] / 1000.0;
            p3 = anchorArray[2]; r3 = distanceArray[2] / 1000.0;
            p4 = p1;             r4 = r1;  // p4 设为 p1（无效的第 4 球）
        }
        else if (distanceArray[0] < 0)  // A0 无效，用 A1/A2/A3
        { ... }
        // ... 其他情况类似
    }
    else  // 4 基站模式
    {
        p1 = anchorArray[0]; r1 = distanceArray[0] / 1000.0;
        p2 = anchorArray[1]; r2 = distanceArray[1] / 1000.0;
        p3 = anchorArray[2]; r3 = distanceArray[2] / 1000.0;
        p4 = anchorArray[3]; r4 = distanceArray[3] / 1000.0;
    }

    result = deca_3dlocate(&o1, &o2, best_solution, ...);

    // 选择 z 坐标更小的那个解（假设标签在基站下方）
    if (o1.z <= o2.z) best_solution->z = o1.z;
    else              best_solution->z = o2.z;
}
```

**为什么选 z 更小的解？** 在油罐场景中，基站安装在油罐顶部，标签（小车）在底部。所以标签的 z 坐标一定小于基站的 z 坐标。

**距离单位转换**：`distanceArray` 中的距离是毫米（mm），算法中用米（m），所以要除以 1000。

---

#### 十一、dw_main.c 中的调用方式

在 `dw_main.c` 的主循环中，三边定位的调用方式：

```c
// dw_main.c:416
vec3d anchorArray[4];
vec3d report = {0};

// 4 个基站的坐标（硬编码，单位：米）
anchorArray[0].x = 0; anchorArray[0].y = 0; anchorArray[0].z = 0;  // A0 在原点
anchorArray[1].x = 2; anchorArray[1].y = 0; anchorArray[1].z = 0;  // A1 在 (2,0)
anchorArray[2].x = 2; anchorArray[2].y = 2; anchorArray[2].z = 0;  // A2 在 (2,2)
anchorArray[3].x = 0; anchorArray[3].y = 2; anchorArray[3].z = 0;  // A3 在 (0,2)

// 距离数组（来自 UWB 测距，单位：mm）
Range_deca[0] = ANC_DIST[0];  // 到 A0 的距离
Range_deca[1] = ANC_DIST[1];  // 到 A1 的距离
Range_deca[2] = ANC_DIST[2];  // 到 A2 的距离
Range_deca[3] = ANC_DIST[3];  // 到 A3 的距离

if (valid >= 0x07)  // 代码原写法：尝试判断“至少 3 个基站有效”
{
    if (valid == 0x0f)  // 4 个都有效
        result = GetLocation(&report, 1, &anchorArray[0], &Range_deca[0]);
    else                // 只有 3 个有效
        result = GetLocation(&report, 0, &anchorArray[0], &Range_deca[0]);
}

// report.x 和 report.y 就是标签的坐标（米）
```

**这里要特别注意 `valid` 的含义**：`valid` 是 4 个基站有效性的位掩码，bit0~bit3 分别表示 A0~A3 是否有效。当前代码用 `valid >= 0x07` 近似判断“至少 3 个基站有效”，但严格来说这不是最严谨的写法；例如 `0x08` 只表示 A3 有效，却也大于 `0x07`。更可靠的写法应该统计有效 bit 数量，或只允许 `0x07/0x0B/0x0D/0x0E/0x0F` 这些至少 3 个 bit 为 1 的组合。

**基站布局**：

```
(0,2) A3 ─────────── A2 (2,2)
       │              │
       │              │
       │    油罐      │
       │    内部      │
       │              │
(0,0) A0 ─────────── A1 (2,0)

基站坐标是硬编码的，单位：米
实际项目中需要根据现场测量调整
```

---

#### 十二、错误处理：当定位失败时

算法定义了 5 种错误码：

| 错误码 | 含义 | 原因 | 处理 |
|--------|------|------|------|
| ERR_TRIL_CONCENTRIC (-1) | 两个球同心 | 两个基站坐标相同 | 检查基站配置 |
| ERR_TRIL_COLINEAR_2SOLUTIONS (-2) | 三个球共线 | 三个基站在一条线上 | 调整基站布局 |
| ERR_TRIL_SQRTNEGNUMB (-3) | 开方负数 | 球面不相交（测距误差大） | 扩大半径重试 |
| ERR_TRIL_NOINTERSECTION_SPHERE4 (-4) | 第 4 球无交点 | 第 4 个距离严重偏差 | 用前 3 个球的结果 |
| ERR_TRIL_NEEDMORESPHERE (-5) | 需要更多球 | 信息不足 | 增加基站数量 |

在 `deca_3dlocate()` 中，如果球面无交点，会逐步扩大半径重试（最多 10 次，每次 +0.1m）。如果所有组合都失败，返回 -1。

```c
// trilateration.c:697
if (trilateration_errcounter >= 4)
    return -1;  // 所有 4 种组合都失败
else
    return trilateration_mode34;  // 成功，返回使用的球数（3 或 4）
```

---

#### 十三、知识点总结

| 知识点 | 用途 | 面试要点 |
|--------|------|---------|
| 三边定位 | 由距离算坐标 | 3 个圆求交点，4 个圆给出唯一解 |
| 局部坐标系 | 简化球面方程求解 | 以 p1 为原点，ex 指向 p2，p3 用来确定 ey |
| 球面交点公式 | x, y, z 的代数解 | 从三个方程消元得到 |
| 两个候选解 | 3 个球交于两点 | z 的正负对应平面上方和下方 |
| 第 4 球消歧 | 从两个解中选一个 | 选距离更接近 r4 的那个 |
| GDOP | 评估基站布局质量 | 点积越小，夹角越大，精度越高 |
| 容错扩大半径 | 应对 UWB 测距误差 | 每次 +0.1m，最多 10 次 |
| 组合优化 | 4 种基站排列选最优 | GDOP 最小的组合 |
| sphereline | 线段与球面交点 | 一元二次方程求根 |
| z 坐标消歧 | 假设标签在基站下方 | 选 z 更小的解 |

---

#### 十四、设计亮点

1. **局部坐标系简化计算**：不直接在世界坐标系中解方程，而是先建立局部坐标系，计算完再转回去，大大简化了数学推导
2. **容错扩大半径**：UWB 测距有误差，球面可能不严格相交。逐步扩大半径重试，让算法在有噪声时仍能工作
3. **GDOP 评估选最优**：4 个基站有 4 种组合方式，用 GDOP 选出几何布局最好的组合
4. **3 基站/4 基站自适应**：即使只有 3 个基站有效也能定位（精度略低），系统自动适配
5. **z 坐标消歧**：利用"标签在基站下方"的物理约束，从两个候选解中选出正确那个
6. **向量运算工具函数**：vdiff/vsum/vmul/vdiv/vnorm/dot/cross 封装了所有向量运算，代码可读性好
7. **错误码体系**：5 种错误码覆盖了所有失败场景，便于调试和排查

---

### Q4: 卡尔曼滤波（kalman.c）

#### 原问题

UWB 测距数据中的噪声是如何处理的？卡尔曼滤波在这个项目中是怎么实现的？为什么需要滤波？

---

#### 一、先讲一个故事：老船长估位置

想象你是一个老船长，在大雾天里航行，看不见陆地。你怎么知道自己在哪？

**方法 1：纯靠猜（预测）**
> "我上次在 A 点，航向东北，速度 10 节，过了 1 小时，我应该在 B 点附近。"

**方法 2：纯靠测量（观测）**
> 船上的雷达显示我在 C 点。但雷达有误差，可能偏几百米。

**老船长的智慧：两者结合！**
> "我猜我在 B 点，雷达说我在 C 点。雷达不太准，但也不是完全瞎说。我就在 B 和 C 之间找个位置吧——如果我对自己猜的比较有信心，就靠近 B；如果雷达比较准，就靠近 C。"

**这就是卡尔曼滤波的核心思想！**

| 概念 | 船长比喻 | UWB 项目对应 |
|------|---------|-------------|
| **预测值** | 根据航向和速度推算的位置 | 上次滤波输出的距离值 |
| **观测值** | 雷达显示的位置 | 本次 UWB 测量的距离 |
| **卡尔曼增益 K** | "信自己还是信雷达"的比例 | 由 Q 和 R 自动计算 |
| **最优估计** | 最终判断的位置 | 滤波输出的平滑距离 |
| **过程噪声 Q** | "我猜的有多准" | 距离变化的不确定性 |
| **观测噪声 R** | "雷达有多准" | UWB 测量的误差 |

---

#### 二、为什么 UWB 测距需要滤波？

UWB 测距虽然精度可达厘米级，但原始数据仍然有噪声：

```
原始 UWB 测距值（示意）：

距离(m)
  3.5 |          *           *
  3.3 |    *           *
  3.1 |  *   *   *   *   *   *   *
  3.0 |-------------------------------  真实距离 = 3.1m
  2.9 |    *       *       *
  2.7 |              *
      +---+---+---+---+---+---+---+--→ 时间
        t1  t2  t3  t4  t5  t6  t7

问题：原始值在 2.7~3.5m 之间跳动，直接用会导致定位抖动！
```

**噪声来源：**

| 来源 | 说明 | 影响 |
|------|------|------|
| **多径效应** | 信号被墙壁、地面反射后叠加 | 距离偏大（信号走弯路） |
| **NLOS（非视距）** | 信号被障碍物遮挡 | 距离偏大或丢包 |
| **时钟抖动** | DW1000 内部时钟的微小波动 | 随机噪声 |
| **天线延迟变化** | 温度变化导致天线延迟漂移 | 缓慢漂移 |
| **电磁干扰** | 环境中的其他无线信号 | 偶发跳变 |

**如果没有滤波会怎样？**
- 三边定位的输入距离跳动 → 算出的 (x,y) 坐标抖动 → 小车左右摇摆
- 极端情况下，一个基站的距离突然跳变 → 定位结果瞬间偏移几米 → 小车猛打方向

---

#### 三、卡尔曼滤波的核心公式（白话版）

卡尔曼滤波每一步只做两件事：**先猜，再修**。

```
┌─────────────────────────────────────────────────────────┐
│                    卡尔曼滤波一步                         │
│                                                          │
│  第一步：预测（猜）                                       │
│  ┌─────────────────────────────────────────────┐        │
│  │  预测值 x_mid = 上次的最优估计（假设没变）     │        │
│  │  预测不确定性 p_mid = 上次不确定性 + Q         │        │
│  └─────────────────────────────────────────────┘        │
│                          ↓                               │
│  第二步：更新（修）                                       │
│  ┌─────────────────────────────────────────────┐        │
│  │  卡尔曼增益 K = p_mid / (p_mid + R)          │        │
│  │  最优估计 x_now = x_mid + K × (测量值 - x_mid)│       │
│  │  新不确定性 p_now = (1 - K) × p_mid           │        │
│  └─────────────────────────────────────────────┘        │
│                          ↓                               │
│  输出：x_now（滤波后的平滑值）                             │
└─────────────────────────────────────────────────────────┘
```

**用白话翻译每一步：**

| 公式 | 白话翻译 |
|------|---------|
| `x_mid = x_last` | "我猜这次距离跟上次一样" |
| `p_mid = p_last + Q` | "但过了这么久，我不太确定了，信心下降一点" |
| `K = p_mid / (p_mid + R)` | "到底信自己还是信测量？看谁更靠谱" |
| `x_now = x_mid + K × (测量值 - x_mid)` | "在猜的基础上，按比例修正" |
| `p_now = (1 - K) × p_mid` | "修正后，信心更新一下" |

---

#### 四、卡尔曼增益 K 的物理意义

K 是整个滤波器的"灵魂"，它决定了**信预测还是信测量**。

```
K 的取值范围：0 ~ 1

K ≈ 0：完全相信预测值（忽略测量）
K ≈ 1：完全相信测量值（忽略预测）

         K
    1.0 |                    *
        |                 *
        |              *
    0.5 |           *
        |        *
        |     *
    0.0 |__*________________________
        0    p_mid 小    p_mid 大

当 p_mid << R 时：K → 0，预测很准，测量很烂 → 滤波强
当 p_mid >> R 时：K → 1，预测不准，测量很准 → 跟踪快
```

**实际例子：**

| 场景 | p_mid | R | K | 行为 |
|------|-------|---|---|------|
| 系统刚启动，不确定性大 | 大 | 0.542 | ≈1 | 主要信测量，快速收敛 |
| 滤波稳定后，距离不变 | 小 | 0.542 | ≈0.1 | 主要信预测，强滤波 |
| 小车突然加速，距离变化大 | 中 | 0.542 | ≈0.5 | 折中，适度跟踪 |

---

#### 五、Q 和 R 参数的物理意义

```c
const float Q = 0.018;  // 过程噪声
const float R = 0.542;  // 观测噪声
```

**Q = 0.018（过程噪声协方差）**

> "两次测量之间，距离能变多少？"

- Q 小 → "距离基本不变" → 滤波器更相信预测，滤波强，但响应慢
- Q 大 → "距离可能变化很大" → 滤波器更相信测量，响应快，但滤波弱

**R = 0.542（观测噪声协方差）**

> "UWB 测量有多不准？"

- R 小 → "UWB 很准" → 滤波器更相信测量
- R 大 → "UWB 噪声大" → 滤波器更相信预测，强滤波

**Q/R 比值决定滤波行为：**

| Q/R 比值 | 含义 | 效果 |
|----------|------|------|
| Q/R 小（如本项目） | "模型可靠，测量不准" | 强滤波，输出平滑，但对真实变化响应慢 |
| Q/R 大 | "模型不可靠，测量准" | 弱滤波，响应快，但输出有噪声 |
| Q/R = 1 | "模型和测量同等可靠" | 折中 |

**本项目的 Q=0.018, R=0.542 → Q/R ≈ 0.033，属于强滤波。**

这说明项目认为：
1. 小车移动速度不快（距离变化缓慢）
2. UWB 测距噪声较大，需要强力平滑

---

#### 六、代码逐行解析

##### 6.1 滤波器状态数组

```c
float kalman[MAX_ANCHOR_LIST_SIZE][MAX_TAG_LIST_SIZE][2] = {0};
```

这是一个三维数组，存储每个"基站-标签"对的滤波状态：

```
kalman[基站编号][标签编号][状态]

状态 [0] = x_last：上次的最优估计值（滤波输出）
状态 [1] = p_last：上次的估计误差协方差（不确定性）

例如：kalman[2][0][0] = 基站2到标签0的上次滤波输出
     kalman[2][0][1] = 基站2到标签0的上次不确定性
```

**为什么需要三维数组？**

因为每个基站到每个标签的距离是独立的！
- 基站 0 到标签 0 的距离 = 3.1m
- 基站 1 到标签 0 的距离 = 2.5m
- 基站 2 到标签 0 的距离 = 4.2m

这三个距离的噪声特性可能不同（比如基站 2 被遮挡，噪声更大），所以需要各自维护一套滤波状态。

```
kalman 数组结构：

        标签0   标签1   标签2  ...
基站0  [x,p]   [x,p]   [x,p]
基站1  [x,p]   [x,p]   [x,p]
基站2  [x,p]   [x,p]   [x,p]
基站3  [x,p]   [x,p]   [x,p]
  ...
```

##### 6.2 初始化函数

```c
void kalman_filter_Init(void)
{
    for (int j = 0; j < MAX_ANCHOR_LIST_SIZE; j++)
    {
        for (int i = 0; i < MAX_TAG_LIST_SIZE; i++)
        {
            kalman[j][i][1] = 0.02; // 初始协方差
        }
    }
}
```

**白话翻译：**
> "系统启动时，我对所有基站-标签对的距离都一无所知，但我觉得大概有 0.02 的不确定性。注意我没有设 x_last（默认为 0），因为第一次测量会直接覆盖它。"

**为什么初始协方差是 0.02？**

- 如果设太大（如 100）：K 会很大，前几次测量几乎直接通过，滤波器需要更多次迭代才能收敛
- 如果设太小（如 0.001）：K 会很小，前几次测量被严重忽略，滤波器响应慢
- 0.02 是一个经验值，让滤波器在 5~10 次测量后就能稳定

##### 6.3 滤波函数

```c
float kalman_filter(int kalman_val, int anc_num, int tag_num)
{
    float kg;      // 卡尔曼增益 K
    float x_mid;   // 预测值
    float x_now;   // 本次最优估计（输出）
    float p_mid;   // 预测协方差
    float p_now;   // 本次协方差

    // ===== 第一步：预测 =====
    x_mid = kalman[anc_num][tag_num][0];           // 预测值 = 上次最优估计
    p_mid = kalman[anc_num][tag_num][1] + Q;       // 预测不确定性 = 上次 + Q

    // ===== 第二步：更新 =====
    kg = p_mid / (p_mid + R);                      // 卡尔曼增益
    x_now = x_mid + kg * (kalman_val - x_mid);     // 最优估计
    p_now = (1 - kg) * p_mid;                      // 更新不确定性

    // ===== 第三步：保存 =====
    kalman[anc_num][tag_num][1] = p_now;           // 保存新协方差
    kalman[anc_num][tag_num][0] = x_now;           // 保存新状态

    return x_now;                                  // 返回滤波值
}
```

**逐行翻译：**

| 代码 | 白话翻译 | 数学含义 |
|------|---------|---------|
| `x_mid = kalman[anc_num][tag_num][0]` | "上次滤波结果是 X，我猜这次还是 X" | x̂⁻ₖ = x̂ₖ₋₁ |
| `p_mid = kalman[anc_num][tag_num][1] + Q` | "上次不确定性是 P，过了这么久，不确定性增加了 Q" | P⁻ₖ = Pₖ₋₁ + Q |
| `kg = p_mid / (p_mid + R)` | "到底信预测还是信测量？算一个比例" | Kₖ = P⁻ₖ / (P⁻ₖ + R) |
| `x_now = x_mid + kg * (kalman_val - x_mid)` | "在预测值基础上，按比例修正" | x̂ₖ = x̂⁻ₖ + Kₖ(zₖ - x̂⁻ₖ) |
| `p_now = (1 - kg) * p_mid` | "修正后，不确定性下降" | Pₖ = (1 - Kₖ)P⁻ₖ |
| `kalman[anc_num][tag_num][1] = p_now` | "记住这次的不确定性，下次用" | 状态保存 |
| `kalman[anc_num][tag_num][0] = x_now` | "记住这次的最优估计，下次用" | 状态保存 |

---

#### 七、在 dw_main.c 中的调用方式

```c
// dw_main.c 第 396~407 行

if (s1switch & SWS1_KAM_MODE)  // 拨码开关控制是否启用卡尔曼滤波
{
    // 基站 0 的距离 > 0 才滤波（-1 表示无效）
    if (ANC_DIST[0] > 0) {
        if (A0_count > 20)
            // 预热完成后：使用滤波输出覆盖原始距离
            ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);
        else
            // 预热阶段：只喂数据让滤波器更新内部状态，不改 ANC_DIST
            kalman_filter(ANC_DIST[0], 0, taddr);
    }
    // 基站 1、2、3 同理...
}
```

**关键设计细节：**

**1. 拨码开关控制**
```c
if (s1switch & SWS1_KAM_MODE)
```
- `SWS1_KAM_MODE` 是拨码开关的 bit7（按板子丝印通常可理解为第 8 位开关）
- 可以在硬件上开启/关闭卡尔曼滤波，方便调试
- 关闭时直接使用原始 UWB 距离，开启时使用滤波后的距离

**2. 无效距离过滤**
```c
if (ANC_DIST[0] > 0)
```
- `ANC_DIST[i] = -1` 表示该基站距离无效（测距失败）
- 无效值不送入滤波器，避免污染滤波状态

**3. 预热机制（设计意图：前若干次只更新内部状态）**
```c
if (A0_count > 20)
    ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);  // 使用输出
else
    kalman_filter(ANC_DIST[0], 0, taddr);  // 只喂数据，不用输出
```

**为什么需要预热？**

```
滤波器收敛过程：

误差
  大 |*
     | *
     |  *
     |   *  ← 前几次误差大（初始值不准）
     |    **
     |      ****______________  ← 10~20 次后收敛
  小 |
     +---+---+---+---+---+---+--→ 测量次数
         5   10  15  20  25

预热阶段：滤波器还在“学习”阶段，输出可能不准
         → 只喂数据让它收敛，不用输出值
预热完成：滤波器已经稳定
         → 使用滤波输出作为最终距离
```

> 代码审查提醒：这里依赖 `A0_count/A1_count/A2_count/A3_count` 递增。如果这些计数器没有在有效测距后递增，那么 `A0_count > 20` 永远不会成立，程序就不会把滤波输出写回 `ANC_DIST`。阅读或调试本项目时，应优先确认这一点。

**4. 每个基站独立滤波**
```c
kalman_filter(ANC_DIST[0], 0, taddr);  // 基站 0 用 kalman[0][taddr]
kalman_filter(ANC_DIST[1], 1, taddr);  // 基站 1 用 kalman[1][taddr]
kalman_filter(ANC_DIST[2], 2, taddr);  // 基站 2 用 kalman[2][taddr]
kalman_filter(ANC_DIST[3], 3, taddr);  // 基站 3 用 kalman[3][taddr]
```

每个基站有独立的滤波状态，互不干扰。这是因为：
- 基站 0 可能在空旷位置，测距稳定 → 滤波器 K 偏小
- 基站 3 可能被遮挡，测距噪声大 → 滤波器 K 偏大
- 独立滤波让每个基站的滤波器自动适应各自的噪声特性

---

#### 八、滤波效果可视化

```
基站 0 的距离滤波前后对比（示意）：

距离(mm)
 3200 |    *       *           *       *     ← 原始值（跳动大）
 3150 |  *   *   *   *   *   *   *   *   *
 3100 |--------------------------------------  真实距离 ≈ 3100mm
 3050 |  *               *
 3000 |          *
      +---+---+---+---+---+---+---+---+---+--→ 时间
        t1  t2  t3  t4  t5  t6  t7  t8  t9

滤波后：
 3200 |
 3150 |                    ·   ·   ·   ·    ← 滤波值（平滑）
 3100 |  ·   ·   ·   ·   ·                  ← 稳定在真实值附近
 3050 |    ·
 3000 |
      +---+---+---+---+---+---+---+---+---+--→ 时间
        t1  t2  t3  t4  t5  t6  t7  t8  t9

效果：
- 前几次：快速从初始值 0 收敛到真实值附近
- 稳定后：输出非常平滑，噪声被大幅抑制
- 突变时：如果距离真的变了（小车移动），滤波器会跟踪，但有几拍延迟
```

---

#### 九、卡尔曼滤波 vs 其他滤波方法

| 滤波方法 | 原理 | 优点 | 缺点 | 本项目是否使用 |
|---------|------|------|------|--------------|
| **移动平均** | 取最近 N 个值的平均 | 简单 | 延迟大，N 难选 | 否 |
| **中值滤波** | 取最近 N 个值的中位数 | 抗脉冲干扰 | 对连续噪声无效 | 否 |
| **低通滤波** | y += α × (x - y) | 简单 | α 难选，相位延迟 | 否（但 pose_estimator 用） |
| **卡尔曼滤波** | 预测+更新，自动加权 | 最优估计，自适应 | 需要 Q、R 参数 | **是（kalman.c）** |
| **扩展卡尔曼** | 非线性系统 | 适用范围广 | 复杂 | 否 |

**为什么选卡尔曼而不是简单平均？**

```
场景：小车从 3m 处突然加速移动

移动平均（N=5）：
  3.0 → 3.0 → 3.0 → 3.0 → 3.2 → 3.4 → 3.6  ← 延迟 5 拍才跟上

卡尔曼滤波：
  3.0 → 3.0 → 3.0 → 3.1 → 3.3 → 3.5 → 3.6  ← 延迟 2~3 拍

原因：卡尔曼的 K 会自适应增大，当发现"新息"（测量-预测）变大时，
      自动更信任测量值，加快跟踪。
```

---

#### 十、一维卡尔曼 vs 多维卡尔曼

本项目使用的是**一维卡尔曼滤波**，只处理标量距离值。

```
本项目：一维卡尔曼
┌─────────────────────────────────────┐
│  输入：单个距离值（标量）             │
│  状态：x（距离）                     │
│  输出：滤波后的距离                   │
│  每个基站独立一套滤波器               │
└─────────────────────────────────────┘

理论上可以：多维卡尔曼（EKF）
┌─────────────────────────────────────┐
│  输入：多个距离值（向量）             │
│  状态：x, y, z, vx, vy, vz          │
│  输出：滤波后的位姿和速度             │
│  所有基站联合估计                     │
└─────────────────────────────────────┘
```

**为什么本项目用一维就够了？**

1. **简单可靠**：一维卡尔曼公式简单，不容易出错
2. **独立性好**：每个基站的噪声特性不同，独立滤波更灵活
3. **计算量小**：STM32F4 的算力有限，一维计算快
4. **下游还有滤波**：`pose_estimator.c` 中对定位结果还有低通滤波

**什么时候需要多维卡尔曼？**
- 需要估计速度（不只是位置）
- 需要融合多个传感器（UWB + IMU + 编码器）
- 需要考虑运动模型（加速度、转弯）

---

#### 十一、实际调试技巧

**如何调整 Q 和 R？**

| 现象 | 原因 | 调整方法 |
|------|------|---------|
| 滤波输出太滞后 | Q 太小 | 增大 Q（如 0.05） |
| 滤波输出噪声大 | Q 太大或 R 太小 | 减小 Q 或增大 R |
| 收敛太慢 | 初始 p 太小 | 增大初始协方差（0.02 → 0.1） |
| 突变响应慢 | Q/R 比值太小 | 增大 Q 或减小 R |

**经验公式：**
```
Q ≈ (最大速度 × 采样周期)² / 2
R ≈ 测量噪声的标准差²

例如：
- 小车最大速度 0.5m/s，采样周期 0.1s → Q ≈ (0.5×0.1)²/2 ≈ 0.00125
- UWB 测距标准差 0.3m → R ≈ 0.3² = 0.09

本项目的 Q=0.018, R=0.542 对应：
- 最大速度 ≈ 0.6m/s（油罐内低速）
- 测距标准差 ≈ 0.74m（偏保守，可能是多径环境）
```

---

#### 十二、与其他模块的数据流关系

```
数据流：从 UWB 测距到小车运动

UWB 测距（原始值，有噪声）
    │
    ↓
┌─────────────────────────────────────────────┐
│  kalman_filter()  ← 本模块                   │
│  功能：平滑单个基站的距离噪声                   │
│  输入：ANC_DIST[i]（原始距离，mm）             │
│  输出：ANC_DIST[i]（滤波后距离，mm）           │
└─────────────────────────────────────────────┘
    │
    ↓
┌─────────────────────────────────────────────┐
│  GetLocation()（trilateration.c）             │
│  功能：从 4 个距离算出 (x, y) 坐标             │
│  输入：4 个滤波后的距离                        │
│  输出：标签坐标 (x, y, z)                     │
└─────────────────────────────────────────────┘
    │
    ↓  （通过 CAN 总线传到主控板）
┌─────────────────────────────────────────────┐
│  pose_estimator_process()（pose_estimator.c） │
│  功能：对坐标做低通滤波 + 跳变检测             │
│  输入：(x, y) 原始坐标                        │
│  输出：(x, y) 平滑坐标                        │
└─────────────────────────────────────────────┘
    │
    ↓
┌─────────────────────────────────────────────┐
│  navigator_process()（navigator.c）           │
│  功能：PID 导航，输出轮速                      │
└─────────────────────────────────────────────┘
    │
    ↓
  小车运动
```

**注意：本项目有两层滤波！**

| 层级 | 位置 | 滤波对象 | 方法 |
|------|------|---------|------|
| **第一层** | kalman.c | 单个基站距离 | 一维卡尔曼 |
| **第二层** | pose_estimator.c | 定位坐标 (x,y) | 低通滤波 + 跳变检测 |

第一层滤波在三边定位**之前**，消除单个基站的测距噪声。
第二层滤波在三边定位**之后**，消除定位结果的抖动和跳变。

---

#### 十三、知识点总结

| 知识点 | 说明 | 代码位置 |
|--------|------|---------|
| 卡尔曼滤波本质 | 预测+更新，自动加权平均 | `kalman.c:94-128` |
| 预测步 | x_mid = x_last, p_mid = p_last + Q | `kalman.c:104-107` |
| 更新步 | K = p/(p+R), x = x+K*(z-x), p = (1-K)*p | `kalman.c:113-121` |
| Q（过程噪声） | 0.018，表示距离变化缓慢 | `kalman.c:33` |
| R（观测噪声） | 0.542，表示 UWB 测距噪声大 | `kalman.c:40` |
| 三维状态数组 | 每个基站-标签对独立滤波 | `kalman.c:52` |
| 预热机制 | 设计意图是先喂数据再使用输出，但需确认计数器递增 | `dw_main.c` 中的 `A0_count` 等判断 |
| 拨码开关控制 | 可硬件开关滤波功能 | `dw_main.c:396` |
| 两层滤波 | 距离卡尔曼 + 坐标低通 | kalman.c + pose_estimator.c |

---

#### 十四、设计亮点

1. **三维状态数组设计**：每个基站-标签对维护独立的滤波状态，让滤波器能自动适应不同基站的噪声特性，避免"一刀切"
2. **拨码开关控制**：通过 `SWS1_KAM_MODE` 可以在硬件上开关滤波，方便对比滤波前后的效果，是很好的调试手段
3. **预热思路**：先只喂数据不用输出，让滤波器充分收敛后再使用；但当前代码还需要确认 `A0_count/A1_count/A2_count/A3_count` 是否真的递增
4. **无效值过滤**：`ANC_DIST[i] > 0` 检查避免无效距离污染滤波状态
5. **强滤波策略**：Q/R ≈ 0.033，选择强滤波，说明项目优先考虑稳定性（油罐内低速场景）
6. **两层滤波架构**：距离层卡尔曼 + 坐标层低通，分工明确，既消除测距噪声又消除定位抖动
7. **代码极简**：整个滤波器只有 70 行代码，但效果显著，是"最小必要复杂度"的典范



---

# 第三部分：新增超详细问题

## Q5：CAN 通信完整流程 —— UWB 板如何把距离和坐标发给 F103 小车主控？

### 一、CAN 在这个项目里是什么角色？

先不要急着看 `CAN1_SendData()`。你要先理解为什么项目需要 CAN。

`STM32-UWB-standard` 这块板子主要负责 UWB 定位。它知道：

```text
我到 A0 多远
我到 A1 多远
我到 A2 多远
我到 A3 多远
我计算出的 x/y 坐标是多少
```

但是它不一定直接控制电机。小车运动控制在另一个工程 `stm32f103rct6_UWB` 中。因此两个控制器之间要有通信。

这时 CAN 的角色就是：

```text
F407 UWB 板：定位计算员
F103 小车板：驾驶控制员
CAN 总线：两个人之间的对讲机
```

为什么不是 UART？因为小车和工业现场环境容易有电机干扰，CAN 比普通串口更适合这种场景：

```text
1. 差分信号，抗干扰能力强
2. 多节点通信方便
3. 帧里带 ID，接收端可以按 ID 解析
4. 硬件层有错误检测
5. 车载和工业控制中很常见
```

### 二、CAN 的硬件连接必须先讲清楚

源码中使用的是 STM32F407 的 CAN1：

```text
PB8  = CAN1_RX
PB9  = CAN1_TX
```

但注意：**PB8/PB9 不是 CAN_H/CAN_L。**

STM32 的 CAN 外设输出的是逻辑电平，真正的 CAN 总线需要 CAN 收发器。常见连接：

```text
STM32F407 PB9/CAN_TX  →  CAN 收发器 TXD
STM32F407 PB8/CAN_RX  ←  CAN 收发器 RXD
CAN 收发器 CANH       →  总线 CAN_H
CAN 收发器 CANL       →  总线 CAN_L
GND                   ↔  共地
总线两端              ↔  120Ω 终端电阻
```

如果你调试时没有任何 CAN 数据，先不要怀疑算法，先查硬件：

```text
1. 有没有 CAN 收发器？
2. CAN_H / CAN_L 有没有反接？
3. 两端有没有 120Ω 终端电阻？
4. F407 和 F103 有没有共地？
5. 波特率是不是都是 500Kbps？
6. F407 是否真的进入 Tag 模式？
```

### 三、GPIO 如何把 PB8/PB9 变成 CAN

`HARDWARE/gpio.c` 中配置复用功能：

```c
GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_CAN1);
GPIO_PinAFConfig(GPIOB, GPIO_PinSource9, GPIO_AF_CAN1);

GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
GPIO_Init(GPIOB, &GPIO_InitStructure);
```

解释：

```text
GPIO_Mode_AF 表示“复用功能模式”
GPIO_AF_CAN1 表示这两个引脚交给 CAN1 外设控制
PB8 成为 CAN1_RX
PB9 成为 CAN1_TX
```

如果你忘了复用配置，即使 `CAN1_Init()` 写对了，PB8/PB9 也不会输出 CAN 信号。

### 四、CAN1 初始化逐项解释

源码：`HARDWARE/can.c`

```c
CAN_InitStructure.CAN_TTCM = DISABLE;
CAN_InitStructure.CAN_ABOM = DISABLE;
CAN_InitStructure.CAN_AWUM = DISABLE;
CAN_InitStructure.CAN_NART = DISABLE;
CAN_InitStructure.CAN_RFLM = DISABLE;
CAN_InitStructure.CAN_TXFP = DISABLE;
CAN_InitStructure.CAN_Mode = CAN_Mode_Normal;
CAN_InitStructure.CAN_SJW = CAN_SJW_1tq;
CAN_InitStructure.CAN_BS1 = CAN_BS1_6tq;
CAN_InitStructure.CAN_BS2 = CAN_BS2_7tq;
CAN_InitStructure.CAN_Prescaler = 6;
```

你不需要一开始就背所有字段，但要知道这些配置的含义。

| 字段 | 含义 | 本项目配置说明 |
|---|---|---|
| `CAN_Mode_Normal` | 正常模式 | 真正上总线收发 |
| `CAN_SJW_1tq` | 同步跳转宽度 | 用于时钟同步微调 |
| `CAN_BS1_6tq` | 位时间段 1 | 采样点前的一段时间 |
| `CAN_BS2_7tq` | 位时间段 2 | 采样点后的一段时间 |
| `CAN_Prescaler=6` | 预分频 | 决定最终波特率 |
| `CAN_NART=DISABLE` | 自动重传启用 | 发送失败会自动重发 |

### 五、500Kbps 是怎么算出来的？

源码注释：

```c
CAN_InitStructure.CAN_Prescaler = 6; /* 42MHz / (1+6+7) / 6 = 500Kbps */
```

展开：

```text
CAN1 在 APB1 上，APB1 = 42MHz
一个 CAN bit = Sync_Seg + BS1 + BS2
Sync_Seg 固定 1 tq
BS1 = 6 tq
BS2 = 7 tq
总共 = 1 + 6 + 7 = 14 tq
预分频 = 6
波特率 = 42MHz / 6 / 14 = 500000 bit/s
```

所以接收端 F103 或 USB-CAN 必须也配成 500Kbps，否则看不到正确帧。

### 六、CAN 过滤器为什么全 0

源码：

```c
CAN_FilterInitStructure.CAN_FilterIdHigh = 0x0000;
CAN_FilterInitStructure.CAN_FilterIdLow = 0x0000;
CAN_FilterInitStructure.CAN_FilterMaskIdHigh = 0x0000;
CAN_FilterInitStructure.CAN_FilterMaskIdLow = 0x0000;
```

掩码为 0 的效果是“全部接收”。

虽然这个 UWB 工程主要是发送，但它也启用了接收中断：

```c
CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
```

并预留了弱回调：

```c
__weak void CAN1_RxCallback(CanRxMsg *msg)
{
    (void)msg;
}
```

`__weak` 的意思是：如果其他文件实现了同名函数，就用其他文件的；如果没有，就用这个空函数。

### 七、`CAN1_SendData()` 如何发一帧

源码：

```c
uint8_t CAN1_SendData(uint32_t id, uint8_t *data, uint8_t len)
{
    CanTxMsg TxMessage;
    uint8_t mailbox;
    uint32_t timeout = 0x0000FFFF;

    TxMessage.StdId = id;
    TxMessage.IDE = CAN_Id_Standard;
    TxMessage.RTR = CAN_RTR_Data;
    TxMessage.DLC = (len > 8) ? 8 : len;
    memcpy(TxMessage.Data, data, TxMessage.DLC);

    mailbox = CAN_Transmit(CAN1, &TxMessage);
    if (mailbox == CAN_TxStatus_NoMailBox)
        return 0;

    while ((CAN_TransmitStatus(CAN1, mailbox) != CAN_TxStatus_Ok) && (timeout--));
    return (timeout != 0) ? 1 : 0;
}
```

逐句解释：

```text
StdId：标准帧 ID，例如 0x100 或 0x101
IDE：标准帧，不是扩展帧
RTR：数据帧，不是远程请求帧
DLC：数据长度，经典 CAN 最多 8 字节
Data：真正发送的数据
CAN_Transmit：请求硬件发送
mailbox：CAN 有发送邮箱，函数返回用了哪个邮箱
timeout：等待发送完成，防止死等
```

返回值：

```text
1：发送成功
0：没有邮箱或超时失败
```

当前 `dw_main.c` 没有检查返回值。如果你要做更可靠的工程，可以记录发送失败次数。

### 八、什么时候发 CAN

在 `dw_main.c` 中，CAN 发送位于：

```c
if (rx == TOF_REPORT_T2A)
{
    ...读取距离...
    ...定位...
    ...CAN发送...
}
```

也就是说：

```text
只有 Tag 收到新的 Tag-to-Anchor 测距结果后，才会发 CAN。
Anchor 模式不会向 F103 发送定位结果。
```

### 九、距离帧 0x100 超详细解析

源码：

```c
can_buf[0] = (ANC_DIST[0] >> 8) & 0xFF;
can_buf[1] = ANC_DIST[0] & 0xFF;
can_buf[2] = (ANC_DIST[1] >> 8) & 0xFF;
can_buf[3] = ANC_DIST[1] & 0xFF;
can_buf[4] = (ANC_DIST[2] >> 8) & 0xFF;
can_buf[5] = ANC_DIST[2] & 0xFF;
can_buf[6] = (ANC_DIST[3] >> 8) & 0xFF;
can_buf[7] = ANC_DIST[3] & 0xFF;
CAN1_SendData(CAN_ID_UWB_DIST, can_buf, 8);
```

帧 ID：

```c
#define CAN_ID_UWB_DIST 0x100
```

数据含义：

| 字节 | 含义 | 单位 | 类型 | 字节序 |
|---:|---|---|---|---|
| 0~1 | A0 距离 | mm | int16 | 高字节在前 |
| 2~3 | A1 距离 | mm | int16 | 高字节在前 |
| 4~5 | A2 距离 | mm | int16 | 高字节在前 |
| 6~7 | A3 距离 | mm | int16 | 高字节在前 |

举例：

```text
A0 = 1500 mm = 0x05DC
data[0] = 0x05
data[1] = 0xDC
```

接收端还原：

```c
int16_t a0 = (int16_t)((data[0] << 8) | data[1]);
int16_t a1 = (int16_t)((data[2] << 8) | data[3]);
int16_t a2 = (int16_t)((data[4] << 8) | data[5]);
int16_t a3 = (int16_t)((data[6] << 8) | data[7]);
```

为什么要强转 `int16_t`？因为无效距离用 `-1` 表示，发送出去是 `0xFFFF`。如果接收端用 `uint16_t`，就会变成 65535，而不是 -1。

### 十、坐标帧 0x101 超详细解析

源码：

```c
can_buf[0] = taddr;
can_buf[1] = valid;
int16_t loc_x = 0;
int16_t loc_y = 0;
uint8_t solve_ok = (result > 0) ? 1 : 0;
if (solve_ok)
{
    loc_x = (int16_t)(report.x * 100);
    loc_y = (int16_t)(report.y * 100);
}
can_buf[2] = (loc_x >> 8) & 0xFF;
can_buf[3] = loc_x & 0xFF;
can_buf[4] = (loc_y >> 8) & 0xFF;
can_buf[5] = loc_y & 0xFF;
can_buf[6] = solve_ok;
can_buf[7] = g_uwb_can_seq++;
CAN1_SendData(CAN_ID_UWB_LOC, can_buf, 8);
```

帧 ID：

```c
#define CAN_ID_UWB_LOC 0x101
```

数据含义：

| 字节 | 含义 | 说明 |
|---:|---|---|
| 0 | `taddr` | Tag 地址 |
| 1 | `valid` | 哪些 Anchor 距离有效的 bit mask |
| 2~3 | `loc_x` | x 坐标，单位 cm，int16，高字节在前 |
| 4~5 | `loc_y` | y 坐标，单位 cm，int16，高字节在前 |
| 6 | `solve_ok` | 1=定位成功，0=定位失败 |
| 7 | `seq` | 递增序号，用来检查丢帧 |

坐标单位为什么是 cm？

因为 `report.x` 和 `report.y` 单位是米：

```c
loc_x = (int16_t)(report.x * 100);
```

```text
1.23 m → 123 cm → 发送 int16 123
```

接收端还原：

```c
uint8_t tag = data[0];
uint8_t valid = data[1];
int16_t x_cm = (int16_t)((data[2] << 8) | data[3]);
int16_t y_cm = (int16_t)((data[4] << 8) | data[5]);
uint8_t solve_ok = data[6];
uint8_t seq = data[7];
```

### 十一、`valid` 怎么看

`valid` 是 bit mask：

```text
bit0 = A0 是否有效
bit1 = A1 是否有效
bit2 = A2 是否有效
bit3 = A3 是否有效
```

例子：

```text
valid = 0x0F = 1111b：A0/A1/A2/A3 都有效
valid = 0x07 = 0111b：A0/A1/A2 有效，A3 无效
valid = 0x0B = 1011b：A0/A1/A3 有效，A2 无效
valid = 0x0D = 1101b：A0/A2/A3 有效，A1 无效
valid = 0x0E = 1110b：A1/A2/A3 有效，A0 无效
```

接收端可以这样判断：

```c
bool a0_ok = valid & 0x01;
bool a1_ok = valid & 0x02;
bool a2_ok = valid & 0x04;
bool a3_ok = valid & 0x08;
```

### 十二、CAN 调试 checklist

使用 USB-CAN 调试时，建议这样做：

```text
1. USB-CAN 设置 500Kbps
2. 只连接 UWB 板，确认是否能看到 0x100/0x101
3. 如果看不到，确认 UWB 板是否是 Tag 模式
4. 如果只有 0x100 没有 0x101，检查定位是否成功
5. 如果 0x100 全是 FF FF，说明距离无效
6. 如果 0x101 solve_ok=0，说明三边定位失败
7. 如果 seq 不连续，说明可能有丢帧或接收端处理不及时
```

### 十三、CAN 章节你应该最终掌握什么

学完 CAN 你应该能回答：

```text
1. CAN1 用的是哪两个引脚？
2. 为什么需要 CAN 收发器？
3. 500Kbps 怎么算出来？
4. 0x100 每个字节是什么？
5. 0x101 每个字节是什么？
6. -1 距离发送出去是什么？
7. F103 接收端如何恢复 int16？
8. valid 和 solve_ok 区别是什么？
9. seq 有什么用？
10. 调试 CAN 收不到帧先查什么？
```

---

## Q6：卡尔曼滤波从 0 到源码 —— 它是什么、为什么要用、怎么实现、当前项目哪里没生效？

这一章专门回应你指出的问题：上一版对卡尔曼讲得太少。这里从 0 讲。

### 一、先不要看公式：卡尔曼滤波到底解决什么问题？

假设你的 UWB Tag 和 A0 基站真实距离是 1500mm。理想情况下，每次测距都应该是：

```text
1500, 1500, 1500, 1500, 1500
```

但现实可能是：

```text
1492, 1518, 1507, 1476, 1525, 1499, 1508
```

为什么会跳？

```text
1. 射频噪声
2. 多径反射：信号撞到金属、墙面后反射
3. 天线方向变化
4. 人体或车体遮挡
5. DW1000 时间戳和天线延迟残余误差
6. 电源噪声
```

如果小车直接用这些抖动距离做定位，坐标会抖。坐标抖，导航控制也会抖。卡尔曼滤波就是为了让距离更稳定。

### 二、最朴素的滤波：平均值

你可能会问：为什么不用平均值？例如取最近 5 次平均：

```text
输出 = (最近 5 次测量值相加) / 5
```

平均值优点：简单。缺点：

```text
1. 反应慢：真实距离变了，它还被旧数据拖住
2. 不知道该相信新数据多少
3. 对突发异常值不够智能
```

卡尔曼滤波比简单平均更聪明：它每次会计算一个“卡尔曼增益 K”，决定这一次到底更相信预测，还是更相信测量。

### 三、卡尔曼滤波的三个角色

以一维距离为例：

```text
真实距离：你想知道但看不见的东西
测量值 z：UWB 给你的距离，有噪声
估计值 x：滤波器根据历史和本次测量综合判断出的距离
```

比喻：

```text
你闭着眼走路，但有人每秒告诉你一次位置。
这个人有时说得准，有时说得不准。
你不会完全相信他，也不会完全不信他。
你会根据“这个人平时准不准”和“自己估计有多不确定”来融合。
```

### 四、这个项目用的是一维卡尔曼

`kalman.c` 处理的是一个距离值，不是完整二维位置。

```text
输入：某个 Anchor 到某个 Tag 的一次测距值，例如 1512mm
输出：滤波后的距离，例如 1504mm
```

每个 Anchor-Tag 对都有独立滤波器：

```c
float kalman[MAX_ANCHOR_LIST_SIZE][MAX_TAG_LIST_SIZE][2] = {0};
```

含义：

```text
kalman[anchor][tag][0] = x_last，上一次滤波后的距离估计
kalman[anchor][tag][1] = p_last，上一次估计的不确定程度
```

### 五、Q 和 R 是什么

源码：

```c
const float Q = 0.018;
const float R = 0.542;
```

先用白话理解：

```text
Q：你觉得“真实距离自己会变化”的程度
R：你觉得“UWB 测量值有多吵”的程度
```

更具体：

```text
Q 大：滤波器认为真实值可能变化快，所以更愿意跟着新测量走
Q 小：滤波器认为真实值变化慢，所以输出更稳
R 大：滤波器认为测量噪声大，所以不太相信测量
R 小：滤波器认为测量很准，所以更相信测量
```

如果你的 UWB 距离抖得很厉害，可以适当增大 R。  
如果小车移动很快，滤波跟不上，可以适当增大 Q。

### 六、公式从 0 解释

源码中的核心公式：

```c
x_mid = kalman[anc_num][tag_num][0];
p_mid = kalman[anc_num][tag_num][1] + Q;
kg = p_mid / (p_mid + R);
x_now = x_mid + kg * (kalman_val - x_mid);
p_now = (1 - kg) * p_mid;
```

逐句翻译：

#### 1. 预测值 `x_mid`

```c
x_mid = x_last;
```

当前代码假设：如果没有新测量，距离大概率和上次差不多。

这是一维静态模型：

```text
下一刻距离 ≈ 上一刻距离
```

#### 2. 预测不确定度 `p_mid`

```c
p_mid = p_last + Q;
```

时间过去了，哪怕你不动，系统也更不确定一点，所以把 Q 加进去。

#### 3. 卡尔曼增益 `kg`

```c
kg = p_mid / (p_mid + R);
```

`kg` 的范围大致在 0~1。

```text
kg 接近 1：更相信新测量
kg 接近 0：更相信旧估计
```

什么时候 `kg` 会变大？

```text
p_mid 大：我对旧估计很不确定 → 多相信新测量
R 小：我觉得测量很准 → 多相信新测量
```

什么时候 `kg` 会变小？

```text
p_mid 小：我对旧估计很有信心 → 少相信新测量
R 大：我觉得测量很吵 → 少相信新测量
```

#### 4. 更新估计 `x_now`

```c
x_now = x_mid + kg * (kalman_val - x_mid);
```

这句话非常重要。`kalman_val - x_mid` 是“新测量和旧估计的差距”。

例子：

```text
旧估计 x_mid = 1500
新测量 kalman_val = 1600
差距 = 100
如果 kg = 0.2
x_now = 1500 + 0.2 * 100 = 1520
```

也就是说，新测量突然跳到 1600，滤波器不会马上跳到 1600，只往它那里走 20%。

#### 5. 更新不确定度 `p_now`

```c
p_now = (1 - kg) * p_mid;
```

融合一次新测量后，滤波器对自己的估计更有信心，所以不确定度下降。

### 七、用一次完整数字例子理解

假设：

```text
上次估计 x_last = 1500mm
上次不确定度 p_last = 0.02
Q = 0.018
R = 0.542
本次 UWB 测量 kalman_val = 1600mm
```

计算：

```text
x_mid = 1500
p_mid = 0.02 + 0.018 = 0.038
kg = 0.038 / (0.038 + 0.542) = 0.0655
x_now = 1500 + 0.0655 * (1600 - 1500)
      = 1500 + 6.55
      = 1506.55
p_now = (1 - 0.0655) * 0.038
      = 0.0355
```

这说明：新测量突然变成 1600，但滤波结果只从 1500 到 1506.55。它把这次突变当成可能的噪声。

### 八、源码逐行解释

`kalman_filter_Init()`：

```c
void kalman_filter_Init(void)
{
    for(int j=0;j<MAX_ANCHOR_LIST_SIZE;j++)
    {
        for(int i=0;i<MAX_TAG_LIST_SIZE;i++)
        {
            kalman[j][i][1]=0.02;
        }
    }
}
```

它只初始化了 `p_last`，没有初始化 `x_last`。因为全局数组默认是 0，所以初始 `x_last = 0`。

这会带来一个现象：刚开始几次滤波会从 0 慢慢拉向真实距离，所以需要“预热”。这就是 `dw_main.c` 里写 `A0_count > 20` 的原因。

`kalman_filter()`：

```c
float kalman_filter(int kalman_val, int anc_num, int tag_num)
```

参数：

```text
kalman_val：本次原始距离，单位 mm
anc_num：基站编号 0~3
tag_num：标签编号
```

返回值：滤波后的距离，仍然是 mm。

### 九、当前项目为什么“写了卡尔曼但没真正生效”

`dw_main.c`：

```c
uint8_t A0_count = 0, A1_count = 0, A2_count = 0, A3_count = 0;
...
if (s1switch & SWS1_KAM_MODE)
{
    if (ANC_DIST[0] > 0) {
        if (A0_count > 20)
            ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);
        else
            kalman_filter(ANC_DIST[0], 0, taddr);
    }
}
```

设计意图是：

```text
前 20 次：只调用 kalman_filter，让内部状态从 0 慢慢收敛，不使用输出
20 次以后：使用滤波输出覆盖 ANC_DIST[]
```

但实际缺少：

```c
A0_count++;
A1_count++;
A2_count++;
A3_count++;
```

所以条件永远不满足。

### 十、推荐修法：最小改动版

```c
if (s1switch & SWS1_KAM_MODE)
{
    if (ANC_DIST[0] > 0) {
        float filtered = kalman_filter(ANC_DIST[0], 0, taddr);
        if (A0_count < 255) A0_count++;
        if (A0_count > 20) ANC_DIST[0] = (int)filtered;
    }

    if (ANC_DIST[1] > 0) {
        float filtered = kalman_filter(ANC_DIST[1], 1, taddr);
        if (A1_count < 255) A1_count++;
        if (A1_count > 20) ANC_DIST[1] = (int)filtered;
    }

    if (ANC_DIST[2] > 0) {
        float filtered = kalman_filter(ANC_DIST[2], 2, taddr);
        if (A2_count < 255) A2_count++;
        if (A2_count > 20) ANC_DIST[2] = (int)filtered;
    }

    if (ANC_DIST[3] > 0) {
        float filtered = kalman_filter(ANC_DIST[3], 3, taddr);
        if (A3_count < 255) A3_count++;
        if (A3_count > 20) ANC_DIST[3] = (int)filtered;
    }
}
```

### 十一、推荐修法：数组版，更适合维护

```c
uint8_t kalman_count[MAX_ANCHOR_LIST_SIZE] = {0};

if (s1switch & SWS1_KAM_MODE)
{
    for (int i = 0; i < MAX_ANCHOR_LIST_SIZE; i++) {
        if (ANC_DIST[i] > 0) {
            float filtered = kalman_filter(ANC_DIST[i], i, taddr);
            if (kalman_count[i] < 255) kalman_count[i]++;
            if (kalman_count[i] > 20) {
                ANC_DIST[i] = (int)filtered;
            }
        }
    }
}
```

### 十二、什么时候不要开卡尔曼

初学调试阶段，建议先关掉卡尔曼：

```text
第一步：确认原始距离正常
第二步：确认三边定位正常
第三步：确认 CAN 正常
第四步：再打开卡尔曼看效果
```

否则你可能分不清：

```text
到底是原始测距有问题，还是滤波参数有问题？
```

### 十三、你怎么验证卡尔曼是否生效

可以在滤波前后打印或发 CAN：

```c
int raw = ANC_DIST[i];
float filtered = kalman_filter(raw, i, taddr);
```

观察：

```text
raw:      1492, 1518, 1507, 1476, 1525
filtered: 1492, 1495, 1498, 1496, 1500
```

如果 raw 和 filtered 一样抖，说明参数可能太激进。  
如果 filtered 很稳但小车运动时跟不上，说明滤波太慢。

---

## Q7：DW1000 移植层 —— `deca_spi.c` 和 `port.c` 为什么这么重要？

### 一、什么是“移植层”

Decawave 官方驱动是通用的，它不能知道你用的是什么单片机。官方驱动只会说：

```text
我要读 SPI
我要写 SPI
我要延时
我要关中断
我要开中断
我要复位 DW1000
```

但“具体怎么读写”要你自己实现。这就是 `DRIVERS/platform/` 的作用。

### 二、`deca_spi.c`：把官方 SPI 接口接到 STM32 SPI1

官方驱动调用：

```c
readfromspi(...)
writetospi(...)
```

项目实现里会：

```text
1. 拉低 PA4 片选
2. 通过 SPI1 发送 header
3. 通过 SPI1 读/写 body
4. 拉高 PA4 片选
```

写寄存器就像给 DW1000 下命令：

```text
STM32：DW1000，我要写这个寄存器
DW1000：片选被拉低，我开始听
STM32：先发地址头，再发数据
STM32：片选拉高，本次通信结束
```

读寄存器则像问问题：

```text
STM32：DW1000，我要读这个寄存器
STM32：继续发 0x00 提供时钟
DW1000：在 MISO 上吐出数据
```

### 三、`port.c`：控制复位、中断、时间

`port.c` 通常包含这些功能：

```text
reset_DW1000()
port_wakeup_dw1000()
port_set_dw1000_slowrate()
port_set_dw1000_fastrate()
setup_DW1000RSTnIRQ()
process_deca_irq()
portGetTickCnt()
switch_is_on()
```

这些函数不是算法，但没有它们算法跑不起来。

### 四、中断链路详细图

```text
DW1000 内部发生事件
  ↓
DW1000 IRQ 引脚拉高
  ↓
STM32 PB5/EXTI 检测到上升沿
  ↓
EXTI9_5_IRQHandler()
  ↓
process_deca_irq()
  ↓
dwt_isr()
  ↓
Decawave 驱动根据状态调用回调：
    tx_conf_cb()
    rx_ok_cb_tag() / rx_ok_cb_anch()
    rx_to_cb_tag() / rx_to_cb_anch()
    rx_err_cb_tag() / rx_err_cb_anch()
  ↓
回调函数把事件放入 instance 事件队列
  ↓
tag_app_run() / anch_app_run() 在主循环里取事件并推进状态机
```

### 五、为什么不在中断里直接算距离

中断里做太多事情有几个问题：

```text
1. 会阻塞其他中断
2. 状态机逻辑复杂，放中断里难维护
3. SPI 读写和计算可能耗时
4. 主循环会失去对整体流程的控制
```

本项目采用“中断记录事件，主循环处理事件”，这是嵌入式项目里很常见的模式。

---

## Q8：`dw_main.c` 应该怎么读？逐块拆解主循环

`dw_main.c` 是 UWB 应用的总指挥。

### 一、全局配置表 `chConfig[]`

```c
instanceConfig_t chConfig[4] = {
    { channelNumber = 2, dataRate = DWT_BR_110K, ... },
    { channelNumber = 2, dataRate = DWT_BR_6M8, ... },
    { channelNumber = 5, dataRate = DWT_BR_110K, ... },
    { channelNumber = 5, dataRate = DWT_BR_6M8, ... }
};
```

这四种配置对应：

```text
CH2 + 110K
CH2 + 6.8M
CH5 + 110K
CH5 + 6.8M
```

拨码开关会选择其中一个。

### 二、时隙配置 `sfConfig[]`

```c
slotDuration_ms = 28 或 10
sfPeriod_ms = MAX_TAG * slotDuration
pollTxToFinalTxDly_us = 20000 或 2500
```

这些参数控制测距时序：

```text
Anchor 回复之间隔多久
Tag 从 Poll 到 Final 等多久
多个 Tag 如何错开时间
```

### 三、初始化顺序

```c
port_DisableEXT_IRQ();
读取拨码开关;
inittestapplication(s1switch);
kalman_filter_Init();
port_EnableEXT_IRQ();
```

为什么先关中断？

因为 DW1000 还没初始化好，如果 IRQ 提前进来，状态机还没准备好，可能处理错误。

### 四、主循环顺序

```c
while (1)
{
    IWDG_Feed();
    inst = instance_get_local_structure_ptr();
    instance_mode = instance_get_role();

    if (instance_mode == TAG)
        tag_run();
    else
        anch_run();

    超时监控;

    rx = instance_newrange();
    if (rx != TOF_REPORT_NUL) {
        读取距离;
        标记无效距离为 -1;
        可选卡尔曼;
        三边定位;
        CAN发送;
        清空距离表;
    }
}
```

你可以把它理解为：

```text
先推进无线测距状态机
再看有没有新结果
如果有结果，就做后处理并输出
```

### 五、超时监控为什么重要

```c
if ((monitor_local == 1) && (txdiff > inst->slotDuration_ms))
```

如果某一轮等待 Response 或 Final 卡住，就不能一直等。超时后会：

```text
Tag：调用 tag_process_rx_timeout()
Anchor：强制关闭收发器，回到接收等待状态
```

这类似于：

```text
你给别人打电话，如果一直没人接，不能永远等，要挂掉准备下一轮。
```

---

## Q9：Tag 状态机和 Anchor 状态机怎么配合？用一轮测距完整串起来

### 一、完整时序先背下来

```text
Tag                                Anchor A0/A1/A2/A3
 | ---- Poll --------------------> |  所有 Anchor 都收到
 | <--- Response A0 -------------- |  A0 按时隙回复
 | <--- Response A1 -------------- |  A1 按时隙回复
 | <--- Response A2 -------------- |  A2 按时隙回复
 | <--- Response A3 -------------- |  A3 按时隙回复
 | ---- Final -------------------> |  所有收到 Response 的 Anchor 根据 Final 算 ToF
```

### 二、Tag 做了什么

```text
1. 广播 Poll
2. 收集 Anchor Response
3. 每收到一个 Response，记录这个 Response 到达 Tag 的时间戳
4. 把这些时间戳打包进 Final
5. 延迟发送 Final
6. 从 Response 中取出上一轮 ToF，换算成距离
```

### 三、Anchor 做了什么

```text
1. 等待 Poll
2. 收到 Poll 后记录 T2
3. 按自己的 Anchor 编号延迟发送 Response
4. Response 中带上上一轮 ToF
5. 等待 Final
6. 收到 Final 后，从 Final 中取 T1/T4/T5，再结合自己的 T2/T3/T6 计算本轮 ToF
7. 存起来，下一轮 Response 发给 Tag
```

### 四、为什么 Response 要按 A0/A1/A2/A3 顺序发

如果四个 Anchor 同时回话，就像四个人同时对你喊，你听不清。

所以项目用时隙调度：

```text
A0：第一个时隙回复
A1：第二个时隙回复
A2：第三个时隙回复
A3：第四个时隙回复
```

`instance.h` 中有注释说明了这个流程：

```text
Tag sends a Poll
A0 responds
A1 responds
A2 responds
A3 responds
all receive the Final from the tag
```

### 五、为什么 Final 必须延迟发送

Final 中要包含 Final 自己的发送时间 T5。如果立即发送，软件来不及准确预测并写入这个时间。因此代码先算好一个未来时间，再让 DW1000 在这个时间点硬件发送。

```text
提前约好：我将在 10:00:00.000001 发 Final
然后把这个时间写进 Final
DW1000 到点自动发
```

---

## Q10：三边定位从 0 到源码 —— 距离如何变成 x/y？

### 一、为什么只有距离还不够

如果你只知道 Tag 到 A0 的距离是 1 米，那么 Tag 可能在以 A0 为圆心、1 米为半径的圆上任何地方。

```text
一个距离 → 一个圆 → 位置不唯一
两个距离 → 两个圆交点 → 通常有两个可能位置
三个距离 → 三个圆交点 → 基本能确定位置
四个距离 → 多一个冗余，可以提高可靠性
```

### 二、本项目基站坐标写在哪里

`dw_main.c`：

```c
anchorArray[0].x = 0; anchorArray[0].y = 0; anchorArray[0].z = 0;
anchorArray[1].x = 2; anchorArray[1].y = 0; anchorArray[1].z = 0;
anchorArray[2].x = 2; anchorArray[2].y = 2; anchorArray[2].z = 0;
anchorArray[3].x = 0; anchorArray[3].y = 2; anchorArray[3].z = 0;
```

这表示基站被假定放在一个 2m × 2m 的正方形四角。

如果你的实际基站不是这个布局，必须改这里。否则算法算得再好，也是基于错误地图。

### 三、单位流转必须弄清楚

```text
instance_get_idist_mm() 输出：mm
ANC_DIST[]：mm
Range_deca[]：mm
GetLocation() 内部：转成 m
report.x/report.y：m
CAN loc_x/loc_y：cm
```

如果你调试发现坐标差 100 倍，第一反应就是查单位。

### 四、`valid` 和三边定位

当前代码：

```c
if (valid >= 0x07)
```

不严谨。推荐改成：

```c
if (count_valid_anchors(valid) >= 3)
```

因为三边定位至少需要 3 个有效距离。

### 五、3 基站和 4 基站区别

```c
if (valid == 0x0f)
    result = GetLocation(&report, 1, &anchorArray[0], &Range_deca[0]);
else
    result = GetLocation(&report, 0, &anchorArray[0], &Range_deca[0]);
```

第二个参数可以理解为：

```text
1：使用 4 基站
0：使用 3 基站
```

四个基站比三个基站多一个约束，能帮助选择更合理的交点。

---

## Q11：从 0 调试这个工程，应该按什么顺序验证？

千万不要一上来就问“为什么车不动”。你要一层一层验证。

### 第 1 层：确认程序真的跑起来

观察：

```text
LED 是否正常
OLED 是否显示版本/角色
看门狗是否导致反复复位
```

### 第 2 层：确认 SPI 和 DW1000 通

关键检查：

```c
devID = instance_readdeviceid();
if (DWT_DEVICE_ID != devID) return -1;
```

如果 Device ID 读不到，先查：

```text
PA5/PA6/PA7 SPI 是否接对
PA4 片选是否接对
DW1000 是否供电
DW1000 reset 是否释放
SPI 模式是否 Mode 0
```

### 第 3 层：确认拨码角色正确

看 OLED 或变量：

```text
Tag 端 bit3 = 0
Anchor 端 bit3 = 1
A0/A1/A2/A3 地址不要重复
Tag 地址不要和 Anchor 混
```

### 第 4 层：确认 DW1000 IRQ 正常

如果 IRQ 不进，状态机会卡在等待事件。

查：

```text
PB5 是否接 DW1000 IRQ
EXTI9_5 是否配置
NVIC 是否使能
DW1000 中断是否开启
```

### 第 5 层：确认 Poll/Response/Final 流程正常

可以在状态机关键位置点灯或串口打印：

```text
Tag 是否进入 TA_TXPOLL_WAIT_SEND
Tag 是否收到 RTLS_DEMO_MSG_ANCH_RESP
Tag 的 rxResponseMask 是否变成 0x0F 或至少有 bit
Anchor 是否收到 RTLS_DEMO_MSG_TAG_POLL
Anchor 是否收到 RTLS_DEMO_MSG_TAG_FINAL
```

### 第 6 层：确认距离有效

观察：

```c
ANC_DIST[0]
ANC_DIST[1]
ANC_DIST[2]
ANC_DIST[3]
valid
```

正常时：

```text
距离应该大致接近实际距离，单位 mm
valid 应该有多个 bit 为 1
```

### 第 7 层：确认定位有效

观察：

```c
result
report.x
report.y
solve_ok
```

如果距离有但定位失败，查：

```text
基站坐标是否和实际一致
至少 3 个距离是否有效
距离单位是否正确
valid 判断是否误判
```

### 第 8 层：确认 CAN 发出

用 USB-CAN 看：

```text
ID 0x100，8 字节距离
ID 0x101，8 字节坐标
波特率 500Kbps
```

### 第 9 层：确认 F103 接收解析

F103 端要确保：

```text
同样 500Kbps
过滤器接受 0x100/0x101
按高字节在前恢复 int16_t
正确处理 -1、valid、solve_ok
```

---

## Q12：这份文档还应该怎么用？给你的具体学习任务

### 任务 1：手画主流程图

你应该能不看文档画出：

```text
main → dw_main → tag_run/anch_run → instance_newrange → trilateration → CAN
```

### 任务 2：手写 CAN 解析函数

你应该能写出：

```c
void parse_uwb_dist(uint8_t data[8])
{
    int16_t d0 = (int16_t)((data[0] << 8) | data[1]);
    int16_t d1 = (int16_t)((data[2] << 8) | data[3]);
    int16_t d2 = (int16_t)((data[4] << 8) | data[5]);
    int16_t d3 = (int16_t)((data[6] << 8) | data[7]);
}
```

### 任务 3：解释卡尔曼公式

你应该能解释：

```text
x_mid 是什么
p_mid 是什么
kg 是什么
R 越大代表什么
Q 越大代表什么
为什么初始需要预热
为什么当前代码没有真正使用滤波输出
```

### 任务 4：修复两个明确风险点

建议补丁：

```text
1. 给卡尔曼 count 增加递增逻辑
2. 把 valid >= 0x07 改成 count_valid_anchors(valid) >= 3
```

### 任务 5：实际摆基站并改坐标

如果你的基站实际位置不是 2m × 2m，修改：

```c
anchorArray[0]
anchorArray[1]
anchorArray[2]
anchorArray[3]
```

并用卷尺记录真实坐标。

---

# 第四部分：源码风险点和推荐补丁集中整理

## 风险点 1：卡尔曼预热计数器未递增

影响：滤波输出没有参与定位/CAN。

推荐：使用数组计数器并递增。

## 风险点 2：`valid >= 0x07` 判断不严谨

影响：可能在不足 3 个有效基站时误调用定位。

推荐：使用 bit count。

## 风险点 3：CAN 0x100 注释与实际不符

源码注释写：

```c
/* Frame 1: distances A0, A1 (2 bytes each) + valid + tag_addr */
```

实际是 A0/A1/A2/A3 四个距离。建议改注释：

```c
/* Frame 1: distances A0~A3, each int16_t in mm, big-endian */
```

## 风险点 4：基站坐标硬编码

如果实际场地不是 2m 正方形，定位必错。

## 风险点 5：CAN 发送返回值未检查

如果总线异常，`CAN1_SendData()` 返回 0，但当前主流程忽略。工程化可以加失败计数和错误指示。

---

# 第五部分：最终学习成果检查表

学完这份文档，你应该能做到：

```text
[ ] 说清楚 STM32F407 和 DW1000 的分工
[ ] 说清楚 main.c 到 dw_main.c 的启动流程
[ ] 说清楚 SPI 为什么是 DW1000 的控制通道
[ ] 说清楚 DW1000 IRQ 如何进入 Tag/Anchor 状态机
[ ] 说清楚拨码开关 bit0~bit7 的含义
[ ] 说清楚 Tag 和 Anchor 的角色区别
[ ] 画出 Poll / Response / Final 时序图
[ ] 解释 DS-TWR 的 Ra、Rb、Da、Db
[ ] 找到 calc_tof() 并解释每个参数
[ ] 解释 ToF 如何转距离
[ ] 解释 instance_newrange() 和 instance_validranges()
[ ] 解释 ANC_DIST[]、valid、Range_deca[]、report.x/y 的单位
[ ] 解释三边定位为什么至少需要 3 个有效基站
[ ] 解释卡尔曼滤波的 Q、R、K、x、p
[ ] 指出当前卡尔曼调用逻辑为什么没真正生效
[ ] 解释 CAN 0x100/0x101 每个字节的含义
[ ] 用 USB-CAN 判断 UWB 板是否发出了定位结果
[ ] 能按调试路线定位“无距离”“无坐标”“无 CAN”的问题
```

---

# 结语

`STM32-UWB-standard` 的学习难点不是某一行代码，而是它同时包含：

```text
STM32 外设
DW1000 官方驱动
移植层
中断回调
状态机
DS-TWR 数学
三边定位
滤波
CAN 通信
```

初学时一定要按层学习，不要跳。正确路线是：

```text
先懂整体数据流
再懂 main/dw_main
再懂 SPI/IRQ
再懂 Tag/Anchor 状态机
再懂 ToF/距离/定位
再懂卡尔曼和 CAN
最后再做工程修复和调试
```

如果你能把本文中的流程图和代码链路自己复述出来，就已经不是“会用这个项目”，而是真正开始“读懂这个项目”了。
