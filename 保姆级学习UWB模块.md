# 保姆级学习 STM32-UWB-standard 项目

> 目标：让一个完全不懂 UWB 的人，能读懂这个项目的每一行核心代码，理解它"怎么搭的、怎么跑的、每块代码干什么"。

---

## 一、先搞清楚这个项目到底在干什么（5 分钟建立全局认知）

### 一句话总结

> 4 个 UWB 基站固定在油罐里的四个角，1 个 UWB 标签装在小车上。标签不断向基站"喊话"测距离，然后用三边定位算出自己的 (x, y) 坐标，通过 CAN 总线发给主控板。

### 物理世界的样子

```
        A2(0,2)                 油罐俯视图（4m×4m 假设）
         *
         |          A0 是"网关基站"，负责协调时序
         |          A1/A2/A3 是普通基站
    A3---+---A1     标签 T0 在四个基站之间移动
    (-2,2)  (2,2)   每个基站都知道自己的坐标
         |
         *          标签通过测距 → 定位 → 输出坐标
        A0(0,0)
```

### 数据流（这是最重要的图，面试必画）

```
┌──────────┐  SPI   ┌──────────┐  UWB射频  ┌──────────┐
│ STM32F4  │◄──────►│ DW1000   │◄~~~~~~~~~►│ 其他基站/ │
│  主控MCU │        │ UWB芯片  │           │ 标签      │
└────┬─────┘        └──────────┘           └──────────┘
     │
     │ CAN总线 (ID=0x100 距离, ID=0x101 坐标)
     ▼
┌──────────┐
│ F103主控板│ → 导航控制（另一个项目）
└──────────┘
```

---

## 二、项目文件结构——哪些是官方的，哪些是自己写的

### 完整目录树

```
STM32-UWB-standard/
├── CORE/                    ← ARM 内核文件（官方，不用看）
│   ├── core_cm4.h
│   └── startup_stm32f40_41xxx.s  ← 启动汇编（官方，不用看）
│
├── FWLIB/                   ← STM32 标准库（官方，不用看）
│   └── stm32f4xx_*.c/h     ← GPIO/SPI/CAN/USART 等外设驱动
│
├── DSP_LIB/                 ← ARM DSP 库（官方，不用看）
│
├── SYSTEM/                  ← 系统工具（自己写的，简略看）
│   ├── delay.c/h            ← 延时函数
│   ├── sys.c/h              ← 系统时钟
│   └── usart2.c/h           ← 串口打印
│
├── HARDWARE/                ← 板级外设驱动（自己写的，简略看）
│   ├── gpio.c               ← GPIO 初始化
│   ├── spi.c                ← SPI1 初始化（给 DW1000 通信用）
│   ├── can.c                ← CAN1 初始化 + 收发 ★
│   ├── i2c.c                ← I2C（OLED 用，跳过）
│   ├── led.c                ← LED 控制
│   └── iwdg.c               ← 看门狗
│
├── DRIVERS/                 ← ★★★ 核心代码区域 ★★★
│   │
│   ├── decadriver/          ← Decawave 官方驱动（底层 SPI 读写，简略看）
│   │   ├── deca_device.c    ← DW1000 设备驱动（官方库，黑盒使用）
│   │   └── deca_device_api.h ← API 接口定义
│   │
│   ├── platform/            ← 平台适配层（自己写的，重点看 SPI 和 port）
│   │   ├── deca_spi.c       ← ★ SPI 读写 DW1000 的具体实现
│   │   ├── port.c           ← ★ 中断配置、GPIO 配置
│   │   └── deca_sleep.c     ← 延时适配
│   │
│   ├── application/         ← ★★★ UWB 测距核心逻辑 ★★★
│   │   ├── dw_main.c        ← ★ 主入口，TWR 测距循环
│   │   ├── instance.h       ← ★ 所有数据结构和协议定义
│   │   ├── instance_tag.c   ← ★ 标签端 TWR 状态机
│   │   ├── instance_anch.c  ← ★ 基站端 TWR 状态机
│   │   └── instance_common.c ← 公共函数（测距计算、事件队列）
│   │
│   ├── trilateration/       ← ★★ 三边定位算法
│   │   └── trilateration.c  ← 从 3-4 个距离算出 (x,y)
│   │
│   ├── kalmanfilter/        ← ★ 卡尔曼滤波
│   │   └── kalman.c         ← 对测距值做平滑
│   │
│   └── e2prom/              ← EEPROM（未使用，跳过）
│
└── USER/
    └── main.c               ← 程序总入口
```

### 学习优先级标记

| 标记 | 含义 | 学习策略 |
|------|------|---------|
| ★★★ | 核心中的核心 | 必须逐行读懂 |
| ★★ | 重要算法 | 理解原理和输入输出 |
| ★ | 有工程价值 | 知道干什么、怎么衔接 |
| 无标记 | 辅助/官方 | 知道存在即可，跳过 |

---

## 三、程序是怎么启动的（从 main() 开始）

### main.c 的执行流程

```c
int main(void)
{
    SystemClock_Config();        // 1. 时钟：HSE 8MHz → PLL → 168MHz
    SysTick_Config(...);         // 2. 系统滴答定时器（1ms 中断）
    delay_init();                // 3. DWT 微秒延时

    GPIO_Configuration();        // 4. GPIO 初始化
    SPI1_Init();                 // 5. SPI1 初始化 ← 给 DW1000 通信用
    USART2_Init(115200);         // 6. 串口（调试打印）
    I2C1_Init();                 // 7. I2C（OLED，可跳过）
    IWDG_Configuration();        // 8. 看门狗
    CAN1_Init();                 // 9. CAN1 初始化 ← 输出定位结果用

    SSD1306_Init();              // 10. OLED 初始化（可跳过）

    setup_DW1000RSTnIRQ(0);      // 11. DW1000 复位引脚中断配置

    dw_main();                   // 12. ★★★ 进入 UWB 主循环，不再返回 ★★★
}
```

**关键理解：** `dw_main()` 是整个项目的核心入口，进去之后就是一个 `while(1)` 死循环，不断地做 TWR 测距。

---

## 四、SPI 通信——STM32 怎么跟 DW1000 芯片说话

### 为什么要先学 SPI？

DW1000 是一个独立的 UWB 射频芯片，STM32 通过 **SPI 总线** 来配置它、读写它的寄存器、发送和接收 UWB 数据帧。所有 UWB 操作的底层都是 SPI 读写。

### SPI 在硬件上怎么连的

```
STM32F4                    DW1000
  SPI1_SCK  ──────SCK──────  SCK
  SPI1_MISO ─────MISO──────  MISO
  SPI1_MOSI ─────MOSI──────  MOSI
  GPIO_PB6   ─────CS(NSS)──  CSN    ← 片选，低电平有效
  GPIO_PB5   ─────IRQ──────  IRQ    ← 中断，DW1000 收到数据时拉高
  GPIO_PA0   ─────RST──────  RSTN   ← 复位引脚
```

### SPI 读写函数详解（deca_spi.c）

这是你自己写的代码，适配 Decawave 官方库的接口：

```c
// 向 DW1000 写数据：先发"命令头"（告诉它写哪个寄存器），再发"数据体"
int writetospi(uint16_t headerLength, const uint8_t *headerBuffer,
               uint32_t bodyLength, const uint8_t *bodyBuffer)
{
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) != RESET); // 等 SPI 空闲
    GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);   // CS 拉低 → 选中 DW1000

    // 先发 header（寄存器地址）
    while (headerLength--) {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
        SPI_I2S_SendData(SPI1, *headerBuffer++);
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
        (void)SPI_I2S_ReceiveData(SPI1);   // 读走垃圾数据
    }
    // 再发 body（要写入的数据）
    while (bodyLength--) {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
        SPI_I2S_SendData(SPI1, *bodyBuffer++);
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
        (void)SPI_I2S_ReceiveData(SPI1);
    }

    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);     // CS 拉高 → 释放 DW1000
    return 0;
}
```

**一句话理解：** SPI 是全双工的，每发一个字节就收一个字节。写操作时收到的是垃圾数据（忽略），读操作时发的是 0x00（占位）。

```c
// 从 DW1000 读数据：先发"命令头"，再发空字节同时读取返回数据
int readfromspi(uint16_t headerLength, const uint8_t *headerBuffer,
                uint32_t readlength, uint8_t *readBuffer)
{
    uint8_t spi_TmpBuffer[BUFFLEN];

    GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);   // CS 拉低

    // header + read 一起发，header 部分发真实地址，read 部分发 0x00
    for (i = 0; i < total; i++) {
        SPI_I2S_SendData(SPI1, (i < headerLength) ? headerBuffer[i] : 0x00);
        spi_TmpBuffer[i] = SPI_I2S_ReceiveData(SPI1);  // 收到的数据存起来
    }

    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);     // CS 拉高
    memcpy(readBuffer, &spi_TmpBuffer[headerLength], readlength); // 跳过 header，只取数据
    return 0;
}
```

**一句话理解：** 读操作 = 发地址 + 继续发空字节让 DW1000 有时间回传数据。

### Decawave 官方库（deca_device.c）——黑盒使用

这个文件是 Decawave 公司提供的，你**不需要读懂内部实现**，只需要知道它的 API 做什么：

| API 函数 | 干什么 | 在哪被调用 |
|---------|--------|-----------|
| `dwt_initialise()` | 初始化 DW1000 芯片 | `instance_common.c:instance_init()` |
| `dwt_configure()` | 配置信道、速率、前导码 | `instance_common.c:instance_config()` |
| `dwt_writetxdata()` | 把要发的数据写入 DW1000 的 TX 缓冲区 | `instance_tag.c` / `instance_anch.c` |
| `dwt_starttx()` | 启动发送 | 同上 |
| `dwt_rxenable()` | 打开接收机 | 同上 |
| `dwt_readrxtimestamp()` | 读取接收时间戳（40bit） | 回调函数中 |
| `dwt_readtxtimestamp()` | 读取发送时间戳（40bit） | 回调函数中 |
| `dwt_setrxtimeout()` | 设置接收超时 | 同上 |
| `dwt_setcallbacks()` | 注册中断回调函数 | `instance_common.c:instance_init()` |
| `dwt_setdelayedtrxtime()` | 设置延迟发送/接收时间 | 同上 |

**一句话理解：** 这些 API 就是"帮你操作 DW1000 寄存器的封装函数"，你调它就行，不用管它内部怎么 SPI 读写。

---

## 五、DW1000 中断机制——事件驱动模型

### 中断怎么触发的

DW1000 芯片在以下事件发生时，会把 IRQ 引脚拉高，触发 STM32 的外部中断：

```
DW1000 事件                    IRQ 触发         回调函数
──────────────────────────────────────────────────────
发送完成 (TX Done)       →    EXTI5      →    tx_conf_cb()
接收成功 (RX OK, CRC对)  →    EXTI5      →    rx_ok_cb_tag() 或 rx_ok_cb_anch()
接收超时 (RX Timeout)    →    EXTI5      →    rx_to_cb_tag() 或 rx_to_cb_anch()
接收错误 (RX Error)      →    EXTI5      →    rx_err_cb_tag() 或 rx_err_cb_anch()
```

### 中断回调函数注册（instance_common.c:instance_init()）

```c
if(inst_mode == ANCHOR)
    dwt_setcallbacks(tx_conf_cb, rx_ok_cb_anch, rx_to_cb_anch, rx_err_cb_anch);
else
    dwt_setcallbacks(tx_conf_cb, rx_ok_cb_tag, rx_to_cb_tag, rx_err_cb_tag);
```

**关键理解：** 回调函数在**中断里执行**，所以它们只做"记录事件"，不做复杂计算。复杂计算在主循环的 `while(1)` 里通过状态机完成。

### 事件队列机制

回调函数把事件放入队列，主循环从队列取事件：

```
中断回调 → instance_putevent(dw_event, type) → 写入队列
主循环   → instance_getevent()                → 从队列读取
主循环   → instance_peekevent()               → 窥探队列头部事件类型
```

这是一个典型的**生产者-消费者模型**：中断是生产者，主循环是消费者。

---

## 六、UWB TWR 测距原理——项目的核心中的核心

### 什么是 TWR（Two-Way Ranging，双向测距）

**一句话白话：** 标签发一个包给基站，基站回一个包，通过"信号来回花了多久"算出距离。原理和雷达一样，只不过用的是 UWB 脉冲而不是电磁波。

### TWR 时序图（必须能画出来）

```
标签 (Tag)                                    基站 (Anchor)
    |                                              |
    |---[POLL]----T1(发)-------------------------->|  T2(收)
    |                                              |
    |            处理时间                            |
    |                                              |
    |<---[RESP]----T3(发)-------------------------|  T4(收)
    |                                              |
    |                                              |
    |---[FINAL]---T5(发)-------------------------->|  T6(收)
    |   (携带 T1, T4, T5)                           |
    |                                              |
    |                                    基站算 ToF = calc_tof(...)
```

### ToF 计算公式（instance_anch.c:calc_tof()）

```c
int32 calc_tof(uint8 *messageData, uint64 anchorRespTxTime,
               uint64 tagFinalRxTime, uint64 tagPollRxTime, uint8 shortAdd_idx)
{
    // 从 FINAL 消息中取出所有时间戳
    memcpy(&tagPollTxTime,   &(messageData[PTXT]), 5);   // T1: 标签发 POLL 的时间
    memcpy(&anchorRespRxTime,&(messageData[index]), 5);   // T4: 基站收 POLL 的时间
    memcpy(&tagFinalTxTime,  &(messageData[FTXT]), 5);    // T5: 标签发 FINAL 的时间
    // anchorRespTxTime = T3: 基站发 RESP 的时间（基站自己记录的）
    // tagFinalRxTime   = T6: 基站收 FINAL 的时间（基站自己记录的）

    // 计算四个时间差
    Ra = (anchorRespRxTime - tagPollTxTime);    // T4-T1: 从标签发 POLL 到基站收到 POLL
    Db = (anchorRespTxTime - tagPollRxTime);    // T3-T2: 从基站收 POLL 到基站发 RESP
    Rb = (tagFinalRxTime - anchorRespTxTime);   // T6-T3: 从基站发 RESP 到基站收 FINAL
    Da = (tagFinalTxTime - anchorRespRxTime);   // T5-T4: 从基站收 POLL 到标签发 FINAL

    // TWR 公式（消除时钟偏移）
    tof = (Ra×Rb - Da×Db) / (Rb + Db + Ra + Da);

    return tof;  // 单位是 DW1000 的时间单位（约 15.65 皮秒）
}
```

**一句话理解这个公式：** 四个时间差的交叉乘积除以总和，可以精确消除发送端和接收端的时钟不同步问题。这是 DS-TWR（Double-Sided TWR）的经典公式。

### 距离 = ToF × 光速（instance_common.c:instance_calculate_rangefromTOF()）

```c
int instance_calculate_rangefromTOF(int idx, uint32 tofx)
{
    tofi = (int32) tofx;
    if (tofi > 0x7FFFFFFF)
        tofi -= 0x80000000;    // 处理负值

    tof = tofi * DWT_TIME_UNITS;           // 转换成秒（DWT_TIME_UNITS ≈ 15.65e-12 秒）
    distance = tof * SPEED_OF_LIGHT;        // 距离 = 时间 × 光速

    // 天线延迟校准补偿
    distance = distance - dwt_getrangebias(channel, distance, prf);

    inst_idist[idx] = distance;             // 存储距离（单位：米）
    return 1;
}
```

---

## 七、标签端 TWR 状态机（instance_tag.c）——标签怎么一步步完成测距

### 状态机全景图

```
TA_INIT → TA_TXE_WAIT ──(需要休眠)──→ TA_SLEEP_DONE → TA_TXE_WAIT
              │                              ↑
              │(不需要休眠)                    │(休眠时间到)
              ▼                              │
        TA_TXPOLL_WAIT_SEND ───────────────→ TA_TX_WAIT_CONF
              │                                    │
              │                                    ▼
              │                             TA_RX_WAIT_DATA
              │                              ├─ 收到 RESP → 继续等/发 FINAL
              │                              ├─ 超时 → 处理超时
              │                              └─ 收到 FINAL → 完成
              │                                    │
              ▼                                    ▼
        TA_TXFINAL_WAIT_SEND ──→ TA_TX_WAIT_CONF → TA_TXE_WAIT(休眠)
```

### 状态机逐状态详解

#### 1. TA_INIT — 初始化

```c
case TA_INIT:
    dwt_enableframefilter(DWT_FF_DATA_EN | DWT_FF_ACK_EN); // 只接收发给自己的数据帧
    dwt_seteui(inst->eui64);     // 设置 EUI 地址
    dwt_setpanid(inst->panID);   // 设置 PAN ID（0xDECA）
    dwt_setaddress16(inst->instanceAddress16);  // 设置 16bit 短地址

    inst->nextState = TA_TXPOLL_WAIT_SEND;  // 下一个状态：发 POLL
    inst->AppState = TA_TXE_WAIT;           // 先进入发送等待
    inst->instToSleep = TRUE;               // 标记需要先休眠
    inst->tagSleepTime_ms = inst->tagPeriod_ms;  // 休眠时间 = 一个测距周期
```

**一句话理解：** 初始化硬件，设置地址，然后准备进入"先休眠再发 POLL"的循环。

#### 2. TA_TXE_WAIT — 决定休眠还是发送

```c
case TA_TXE_WAIT:
    if(需要休眠) {
        inst->rangeNum++;  // 测距序号 +1
        inst->AppState = TA_SLEEP_DONE;  // 进入休眠等待
        // 上一轮测距结果在这里计算：
        if(inst->rxResponseMask != 0) {
            instance_calc_ranges(&inst->tofArray[0], ...);  // ToF → 距离
        }
    } else {
        inst->AppState = inst->nextState;  // 直接进入下一个状态（发 POLL）
    }
```

**一句话理解：** 这是一个"岔路口"——该休眠就休眠，该发数据就发数据。

#### 3. TA_SLEEP_DONE — 休眠等待

```c
case TA_SLEEP_DONE:
    // 等待定时器超时（tagSleepTime_ms 后自动唤醒）
    if(没到时间) break;  // 继续等
    // 到时间了：
    inst->instToSleep = FALSE;
    inst->AppState = inst->nextState;  // → TA_TXPOLL_WAIT_SEND
```

#### 4. TA_TXPOLL_WAIT_SEND — 发送 POLL 消息（★重点★）

```c
case TA_TXPOLL_WAIT_SEND:
    // 打包 POLL 消息
    inst->msg_f.messageData[FCODE] = RTLS_DEMO_MSG_TAG_POLL;  // 功能码 = 0x81
    inst->msg_f.messageData[POLL_RNUM] = inst->rangeNum;      // 测距序号
    inst->msg_f.destAddr = 0xFFFF;  // 广播给所有基站

    // 设置发送后自动开启接收机（等 RESP）
    dwt_setrxaftertxdelay(inst->tagRespRxDelay_sy);  // 发完后多久开接收
    inst->remainingRespToRx = MAX_ANCHOR_LIST_SIZE;   // 期望收到 4 个 RESP
    dwt_setrxtimeout(inst->fwto4RespFrame_sy);        // 接收超时时间
    inst->wait4ack = DWT_RESPONSE_EXPECTED;           // 发完自动开接收

    // 立即发送 POLL
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

    inst->AppState = TA_TX_WAIT_CONF;  // 等待发送完成确认
    inst->previousState = TA_TXPOLL_WAIT_SEND;
```

**一句话理解：** 把 POLL 消息打包好，广播出去，然后自动开启接收机等基站回 RESP。

#### 5. TA_TX_WAIT_CONF — 等待发送完成中断

```c
case TA_TX_WAIT_CONF:
    if(dw_event->type != DWT_SIG_TX_DONE) break;  // 还没发完，继续等

    if(上一个状态是 TA_TXPOLL_WAIT_SEND) {
        // 记录 POLL 发送时间戳
        inst->txu.txTimeStamp = dw_event->timeStamp;
        inst->tagPollTxTime32h = dw_event->timeStamp32h;

        // 计算 FINAL 的发送时间 = POLL 发送时间 + 固定延时
        tagCalculatedFinalTxTime = inst->txu.txTimeStamp + inst->pollTx2FinalTxDelay;
        inst->delayedTRXTime32h = tagCalculatedFinalTxTime >> 8;

        // 把 POLL 和 FINAL 的时间戳写入 FINAL 消息（后面发 FINAL 用）
        memcpy(&(inst->msg_f.messageData[FTXT]), &tagCalculatedFinalTxTime, 5);
        memcpy(&(inst->msg_f.messageData[PTXT]), &inst->txu.tagPollTxTime, 5);

        inst->AppState = TA_RX_WAIT_DATA;  // 进入接收等待
    }
```

**关键理解：** 发完 POLL 后，立刻计算 FINAL 该什么时候发（固定延时后），并把时间戳预先写入 FINAL 消息。这样 FINAL 发出去时，接收端就能知道所有时间戳。

#### 6. TA_RX_WAIT_DATA — 等待接收基站的 RESP（★最复杂★）

```c
case TA_RX_WAIT_DATA:
    switch(message) {
        case DWT_SIG_RX_OKAY:  // 收到数据
            switch(fcode) {
                case RTLS_DEMO_MSG_ANCH_RESP:  // 收到基站的 RESP
                    // 从 RESP 中取出上一轮的 ToF 结果
                    memcpy(&inst->tofArray[tof_idx], &messageData[TOFR], 4);
                    inst->rxResponseMask |= (0x1 << tof_idx);  // 标记该基站有效

                    if(dw_event->typePend == DWT_SIG_RX_PENDING) {
                        // 还有更多 RESP 要收，继续等
                    } else {
                        // 所有 RESP 收齐了，发 FINAL
                        inst->AppState = TA_TXFINAL_WAIT_SEND;
                    }
                    break;
            }
            break;

        case DWT_SIG_RX_TIMEOUT:  // 超时
            tag_process_rx_timeout(inst);  // 超时处理
            break;
    }
```

**一句话理解：** 一个一个收基站的 RESP，收齐了就发 FINAL。如果超时没收到，就直接发 FINAL 或重来。

#### 7. TA_TXFINAL_WAIT_SEND — 发送 FINAL 消息

```c
case TA_TXFINAL_WAIT_SEND:
    inst->msg_f.messageData[FCODE] = RTLS_DEMO_MSG_TAG_FINAL;  // 功能码 = 0x82
    inst->msg_f.messageData[VRESP] = inst->rxResponseMask;     // 哪些基站的 RESP 有效

    // FINAL 用延迟发送（时间是之前算好的）
    if(instance_send_delayed_frame(inst, DWT_START_TX_DELAYED)) {
        // 发送失败（时间已过），重新开始
        inst->AppState = TA_TXE_WAIT;
        inst->nextState = TA_TXPOLL_WAIT_SEND;
        inst->instToSleep = TRUE;
    } else {
        inst->AppState = TA_TX_WAIT_CONF;  // 等发送完成
    }
    inst->instToSleep = TRUE;  // 发完 FINAL 后进入休眠
```

**一句话理解：** FINAL 消息包含了所有时间戳（POLL 的发送时间、每个 RESP 的接收时间、FINAL 的发送时间），基站收到后就能算 ToF。

---

## 八、基站端 TWR 状态机（instance_anch.c）——基站怎么配合测距

### 基站的生命周期

```
TA_INIT → TA_RXE_WAIT → TA_RX_WAIT_DATA
                              ├─ 收到 POLL → 打包 RESP → 延时发送
                              ├─ 收到 RESP → 记录 ToF → 等 FINAL
                              └─ 收到 FINAL → calc_tof() → 输出距离
```

### 基站收到 POLL 后的处理（★核心★）

```c
case RTLS_DEMO_MSG_TAG_POLL:
    inst->twrMode = RESPONDER_T;  // 切换到"响应者"模式

    // 1. 打包 RESP 消息（包含上一轮的 ToF 结果）
    anch_prepare_anc2tag_response(sourceAddress, ...);

    // 2. 计算延时发送时间
    inst->delayedTRXTime32h = dw_event.timeStamp32h;  // 收到 POLL 的时间
    inst->remainingRespToRx = NUM_EXPECTED_RESPONSES;  // 还要收几个其他基站的 RESP

    // 3. 根据自己的编号决定什么时候发 RESP
    dw_event.typePend = anch_txresponse_or_rx_reenable();
```

### anch_txresponse_or_rx_reenable() — 关键调度函数

```c
uint8 anch_txresponse_or_rx_reenable(void)
{
    // 判断该不该轮到自己发 RESP
    if((inst->remainingRespToRx + inst->shortAdd_idx) == NUM_EXPECTED_RESPONSES) {
        sendResp = 1;  // 轮到我了！
    }

    inst->delayedTRXTime32h += inst->fixedReplyDelayAnc32h;  // 推进时间槽

    if(sendResp) {
        // 延时发送 RESP
        dwt_setdelayedtrxtime(inst->delayedTRXTime32h);
        dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED);
    } else {
        // 打开接收机，听其他基站的 RESP
        anch_enable_rx(inst->delayedTRXTime32h);
    }
}
```

**关键理解：** 4 个基站按编号（A0→A1→A2→A3）依次发 RESP，每个基站发完后自动开接收机听下一个基站的 RESP。这样标签一次就能收到所有基站的 RESP，效率很高。

### 基站收到 FINAL 后的处理

```c
case RTLS_DEMO_MSG_TAG_FINAL:
    // 从 FINAL 消息中取出所有时间戳
    // 调用 calc_tof() 计算 ToF
    tof = calc_tof(messageData, inst->txu.anchorRespTxTime,
                   dw_event->timeStamp, inst->tagPollRxTime, inst->shortAdd_idx);

    // 存储结果
    inst->tof[tag_index] = tof;
    inst->newRange = instance_calc_ranges(&inst->tofArray[0], ...);

    // 重新进入监听模式，等下一个标签的 POLL
    inst->AppState = TA_RXE_WAIT;
```

---

## 九、三边定位算法（trilateration.c）——从距离算坐标

### 算法原理（一句话）

> 我知道离 A、B、C 三个点各多远，那以每个点为圆心、距离为半径画三个圆，三个圆的交点就是我的位置。

### GetLocation() 函数入口

```c
int GetLocation(vec3d *best_solution, int use4thAnchor,
                vec3d* anchorArray, int *distanceArray)
{
    // anchorArray: 4 个基站的坐标 (x,y,z)
    // distanceArray: 到 4 个基站的距离 (mm)
    // use4thAnchor: 是否用第 4 个基站

    if(use4thAnchor == 0) {
        // 3 基站定位：选 3 个有效基站
        // 如果某个基站距离 < 0（无效），就跳过它
        if(distanceArray[3] < 0)      用 A0,A1,A2
        else if(distanceArray[0] < 0) 用 A1,A2,A3
        else if(distanceArray[1] < 0) 用 A0,A2,A3
        else if(distanceArray[2] < 0) 用 A0,A1,A3
    } else {
        // 4 基站定位：全部用上
    }

    result = deca_3dlocate(&o1, &o2, best_solution, ...);

    // 选择 z 坐标更小的解（假设标签在基站下方）
    if(o1.z <= o2.z) best_solution->z = o1.z;
}
```

### trilateration() 核心算法

算法分两步：

**第一步：用前 3 个球求两个交点**

```
已知：球心 p1, p2, p3 和半径 r1, r2, r3

1. 建立新坐标系：
   - ex = (p3-p1) / |p3-p1|  → x 轴
   - ey = (p3-p1 在 ex 上的投影之外的分量) / 模长 → y 轴
   - ez = ex × ey → z 轴（叉积）

2. 在新坐标系中解方程：
   x = (r1² - r2²) / (2h) + h/2
   y = (r1² - r3² + i²) / (2j) + j/2 - x×i/j
   z = √(r1² - x² - y²)     ← 可能有两个解（+z 和 -z）

3. 转回原坐标系：
   result1 = p1 + x×ex + y×ey + z×ez
   result2 = p1 + x×ex + y×ey - z×ez
```

**第二步：用第 4 个球消除歧义**

```
4. 计算 result1 和 result2 到第 4 个球心 p4 的距离
5. 选距离更接近 r4 的那个解作为 best_solution
6. 如果第 4 个球和前 3 个球的交线有交点，进一步修正
```

**一句话理解：** 3 个球交叉得到两个候选点（对称于三个球心构成的平面），第 4 个球用来选"对的那个"。

---

## 十、卡尔曼滤波（kalman.c）——平滑测距噪声

### 为什么需要卡尔曼滤波

UWB 测距有噪声，每次测出来的距离会跳来跳去。卡尔曼滤波的作用是：**把跳来跳去的测量值变成平滑的轨迹，同时保持对真实变化的响应速度。**

### 完整代码解读（只有 20 行有效代码）

```c
const float Q = 0.018;   // 过程噪声（系统模型的不确定性）
const float R = 0.542;   // 观测噪声（传感器测量误差）

float kalman[MAX_ANCHOR_LIST_SIZE][MAX_TAG_LIST_SIZE][2] = {0};
// [基站][标签][0] = 上次最优估计值 (x_last)
// [基站][标签][1] = 上次估计误差协方差 (p_last)

float kalman_filter(int kalman_val, int anc_num, int tag_num)
{
    // ===== 预测阶段 =====
    x_mid = kalman[anc_num][tag_num][0];       // 预测值 = 上次的最优值（假设不变）
    p_mid = kalman[anc_num][tag_num][1] + Q;   // 预测协方差 = 上次协方差 + 过程噪声

    // ===== 更新阶段 =====
    kg = p_mid / (p_mid + R);                  // 卡尔曼增益
    x_now = x_mid + kg * (kalman_val - x_mid); // 最优值 = 预测 + 增益 × (测量 - 预测)
    p_now = (1 - kg) * p_mid;                  // 更新协方差

    // ===== 保存 =====
    kalman[anc_num][tag_num][0] = x_now;
    kalman[anc_num][tag_num][1] = p_now;

    return x_now;  // 返回滤波后的距离值
}
```

### 逐行白话翻译

| 代码 | 白话翻译 |
|------|---------|
| `x_mid = 上次最优值` | 我猜这次和上次差不多 |
| `p_mid = 上次协方差 + Q` | 但我不太确定，加点不确定性 |
| `kg = p_mid / (p_mid + R)` | 算一下我该多相信测量值（0~1 之间） |
| `x_now = x_mid + kg × (测量 - 预测)` | 最终结果 = 我的猜测 + 信任度 × (测量值 - 我的猜测) |
| `p_now = (1 - kg) × p_mid` | 更新不确定性（越信任测量，不确定性越小） |

**Q 和 R 的关系：**
- Q 小（0.018）→ 系统变化慢，滤波器更相信历史值 → 输出更平滑
- R 大（0.542）→ 传感器噪声大，滤波器不太相信单次测量 → 输出更平滑
- 如果测量值突然跳变很大，kg 会变大，滤波器会更快跟踪

### 在 dw_main.c 中怎么用的

```c
if (s1switch & SWS1_KAM_MODE) {  // 拨码开关第 8 位打开卡尔曼滤波
    if (ANC_DIST[0] > 0) {
        if (A0_count > 20)
            ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);  // 前 20 次只记录不输出
        else
            kalman_filter(ANC_DIST[0], 0, taddr);  // 预热阶段
    }
    // ... 对 A1, A2, A3 同样处理
}
```

**一句话理解：** 前 20 次测距只让滤波器"学习"，不输出滤波结果；20 次之后才开始输出平滑后的距离值。

---

## 十一、CAN 通信——把定位结果发给主控板

### CAN 帧格式（dw_main.c）

```c
#define CAN_ID_UWB_DIST    0x100   // 帧 ID：距离数据
#define CAN_ID_UWB_LOC     0x101   // 帧 ID：坐标数据

// === 帧 1：4 个基站的距离（mm） ===
can_buf[0] = (ANC_DIST[0] >> 8) & 0xFF;  // A0 距离高字节
can_buf[1] = ANC_DIST[0] & 0xFF;          // A0 距离低字节
can_buf[2] = (ANC_DIST[1] >> 8) & 0xFF;  // A1 距离高字节
can_buf[3] = ANC_DIST[1] & 0xFF;          // ...
can_buf[4] = (ANC_DIST[2] >> 8) & 0xFF;
can_buf[5] = ANC_DIST[2] & 0xFF;
can_buf[6] = (ANC_DIST[3] >> 8) & 0xFF;
can_buf[7] = ANC_DIST[3] & 0xFF;
CAN1_SendData(CAN_ID_UWB_DIST, can_buf, 8);  // 发送

// === 帧 2：定位坐标（cm） ===
can_buf[0] = taddr;           // 标签地址
can_buf[1] = valid;           // 哪些基站有效（位掩码）
can_buf[2] = (loc_x >> 8);   // X 坐标高字节（cm）
can_buf[3] = loc_x & 0xFF;   // X 坐标低字节
can_buf[4] = (loc_y >> 8);   // Y 坐标高字节
can_buf[5] = loc_y & 0xFF;   // Y 坐标低字节
can_buf[6] = solve_ok;        // 定位是否成功
can_buf[7] = g_uwb_can_seq++; // 序号
CAN1_SendData(CAN_ID_UWB_LOC, can_buf, 8);   // 发送
```

**一句话理解：** 每次测距完成后，先发一帧"4 个基站的距离"，再发一帧"算出来的坐标"，通过 CAN 总线发给 F103 主控板。

---

## 十二、主循环怎么把这些串起来（dw_main.c）

### dw_main() 的 while(1) 循环

```c
while (1)
{
    IWDG_Feed();  // 喂看门狗

    // 1. 根据角色运行对应的状态机
    if (instance_mode == TAG)
        tag_run();      // 标签：发 POLL → 收 RESP → 发 FINAL → 休眠 → 循环
    else
        anch_run();     // 基站：等 POLL → 发 RESP → 等 FINAL → 算 ToF

    // 2. 检查是否有新的测距结果
    rx = instance_newrange();
    if (rx == TOF_REPORT_T2A)  // 标签到基站的测距完成
    {
        // 3. 取出 4 个基站的距离
        for (i = 0; i < 4; i++)
            ANC_DIST[i] = instance_get_idist_mm(i);

        // 4. 可选：卡尔曼滤波
        if (s1switch & SWS1_KAM_MODE)
            ANC_DIST[i] = kalman_filter(ANC_DIST[i], i, taddr);

        // 5. 三边定位
        if (valid >= 0x07)  // 至少 3 个基站有效
            result = GetLocation(&report, use4thAnchor, &anchorArray[0], &Range_deca[0]);

        // 6. 通过 CAN 发送结果
        CAN1_SendData(CAN_ID_UWB_DIST, ...);  // 发距离
        CAN1_SendData(CAN_ID_UWB_LOC, ...);   // 发坐标
    }
}
```

---

## 十三、学习路线建议（按顺序读代码）

### 第一轮：建立整体认知（1 小时）

1. **读 `main.c`** — 知道程序从哪开始
2. **读 `dw_main.c` 的 `dw_main()` 函数** — 理解主循环在干什么
3. **读 `instance.h`** — 浏览所有数据结构和宏定义，建立词汇表

### 第二轮：理解 SPI 和 DW1000 通信（30 分钟）

4. **读 `deca_spi.c`** — 理解 SPI 读写的两个函数
5. **浏览 `deca_device_api.h`** — 知道 Decawave 库有哪些 API

### 第三轮：深入 TWR 测距（2 小时）

6. **读 `instance_tag.c:tag_app_run()`** — 标签端状态机，重点看 TA_TXPOLL、TA_RX_WAIT_DATA、TA_TXFINAL 三个状态
7. **读 `instance_anch.c:anch_app_run()`** — 基站端状态机，重点看收到 POLL 和 FINAL 后的处理
8. **读 `instance_anch.c:calc_tof()`** — ToF 计算公式
9. **读 `instance_common.c:instance_calculate_rangefromTOF()`** — ToF 转距离

### 第四轮：理解定位和滤波（1 小时）

10. **读 `trilateration.c:GetLocation()`** — 三边定位入口
11. **读 `trilateration.c:trilateration()`** — 核心算法（理解两球交叉的几何过程）
12. **读 `kalman.c`** — 卡尔曼滤波（20 行代码，逐行理解）

### 第五轮：理解 CAN 输出（30 分钟）

13. **读 `can.c`** — CAN 初始化和发送
14. **读 `dw_main.c` 中 CAN 发送部分** — 理解帧格式

### 第六轮：复习和串联（1 小时）

15. **再读一遍 `dw_main.c` 的 `while(1)`** — 这次你能理解每一行了
16. **画一张完整的数据流图** — 从 SPI 到 CAN 输出

---

## 十四、常见面试问题参考

**Q: DW1000 的时间戳精度是多少？**
> DW1000 内部时钟频率约 63.897 GHz，时间单位 `DWT_TIME_UNITS` ≈ 15.65 皮秒（10^-12 秒）。对应距离精度约 4.7 毫米。

**Q: 为什么用 DS-TWR 而不是 SS-TWR？**
> SS-TWR（单边）需要发送端和接收端时钟完全同步，实际做不到。DS-TWR 通过两次往返的交叉乘积消除了时钟偏移。

**Q: 为什么需要天线延迟校准？**
> UWB 信号从芯片到天线再到空中有固定延时（几纳秒），不校准会导致测距值系统性偏大。`ANT_DELAY` 宏就是校准值。

**Q: 三边定位为什么有时失败？**
> 1. 有效基站不足 3 个
> 2. 基站几何分布不好（共线或太近，GDOP 大）
> 3. 测距误差太大，三个圆没有交点（`z < 0`）
> 算法中通过逐步扩大半径（`ovr_r1 += 0.10`）来容错。

**Q: CAN 为什么用 500Kbps？**
> 500Kbps 是 CAN 总线的常用速率，兼顾传输距离（可达 100m）和数据吞吐。项目中每秒发 2 帧（距离+坐标），数据量很小，500Kbps 绰绰有余。
