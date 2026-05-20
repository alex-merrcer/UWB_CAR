# UWB 项目学习 Q&A 记录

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
判断角色：拨码开关 SW1 决定 TAG 还是 ANCHOR
 │  if ((s1switch & SWS1_ANC_MODE) == 0)  instance_mode = TAG;
 │  else                                   instance_mode = ANCHOR;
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
bit0   SWS1_ANC_MODE  0=TAG, 1=ANCHOR
bit1   SWS1_SHF_MODE  0=110Kbps, 1=6.8Mbps
bit2   SWS1_CHA_MODE  0=Channel2, 1=Channel5
bit3   SWS1_A3A_MODE  地址位3
bit4   SWS1_A2A_MODE  地址位2
bit5   SWS1_A1A_MODE  地址位1
bit6   SWS1_KAM_MODE  0=无滤波, 1=卡尔曼滤波
bit7   SWS1_HPR_MODE  0=20dB功率, 1=30dB功率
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

**卡尔曼滤波**（可选，拨码开关 SW6 控制）：

```c
// dw_main.c:396
if (s1switch & SWS1_KAM_MODE)  // 开启了卡尔曼滤波
{
    if (ANC_DIST[0] > 0) {
        if (A0_count > 20)  // 前 20 次只学习不输出
            ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);
        else
            kalman_filter(ANC_DIST[0], 0, taddr);  // 学习阶段
    }
    // A1, A2, A3 同理...
}
```

**为什么前 20 次只学习不输出？** 卡尔曼滤波器需要一段时间来"收敛"——初始状态不确定，滤波结果不准。前 20 次让它逐渐建立对距离的估计，之后才输出滤波后的值。

**三边定位**（`trilateration.c:GetLocation()`）：

```c
// dw_main.c:416
anchorArray[0].x = 0; anchorArray[0].y = 0;  // A0 在坐标原点
anchorArray[1].x = 2; anchorArray[1].y = 0;  // A1 在 (2,0)
anchorArray[2].x = 2; anchorArray[2].y = 2;  // A2 在 (2,2)
anchorArray[3].x = 0; anchorArray[3].y = 2;  // A3 在 (0,2)

if (valid >= 0x07)  // 至少 3 个基站有效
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

**三边定位原理**：已知 4 个基站的坐标和距离，求标签坐标。数学上是解 4 个圆的交点。`GetLocation()` 用最小二乘法求最优解。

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
| 卡尔曼滤波 | 平滑 UWB 测距噪声 | 前 20 次学习，之后才输出滤波值 |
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

所以 SS-TWR 在实际工程中**根本不能用**。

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
DW1000 芯片 ──► PCB 走线 ──► 天线 ──► 空中
                 │
                 └── 这段有固定延迟（约 513.9ns）
```

这个延迟约 513.9 纳秒（PRF 16M 模式），对应距离误差约 **154 米**！不校准的话，测距结果会系统性偏大。

**校准方法**：在 `instance_calib.c` 中定义了默认天线延迟：

```c
const uint16 rfDelays[2] = {
    (uint16)((DWT_PRF_16M_RFDLY / 2.0f) * 1e-9f / DWT_TIME_UNITS),  // PRF 16M
    (uint16)((DWT_PRF_64M_RFDLY / 2.0f) * 1e-9f / DWT_TIME_UNITS)   // PRF 64M
};
```

`DWT_PRF_16M_RFDLY = 513.9067ns` 是 Decawave 实验室测量的天线延迟值。这个值会在 `instance_config()` 中写入 DW1000 的 TX/RX 天线延迟寄存器。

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
| 天线延迟 | 信号从芯片到天线的固定延迟 | 不校准会有 154 米的系统误差 |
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
     │   p2                   │   p2
     │  ╱                     │  ╱
     │ ╱                      │ ╱
     │╱                       │╱
p1 ──┼── x            p1 ────┼──── ex (新 x 轴，指向 p3)
     │                        │
     │   p3                   │   p3

ex = (p3 - p1) / |p3 - p1|   → 指向 p3 的单位向量（新 x 轴）
ey = 垂直于 ex 的单位向量      → 在 p1-p2-p3 平面内（新 y 轴）
ez = ex × ey                  → 垂直于平面的法向量（新 z 轴）
```

在代码中（`trilateration.c:260`）：

```c
// ex = (p3 - p1) / |p3 - p1|  → 指向 p3 的单位向量
ex = vdiff(p3, p1);           // 向量 p1→p3
h = vnorm(ex);                // |p1→p3| 的长度
ex = vdiv(ex, h);             // 归一化为单位向量

// i = ex · (p3 - p1) = h  （p3 在 ex 方向上的投影长度）
t1 = vdiff(p3, p1);
i = dot(ex, t1);              // i = h（因为 ex 就是 p3-p1 的方向）

// ey = (p3-p1) 在垂直于 ex 方向上的分量，归一化
t2 = vmul(ex, i);             // t2 = p3-p1 在 ex 方向上的投影
ey = vdiff(t1, t2);           // ey = (p3-p1) - 投影 = 垂直分量
t = vnorm(ey);
ey = vdiv(ey, t);             // 归一化

// ez = ex × ey  → 垂直于 p1-p2-p3 平面的法向量
ez = cross(ex, ey);
```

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

if (valid >= 0x07)  // 至少 3 个基站有效
{
    if (valid == 0x0f)  // 4 个都有效
        result = GetLocation(&report, 1, &anchorArray[0], &Range_deca[0]);
    else                // 只有 3 个有效
        result = GetLocation(&report, 0, &anchorArray[0], &Range_deca[0]);
}

// report.x 和 report.y 就是标签的坐标（米）
```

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
| 局部坐标系 | 简化球面方程求解 | 以 p1 为原点，ex 指向 p3 |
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
    // 基站 0 的距离 > 0 才滤波（0 表示无效）
    if (ANC_DIST[0] > 0) {
        if (A0_count > 20)
            // 前 20 次：只喂数据让滤波器预热，不使用输出
            ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0, taddr);
        else
            // 20 次后：正常使用滤波输出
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
- `SWS1_KAM_MODE` 是拨码开关的一个位置
- 可以在硬件上开启/关闭卡尔曼滤波，方便调试
- 关闭时直接使用原始 UWB 距离，开启时使用滤波后的距离

**2. 无效距离过滤**
```c
if (ANC_DIST[0] > 0)
```
- `ANC_DIST[i] = -1` 表示该基站距离无效（测距失败）
- 无效值不送入滤波器，避免污染滤波状态

**3. 预热机制（前 20 次）**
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

前 20 次：滤波器还在"学习"阶段，输出可能不准
         → 只喂数据让它收敛，不用输出值
20 次后：滤波器已经稳定
         → 使用滤波输出作为最终距离
```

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
| 预热机制 | 前 20 次只喂数据不用输出 | `dw_main.c:398` |
| 拨码开关控制 | 可硬件开关滤波功能 | `dw_main.c:396` |
| 两层滤波 | 距离卡尔曼 + 坐标低通 | kalman.c + pose_estimator.c |

---

#### 十四、设计亮点

1. **三维状态数组设计**：每个基站-标签对维护独立的滤波状态，让滤波器能自动适应不同基站的噪声特性，避免"一刀切"
2. **拨码开关控制**：通过 `SWS1_KAM_MODE` 可以在硬件上开关滤波，方便对比滤波前后的效果，是很好的调试手段
3. **预热机制**：前 20 次测量只喂数据不用输出，让滤波器充分收敛后再使用，避免初始阶段的不准输出影响系统
4. **无效值过滤**：`ANC_DIST[i] > 0` 检查避免无效距离污染滤波状态
5. **强滤波策略**：Q/R ≈ 0.033，选择强滤波，说明项目优先考虑稳定性（油罐内低速场景）
6. **两层滤波架构**：距离层卡尔曼 + 坐标层低通，分工明确，既消除测距噪声又消除定位抖动
7. **代码极简**：整个滤波器只有 70 行代码，但效果显著，是"最小必要复杂度"的典范

