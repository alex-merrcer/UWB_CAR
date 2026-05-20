/*
 * ============================================================================
 * 文件名：instance_common.c
 * ============================================================================
 * 【文件功能】UWB 测距系统的公共函数集，包含初始化、配置、事件管理、测距计算等
 * 【在系统中的角色】
 *   调用者：dw_main.c（主循环）、instance_tag.c（标签状态机）、instance_anch.c（基站状态机）
 *   被依赖：本文件提供所有模块共用的基础功能
 * 【核心函数】
 *   1. instance_init()       — 初始化 DW1000 和测距实例（注册回调、配置中断）
 *   2. instance_config()     — 配置 DW1000 信道、速率、功率、天线延迟
 *   3. instance_calculate_rangefromTOF() — 将飞行时间(ToF)转换为距离值
 *   4. tx_conf_cb()          — DW1000 发送完成中断回调
 *   5. 事件队列管理          — instance_putevent/getevent（中断与主循环间的通信）
 *   6. 距离表管理            — instance_cleardisttable/instance_get_idist
 * 【数据流】
 *   DW1000 中断 → 回调函数 → 事件队列 → 主循环 tag_run/anch_run 处理
 * ============================================================================
 */
#include "compiler.h"
#include "port.h"
#include "deca_device_api.h"
#include "deca_spi.h"
#include "instance.h"

extern double dwt_getrangebias(uint8 chan, float range, uint8 prf);

extern const uint16 rfDelays[2];
extern const tx_struct txSpectrumConfig[8];
instance_data_t instance_data[1];  /* 全局唯一的测距实例（整个系统只有 1 个） */

static double inst_tdist[MAX_TAG_LIST_SIZE];
static double inst_idist[MAX_ANCHOR_LIST_SIZE];
static double inst_idistraw[MAX_ANCHOR_LIST_SIZE];


/* @fn 	  instance_get_local_structure_ptr
 * @brief function to return the pointer to local instance data structure
 * */
instance_data_t* instance_get_local_structure_ptr(void)
{
	return &instance_data[0];
}


// -------------------------------------------------------------------------------------------------------------------
/* @fn 	  instance_convert_usec_to_devtimeu
 * @brief function to convert microseconds to device time
 * */
uint64 instance_convert_usec_to_devtimeu (double microsecu)
{
    uint64 dt;
    long double dtime;
    dtime = (microsecu / (double) DWT_TIME_UNITS) / 1e6;
    dt =  (uint64) (dtime);
    return dt;
}

/*
 * 【函数】instance_calculate_rangefromTOF
 * 【功能】将 DW1000 的飞行时间(ToF)原始值转换为距离（米）
 * 【算法】
 *   1. 将 32 位 ToF 值转为有符号数（处理负值情况）
 *   2. 转换为秒：tof_seconds = tof × DWT_TIME_UNITS（约 15.65ps）
 *   3. 计算距离：distance = tof_seconds × SPEED_OF_LIGHT（299702547 m/s）
 *   4. 应用距离偏差校准（查表修正系统误差）
 *   5. 应用天线延迟修正（如果使用智能功率模式）
 * 【参数】
 *   idx  - 基站索引（0~3），用于存储距离结果
 *   tofx - DW1000 返回的 ToF 原始值（40 位时间戳的差值）
 * 【返回】1 成功，0 失败（距离无效）
 */
int instance_calculate_rangefromTOF(int idx, uint32 tofx)
{
		instance_data_t* inst = instance_get_local_structure_ptr();
        double distance;
        double distance_to_correct;
        double tof;
        int32 tofi;

        // check for negative results and accept them making them proper negative integers
        tofi = (int32) tofx; // make it signed
        if (tofi > 0x7FFFFFFF)  // close up TOF may be negative
        {
            tofi -= 0x80000000;  
        }

        // convert device time units to seconds (as floating point)
        tof = tofi * DWT_TIME_UNITS;
        inst_idistraw[idx] = distance = tof * SPEED_OF_LIGHT;

        //for the 6.81Mb data rate we assume gating gain of 6dB is used,
        //thus a different range bias needs to be applied
        //if(inst->configData.dataRate == DWT_BR_6M8)
        if(inst->smartPowerEn)
        {
        	//1.31 for channel 2 and 1.51 for channel 5
        	if(inst->configData.chan == 5)
        	{
        		distance_to_correct = distance/1.51;
        	}
        	else //channel 2
        	{
        		distance_to_correct = distance/1.31;
			}
        }
        else
        {
        	distance_to_correct = distance;
        }

        distance = distance - dwt_getrangebias(inst->configData.chan, (float) distance_to_correct, inst->configData.prf);


        if ((distance < 0) || (distance > 20000.000))    // discard any results less than <0 cm or >20 km
            return 0;

        inst_idist[idx] = distance;

        inst->longTermRangeCount++;                          // for computing a long term average

    return 1;
}// end of calculateRangeFromTOF

void instance_set_tagdist(int tidx, int aidx)
{
	inst_tdist[tidx] = inst_idist[aidx];
}

double instance_get_tagdist(int idx)
{
	return inst_tdist[idx];
}

void instance_cleardisttable(int idx)
{
	inst_idistraw[idx] = 0;
	inst_idist[idx] = 0;
}

void instance_cleardisttableall(void)
{
	int i;

	for(i=0; i<MAX_ANCHOR_LIST_SIZE; i++)
	{
		inst_idistraw[i] = 0xffff;
		inst_idist[i] = 0xffff;
	}
}

// -------------------------------------------------------------------------------------------------------------------
// Set this instance role as the Tag, Anchor
/*void instance_set_role(int inst_mode)
{
    // assume instance 0, for this
    inst->mode =  inst_mode;                   // set the role
}
*/
int instance_get_role(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();

    return inst->mode;
}

int instance_newrange(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	int x = inst->newRange;
    inst->newRange = TOF_REPORT_NUL;
    return x;
}

int instance_newrangeancadd(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    return inst->newRangeAncAddress;
}

int instance_newrangetagadd(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    return inst->newRangeTagAddress;
}

int instance_newrangetim(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    return inst->newRangeTime;
}

// -------------------------------------------------------------------------------------------------------------------
// function to clear counts/averages/range values
//
void instance_clearcounts(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    int i= 0;

    dwt_configeventcounters(1); //enable and clear - NOTE: the counters are not preserved when in DEEP SLEEP

    inst->frameSN = 0;

    inst->longTermRangeCount  = 0;


    for(i=0; i<MAX_ANCHOR_LIST_SIZE; i++)
	{
    	inst->tofArray[i] = INVALID_TOF;
	}

    for(i=0; i<max_tag_num; i++)
	{
		inst->tof[i] = INVALID_TOF;
	}

} // end instanceclearcounts()


// -------------------------------------------------------------------------------------------------------------------
// function to initialise instance structures
//
// Returns 0 on success and -1 on error
/*
 * 【函数】instance_init
 * 【功能】初始化 DW1000 芯片和测距实例
 * 【步骤】
 *   1. 设置设备角色（TAG 或 ANCHOR）
 *   2. 初始化 DW1000（加载微代码）
 *   3. 配置 LED
 *   4. 清除计数器和距离表
 *   5. 配置中断（发送完成、接收成功、超时、错误）
 *   6. 注册回调函数（根据角色选择 Tag 或 Anchor 的回调）
 *   7. 配置 LNA/PA 模式
 * 【参数】inst_mode - TAG 或 ANCHOR
 * 【返回】0 成功，-1 失败
 */
int instance_init(int inst_mode)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    int result;

    inst->mode =  (INST_MODE)inst_mode;                                // assume listener,
    inst->twrMode = LISTENER;
    inst->AppState = TA_INIT;
    inst->instToSleep = FALSE;


    // Reset the IC (might be needed if not getting here from POWER ON)
    // ARM code: Remove soft reset here as using hard reset in the inittestapplication() in the main.c file
    //dwt_softreset();

	//this initialises DW1000 and uses specified configurations from OTP/ROM
    result = dwt_initialise(DWT_LOADUCODE);

    //this is platform dependent - only program if DW EVK/EVB
    dwt_setleds(3); //configure the GPIOs which control the leds on EVBs

    if (DWT_SUCCESS != result)
    {
        return (-1);   // device initialise has failed
    }

    instance_clearcounts();

    inst->wait4ack = 0;
    inst->instanceTimerEn = 0;

    instance_clearevents();

#if (DISCOVERY == 1)
    dwt_geteui(inst->eui64);
    inst->panID = 0xdada;
#else
    memset(inst->eui64, 0, ADDR_BYTE_SIZE_L);
    inst->panID = 0xdeca;
#endif
    inst->tagSleepCorrection_ms = 0;

    dwt_setdblrxbuffmode(0); //disable double RX buffer

    // if using auto CRC check (DWT_INT_RFCG and DWT_INT_RFCE) are used instead of DWT_INT_RDFR flag
    // other errors which need to be checked (as they disable receiver) are
    //dwt_setinterrupt(DWT_INT_TFRS | DWT_INT_RFCG | (DWT_INT_SFDT | DWT_INT_RFTO /*| DWT_INT_RXPTO*/), 1);
    dwt_setinterrupt(DWT_INT_TFRS | DWT_INT_RFCG | (DWT_INT_ARFE | DWT_INT_RFSL | DWT_INT_SFDT | DWT_INT_RPHE | DWT_INT_RFCE | DWT_INT_RFTO | DWT_INT_RXPTO), 1);

    if(inst_mode == ANCHOR)
    {
    	dwt_setcallbacks(tx_conf_cb, rx_ok_cb_anch, rx_to_cb_anch, rx_err_cb_anch);
    }
    else
    {
    	dwt_setcallbacks(tx_conf_cb, rx_ok_cb_tag, rx_to_cb_tag, rx_err_cb_tag);
    }

    inst->monitor = 0;

    //inst->lateTX = 0;
    //inst->lateRX = 0;

    inst->remainingRespToRx = -1; //initialise

    inst->rxResps = 0;

    dwt_setlnapamode(1, 1); //enable TX, RX state on GPIOs 6 and 5

    inst->delayedTRXTime32h = 0;

    return 0;
}


uint32 instance_readdeviceid(void)
{
    return dwt_readdevid();
}


// -------------------------------------------------------------------------------------------------------------------
//
// function to allow application configuration be passed into instance and affect underlying device operation
//
/*
 * 【函数】instance_config
 * 【功能】配置 DW1000 的通信参数和超帧时隙参数
 * 【配置内容】
 *   - 信道：CH2 或 CH5（由拨码开关选择）
 *   - 数据速率：110Kbps 或 6.8Mbps
 *   - 前导码长度：1024（110K）或 128（6.8M）
 *   - TX 功率：根据拨码开关选择高功率或低功率
 *   - 天线延迟：根据模块型号选择（ULM1/LD150/LD600）
 *   - 超帧参数：时隙长度、标签数量、Poll→Final 延迟
 */
void instance_config(instanceConfig_t *config, sfConfig_t *sfConfig, uint8_t s1switch)
{
	instance_data_t* inst = instance_get_local_structure_ptr();

    inst->configData.chan = config->channelNumber;
    inst->configData.rxCode =  config->preambleCode;
    inst->configData.txCode = config->preambleCode;
    inst->configData.prf = config->pulseRepFreq;
    inst->configData.dataRate = config->dataRate;
    inst->configData.txPreambLength = config->preambleLen;
    inst->configData.rxPAC = config->pacSize;
    inst->configData.nsSFD = config->nsSFD;
    inst->configData.phrMode = DWT_PHRMODE_STD;
    inst->configData.sfdTO = config->sfdTO;

    //the DW1000 will automatically use gating gain for frames < 1ms duration (i.e. 6.81Mbps data rate)
    //smartPowerEn should be set based on the frame length, but we can also use dtaa rate.
    if(inst->configData.dataRate == DWT_BR_6M8)
    {
        inst->smartPowerEn = 1;
    }
    else
    {
        inst->smartPowerEn = 0;
    }
	
    dwt_configure(&inst->configData);
	

	if(s1switch & SWS1_HPR_MODE)//第3拨码开关=on
	{
#if defined (ULM1) || defined (LD150)	//ULM1  LD150
		inst->configTX.power = 0x1F1F1F1F;//30.5dB_TXPOWER_gain no PA = -39dBm/500Mhz
#else//ULM1-LD600
		inst->configTX.power = 0X9C9C9C9C;//15dB_TXPOWER_gain with PA = 15dBm/500Mhz
#endif		
	}
	else//第3拨码开关=off
	{
		
#if defined (ULM1) || defined (LD150)	//ULM1  LD150
		inst->configTX.power = 0x9E9E9E9E;//20dB_TXPOWER_gain no PA = -50dBm/500Mhz
#else//ULM1-LD1
		inst->configTX.power = 0xC0C0C0C0;//0dB_TXPOWER_gain with PA = 0.95dBm/500Mhz
#endif	
	}

    inst->configTX.PGdly = txSpectrumConfig[config->channelNumber].pgDelay;
    dwt_configuretxrf(&inst->configTX);
#if defined (ULM1)	//ULM1 
	inst->txAntennaDelay = ULM1_ANT_DELAY;
#elif defined (LD150)	
	inst->txAntennaDelay = LD150_ANT_DELAY;//TXDELAY
#elif defined (LD600)
	inst->txAntennaDelay = LD600_ANT_DELAY;//TXDELAY
#endif

	dwt_setrxantennadelay(inst->txAntennaDelay);
	dwt_settxantennadelay(inst->txAntennaDelay);

    inst->rxAntennaDelay = inst->txAntennaDelay;

    if(config->preambleLen == DWT_PLEN_64) //if preamble length is 64
	{
    	port_set_dw1000_slowrate(); //reduce SPI to < 3MHz
		dwt_loadopsettabfromotp(0);
		port_set_dw1000_fastrate(); //increase SPI to max
    }

    inst->tagPeriod_ms = sfConfig->tagPeriod_ms; //set the Tag sleep time
	inst->sframePeriod_ms = sfConfig->sfPeriod_ms;
	inst->slotDuration_ms = sfConfig->slotDuration_ms;
	inst->tagSleepRnd_ms = sfConfig->slotDuration_ms;
	inst->numSlots = sfConfig->numSlots;

	//set the default response delays
	instance_set_replydelay(sfConfig->pollTxToFinalTxDly_us);

}

int instance_get_rnum(void) //get ranging number
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	return inst->rangeNum;
}

int instance_get_rnuma(int idx) //get ranging number
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	return inst->rangeNumA[idx];
}

int instance_get_rnumanc(int idx) //get ranging number
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	return inst->rangeNumAAnc[idx];
}

int instance_get_lcount(void) //get count of ranges used for calculation of lt avg
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    int x = inst->longTermRangeCount;

    return (x);
}

double instance_get_idist(int idx) //get instantaneous range
{
    double x;

    //idx &= (MAX_ANCHOR_LIST_SIZE - 1);

    x = inst_idist[idx];

    return (x);
}

double instance_get_idistraw(int idx) //get instantaneous range (uncorrected)
{
    double x;

    //idx &= (MAX_ANCHOR_LIST_SIZE - 1);

    x = inst_idistraw[idx];

    return (x);
}

int instance_get_idist_mm(int idx) //get instantaneous range
{
    int x;

    //idx &= (MAX_ANCHOR_LIST_SIZE - 1);

    x = (int)(inst_idist[idx]*1000);

    return (x);
}

int instance_get_idistraw_mm(int idx) //get instantaneous range (uncorrected)
{
    int x;

    //idx &= (MAX_ANCHOR_LIST_SIZE - 1);

    x = (int)(inst_idistraw[idx]*1000);

    return (x);
}

/* @fn 	  instanceSet16BitAddress
 * @brief set the 16-bit MAC address
 *
 */
void instance_set_16bit_address(uint16 address)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    inst->instanceAddress16 = address;       // copy configurations
}

/**
 * @brief this function configures the Frame Control and PAN ID bits
 */
void instance_config_frameheader_16bit(instance_data_t *inst)
{
    //set frame type (0-2), SEC (3), Pending (4), ACK (5), PanIDcomp(6)
    inst->msg_f.frameCtrl[0] = 0x1 /*frame type 0x1 == data*/ | 0x40 /*PID comp*/;

	//source/dest addressing modes and frame version
	inst->msg_f.frameCtrl[1] = 0x8 /*dest extended address (16bits)*/ | 0x80 /*src extended address (16bits)*/;

	inst->msg_f.panID[0] = (inst->panID) & 0xff;
	inst->msg_f.panID[1] = inst->panID >> 8;

    inst->msg_f.seqNum = 0;
}

/**
 * @brief this function writes DW TX Frame Control, Delay TX Time and Starts Transmission
 */
int instance_send_delayed_frame(instance_data_t *inst, int delayedTx)
{
    int result = 0;

    dwt_writetxfctrl(inst->psduLength, 0, 1);
    if(delayedTx == DWT_START_TX_DELAYED)
    {
        dwt_setdelayedtrxtime(inst->delayedTRXTime32h); //should be high 32-bits of delayed TX TS
    }

    //begin delayed TX of frame
    if (dwt_starttx(delayedTx | inst->wait4ack))  // delayed start was too late
    {
        result = 1; //late/error
    }
    else
    {
    	inst->timeofTx = portGetTickCnt();
        inst->monitor = 1;
    }
    return result;                                              // state changes
}

/*
 * 【函数】tx_conf_cb — DW1000 发送完成回调
 * 【触发时机】DW1000 发送完一帧数据后，通过 EXTI9_5 中断调用此函数
 * 【功能】
 *   1. 读取发送时间戳（用于后续 ToF 计算）
 *   2. 将发送完成事件放入事件队列
 *   3. 清除监控标志
 * 【注意】此函数在中断上下文中执行，应尽量简短
 */
void tx_conf_cb(const dwt_cb_data_t *txd)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	uint8 txTimeStamp[5] = {0, 0, 0, 0, 0};
	event_data_t dw_event;

	dw_event.uTimeStamp = portGetTickCnt();

	if(inst->twrMode == RESPONDER_B) //anchor has responded to a blink - don't report this event
	{
		inst->twrMode = LISTENER;
	}
#if(DISCOVERY == 1)
	else if (inst->twrMode == GREETER)
	{
		//don't report TX event ...
	}
#endif
	else
	{
		dwt_readtxtimestamp(txTimeStamp);
		instance_seteventtime(&dw_event, txTimeStamp);

		dw_event.rxLength = inst->psduLength;
		dw_event.type =  0;
		dw_event.typePend =  0;

		memcpy((uint8 *)&dw_event.msgu.frame[0], (uint8 *)&inst->msg_f, inst->psduLength);

		instance_putevent(dw_event, DWT_SIG_TX_DONE);
	}

	inst->monitor = 0;
}


void instance_seteventtime(event_data_t *dw_event, uint8* timeStamp)
{
	dw_event->timeStamp32l =  (uint32)timeStamp[0] + ((uint32)timeStamp[1] << 8) + ((uint32)timeStamp[2] << 16) + ((uint32)timeStamp[3] << 24);
	dw_event->timeStamp = timeStamp[4];
	dw_event->timeStamp <<= 32;
	dw_event->timeStamp += dw_event->timeStamp32l;
	dw_event->timeStamp32h = ((uint32)timeStamp[4] << 24) + (dw_event->timeStamp32l >> 8);
}


int instance_peekevent(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
    return inst->dwevent[inst->dweventPeek].type; //return the type of event that is in front of the queue
}

/*
 * 【函数】instance_putevent
 * 【功能】将事件放入事件队列（由中断回调函数调用）
 * 【参数】newevent - 事件数据，etype - 事件类型（DWT_SIG_TX_DONE 等）
 * 【注意】先复制数据，再设置类型标志，确保数据完整性
 */
void instance_putevent(event_data_t newevent, uint8 etype)
{
	instance_data_t* inst = instance_get_local_structure_ptr();

	//copy event
	inst->dwevent[inst->dweventIdxIn] = newevent;

	//set type - this makes it a new event (making sure the event data is copied before event is set as new)
	//to make sure that the get event function does not get an incomplete event
	inst->dwevent[inst->dweventIdxIn].type = etype;

	inst->dweventIdxIn++;

	if(MAX_EVENT_NUMBER == inst->dweventIdxIn)
	{
		inst->dweventIdxIn = 0;
	}
}

event_data_t dw_event_g;

/*
 * 【函数】instance_getevent
 * 【功能】从事件队列取出一个事件（由主循环 tag_run/anch_run 调用）
 * 【返回】事件数据指针，如果队列为空则返回 type=0 的空事件
 * 【注意】取出后清除队列中的事件，实现 FIFO 消费
 */
event_data_t* instance_getevent(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	int indexOut = inst->dweventIdxOut;
	if(inst->dwevent[indexOut].type == 0) //exit with "no event"
	{
		dw_event_g.type = 0;
		return &dw_event_g;
	}

	dw_event_g.typePend = inst->dwevent[indexOut].typePend;
	dw_event_g.rxLength = inst->dwevent[indexOut].rxLength;
	dw_event_g.timeStamp = inst->dwevent[indexOut].timeStamp;
	dw_event_g.timeStamp32l = inst->dwevent[indexOut].timeStamp32l;
	dw_event_g.timeStamp32h = inst->dwevent[indexOut].timeStamp32h;
	dw_event_g.uTimeStamp = inst->dwevent[indexOut].uTimeStamp;

	memcpy(&dw_event_g.msgu, &inst->dwevent[indexOut].msgu, sizeof(inst->dwevent[indexOut].msgu));

	dw_event_g.type = inst->dwevent[indexOut].type;

	inst->dwevent[indexOut].type = 0; //clear the event

	inst->dweventIdxOut++;
	if(MAX_EVENT_NUMBER == inst->dweventIdxOut) //wrap the counter
	{
		inst->dweventIdxOut = 0;
	}
	inst->dweventPeek = inst->dweventIdxOut; //set the new peek value

	return &dw_event_g;
}

void instance_clearevents(void)
{
	int i = 0;
	instance_data_t* inst = instance_get_local_structure_ptr();

	for(i=0; i<MAX_EVENT_NUMBER; i++)
	{
        memset(&inst->dwevent[i], 0, sizeof(event_data_t));
	}

	inst->dweventIdxIn = 0;
	inst->dweventIdxOut = 0;
	inst->dweventPeek = 0;

}


void instance_config_txpower(uint32 txpower)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	inst->txPower = txpower;

	inst->txPowerChanged = 1;

}

void instance_set_txpower(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	if(inst->txPowerChanged == 1)
	{
	    //Configure TX power
	    dwt_write32bitreg(0x1E, inst->txPower);

		inst->txPowerChanged = 0;
	}
}

void instance_config_antennadelays(uint16 tx, uint16 rx)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	inst->txAntennaDelay = tx;
	inst->rxAntennaDelay = rx;

	inst->antennaDelayChanged = 1;
}

void instance_set_antennadelays(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	if(inst->antennaDelayChanged == 1)
	{
		dwt_setrxantennadelay(inst->rxAntennaDelay);
		dwt_settxantennadelay(inst->txAntennaDelay);

		inst->antennaDelayChanged = 0;
	}
}


uint16 instance_get_txantdly(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	return inst->txAntennaDelay;
}

uint16 instance_get_rxantdly(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	return inst->rxAntennaDelay;
}

uint8 instance_validranges(void)
{
	instance_data_t* inst = instance_get_local_structure_ptr();
	uint8 x = inst->rxResponseMaskReport;
	inst->rxResponseMaskReport = 0; //reset mask as we have printed out the ToFs
	return x;
}





// -------------------------------------------------------------------------------------------------------------------
// function to set the fixed reply delay time (in us)
//
// This sets delay for RX to TX - Delayed Send, and for TX to RX delayed receive (wait for response) functionality,
// and the frame wait timeout value to use.  This is a function of data rate, preamble length, and PRF

extern uint8 dwnsSFDlen[];

float calc_length_data(float msgdatalen)
{
	instance_data_t* inst = instance_get_local_structure_ptr();

	int x = 0;

	x = (int) ceil(msgdatalen*8/330.0f);

	msgdatalen = msgdatalen*8 + x*48;

	//assume PHR length is 172308ns for 110k and 21539ns for 850k/6.81M
	if(inst->configData.dataRate == DWT_BR_110K)
	{
		msgdatalen *= 8205.13f;
		msgdatalen += 172308; // PHR length in nanoseconds

	}
	else if(inst->configData.dataRate == DWT_BR_850K)
	{
		msgdatalen *= 1025.64f;
		msgdatalen += 21539; // PHR length in nanoseconds
	}
	else
	{
		msgdatalen *= 128.21f;
		msgdatalen += 21539; // PHR length in nanoseconds
	}

	return msgdatalen;
}
void instance_set_replydelay(int delayus) //delay in us
{
	//instance_data_t *inst = &instance_data[0];
	instance_data_t* inst = instance_get_local_structure_ptr();

    int margin = 3000; //2000 symbols
    int respframe = 0;
    int respframe_sy = 0;
    int pollframe_sy = 0;
    int finalframeT_sy = 0;
    //int finalframeA_sy = 0;

	//configure the rx delay receive delay time, it is dependent on the message length
	float msgdatalen_resp = 0;
	float msgdatalen_poll = 0;
	//float msgdatalen_finalA = 0;
	float msgdatalen_finalT = 0;
	float preamblelen = 0;
	int sfdlen = 0;

	//Set the RX timeouts based on the longest expected message - the Final message
	//Poll = 13, Response = 20, Final = 44 bytes
	//msgdatalen = TAG_FINAL_MSG_LEN + FRAME_CRTL_AND_ADDRESS_S + FRAME_CRC;
	msgdatalen_resp = calc_length_data(ANCH_RESPONSE_MSG_LEN + FRAME_CRTL_AND_ADDRESS_S + FRAME_CRC);
	msgdatalen_poll = calc_length_data(TAG_POLL_MSG_LEN + FRAME_CRTL_AND_ADDRESS_S + FRAME_CRC);

	//msgdatalen_finalA = calc_length_data(ANCH_FINAL_MSG_LEN + FRAME_CRTL_AND_ADDRESS_S + FRAME_CRC);
	msgdatalen_finalT = calc_length_data(TAG_FINAL_MSG_LEN + FRAME_CRTL_AND_ADDRESS_S + FRAME_CRC);

	//SFD length is 64 for 110k (always)
	//SFD length is 8 for 6.81M, and 16 for 850k, but can vary between 8 and 16 bytes
	sfdlen = dwnsSFDlen[inst->configData.dataRate];

	switch (inst->configData.txPreambLength)
    {
		case DWT_PLEN_4096 : preamblelen = 4096.0f; break;
		case DWT_PLEN_2048 : preamblelen = 2048.0f; break;
		case DWT_PLEN_1536 : preamblelen = 1536.0f; break;
		case DWT_PLEN_1024 : preamblelen = 1024.0f; break;
		case DWT_PLEN_512  : preamblelen = 512.0f; break;
		case DWT_PLEN_256  : preamblelen = 256.0f; break;
		case DWT_PLEN_128  : preamblelen = 128.0f; break;
		case DWT_PLEN_64   : preamblelen = 64.0f; break;
    }

	//preamble  = plen * (994 or 1018) depending on 16 or 64 PRF
	if(inst->configData.prf == DWT_PRF_16M)
	{
		preamblelen = (sfdlen + preamblelen) * 0.99359f;
	}
	else
	{
		preamblelen = (sfdlen + preamblelen) * 1.01763f;
	}

	respframe_sy = (DW_RX_ON_DELAY + (int)((preamblelen + ((msgdatalen_resp + margin)/1000.0f))/ 1.0256f));
	pollframe_sy = (DW_RX_ON_DELAY + (int)((preamblelen + ((msgdatalen_poll + margin)/1000.0f))/ 1.0256f));

	//finalframeA_sy = (DW_RX_ON_DELAY + (int)((preamblelen + ((msgdatalen_finalA + margin)/1000.0f))/ 1.0256f));
	finalframeT_sy = (DW_RX_ON_DELAY + (int)((preamblelen + ((msgdatalen_finalT + margin)/1000.0f))/ 1.0256f));

	//tag to anchor ranging consists of poll, 4xresponse and final
	//pollTx2FinalTxDelay delay is the time from start of sending of the poll to the start of sending of the final message
	//this is configured by the user with pollTxToFinalTxDly in sfConfig_t
	inst->pollTx2FinalTxDelay = instance_convert_usec_to_devtimeu (delayus);

	//the anchor to anchor ranging consist of A0 ranging to A1 and A2 and A1 ranging to A2
	//so there are a maximum of two responses, thus the poll to final delay can be shorter
	inst->pollTx2FinalTxDelayAnc = instance_convert_usec_to_devtimeu ((delayus >> 1) + RX_RESPONSE_TURNAROUND);

	//this is the delay the anchors 1, 2, etc.. will send the response back at...
	//anchor 2 will have the delay set to 2 * fixedReplyDelayAnc
	//andhor 3 will have the delay set to 3 * fixedReplyDelayAnc and so on...
	//this delay depends on how quickly the tag can receive and process the message from previous anchor
	//(and also the frame length of course)
	respframe = (int)(preamblelen + (msgdatalen_resp/1000.0f)); //length of response frame (micro seconds)
	if(inst->configData.dataRate == DWT_BR_110K)
	{
		//set the frame wait timeout time - total time the frame takes in symbols
		inst->fwtoTime_sy = respframe_sy + RX_RESPONSE_TURNAROUND + 400; //add some margin because of the resp to resp RX turn on time  0415
		inst->preambleDuration32h = (uint32) (((uint64) instance_convert_usec_to_devtimeu (preamblelen)) >> 8) + DW_RX_ON_DELAY; //preamble duration + 16 us for RX on
	}
	else
	{
		//set the frame wait timeout time - total time the frame takes in symbols
		inst->fwtoTime_sy = respframe_sy + RX_RESPONSE_TURNAROUND ; //add some margin because of the resp to resp RX turn on time
		inst->preambleDuration32h = (uint32) (((uint64) instance_convert_usec_to_devtimeu (preamblelen)) >> 8) + DW_RX_ON_DELAY; //preamble duration + 16 us for RX on
	}

	inst->tagRespRxDelay_sy = RX_RESPONSE_TURNAROUND + respframe_sy - pollframe_sy;

	//anchors will reply after RX_RESPONSE_TURNAROUND time, also subtract 16 us for RX on delay
	inst->ancRespRxDelay_sy = RX_RESPONSE_TURNAROUND - DW_RX_ON_DELAY;

	inst->fixedReplyDelayAnc32h = ((uint64)instance_convert_usec_to_devtimeu (respframe + RX_RESPONSE_TURNAROUND) >> 8);

	inst->fwto4RespFrame_sy = respframe_sy;
	inst->fwto4FinalFrame_sy = finalframeT_sy + 200; //add some margin so we don't timeout too soon

	//RX Poll (from A0), the Final will come
	inst->anc1RespTx2FinalRxDelay_sy = ((delayus >> 1) + RX_RESPONSE_TURNAROUND) - (respframe_sy+RX_RESPONSE_TURNAROUND) - DW_RX_ON_DELAY - respframe;
    inst->anc2RespTx2FinalRxDelay_sy = (delayus >> 1) + RX_RESPONSE_TURNAROUND - 2*(respframe_sy+RX_RESPONSE_TURNAROUND) - DW_RX_ON_DELAY - respframe;

}

/* @fn 	  instance_calc_ranges
 * @brief calculate range for each ToF in the array, and return a mask of valid ranges
 * */
int instance_calc_ranges(uint32 *array, uint16 size, int reportRange, uint8* mask)
{
	int i;
	int newRange = TOF_REPORT_NUL;
	int distance = 0;

	for(i=0; i<size; i++)
	{
		uint32 tofx = array[i];
		if(tofx != INVALID_TOF) //if ToF == 0 - then no new range to report
		{
			distance = instance_calculate_rangefromTOF(i, tofx);
		}

		if(distance == 1)
		{
			newRange = reportRange;
		}
		else
		{
			//clear mask
			*mask &= ~(0x1 << i);
			instance_cleardisttable(i);
		}
		array[i] = INVALID_TOF;

		distance = 0;
	}

	return newRange;
}


