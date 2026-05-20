/*
 * ============================================================================
 * 文件名：instance_calib.c
 * ============================================================================
 * 【文件功能】DW1000 射频配置参数和校准数据
 * 【在系统中的角色】
 *   调用者：instance_config() 中通过 txSpectrumConfig 数组引用
 *   作用：提供 DW1000 各信道的 TX 功率、PG_DELAY 和天线延迟默认值
 * 【核心数据】
 *   1. txSpectrumConfig[8] — 8 个信道的 TX 频谱配置（PG_DELAY + 功率）
 *   2. rfDelays[2]         — 默认天线延迟（PRF 16M 和 PRF 64M）
 *   3. instance_starttxtest() — 连续发送测试模式（用于频谱分析仪测量功率）
 * 【说明】这些参数由 Decawave 实验室测量得到，针对 EVB1000 开发板优化
 *         实际项目中需要根据硬件模块调整 ANT_DELAY（在 instance.h 中定义）
 * 【版权】Decawave 官方文件
 * ============================================================================
 */
#include "compiler.h"
#include "deca_device_api.h"
#include "instance.h"
#include "port.h"

#define DWT_PRF_64M_RFDLY   (514.462f)
#define DWT_PRF_16M_RFDLY   (513.9067f)

// -------------------------------------------------------------------------------------------------------------------

//The table below specifies the default TX spectrum configuration parameters... this has been tuned for DW EVK hardware units
//the table is set for smart power - see below in the instance_config function how this is used when not using smart power
const tx_struct txSpectrumConfig[8] =
{
	//Channel 0 ----- this is just a place holder so the next array element is channel 1
    {
            0x0,   //0
            {
                    0x0, //0
                    0x0 //0
            }
    },
    //Channel 1
    {
			0xc9,   //PG_DELAY
            {
                    0x15355575, //16M prf power
                    0x07274767 //64M prf power
            }

    },
    //Channel 2
    {
            0xc2,   //PG_DELAY
            {
                    0x15355575, //16M prf power
                    0x07274767 //64M prf power
            }
    },
    //Channel 3
    {
            0xc5,   //PG_DELAY
            {
                    0x0f2f4f6f, //16M prf power
                    0x2b4b6b8b //64M prf power
            }
    },
    //Channel 4
    {
            0x95,   //PG_DELAY
            {
                    0x1f1f3f5f, //16M prf power
                    0x3a5a7a9a //64M prf power
            }
    },
    //Channel 5
    {
            0xc0,   //PG_DELAY
            {
                    0x0E082848, //16M prf power
                    0x25456585 //64M prf power
            }
    },
    //Channel 6 ----- this is just a place holder so the next array element is channel 7
    {
            0x0,   //0
            {
                    0x0, //0
                    0x0 //0
            }
    },
    //Channel 7
    {
            0x93,   //PG_DELAY
            {
                    0x32527292, //16M prf power
                    0x5171B1d1 //64M prf power
            }
    }
};

//these are default antenna delays for EVB1000, these can be used if there is no calibration data in the DW1000,
//or instead of the calibration data
const uint16 rfDelays[2] = {
		(uint16) ((DWT_PRF_16M_RFDLY/ 2.0f) * 1e-9f / DWT_TIME_UNITS),//PRF 16
		(uint16) ((DWT_PRF_64M_RFDLY/ 2.0f) * 1e-9f / DWT_TIME_UNITS)
};


int instance_starttxtest(int framePeriod)
{
	//define some test data for the tx buffer
	uint8 msg[127] = "The quick brown fox jumps over the lazy dog. The quick brown fox jumps over the lazy dog. The quick brown fox jumps over the l";

	//NOTE: SPI frequency must be < 3MHz
	port_set_dw1000_slowrate();  //max SPI before PLLs configured is ~4M

	// the value here 0x1000 gives a period of 32.82 锟絪
	//this is setting 0x1000 as frame period (125MHz clock cycles) (time from Tx en - to next - Tx en)
	dwt_configcontinuousframemode(framePeriod);

	dwt_writetxdata(127, (uint8 *)  msg, 0) ;
	dwt_writetxfctrl(127, 0, 0);

    //to start the first frame - set TXSTRT
	dwt_starttx(DWT_START_TX_IMMEDIATE);

	//measure the power
	//Spectrum Analyser set:
	//FREQ to be channel default e.g. 3.9936 GHz for channel 2
	//SPAN to 1GHz
	//SWEEP TIME 1s
	//RBW and VBW 1MHz
	//measure channel power

	return DWT_SUCCESS ;
}

// -------------------------------------------------------------------------------------------------------------------
//extern instance_data_t instance_data[NUM_INST] ;

/* ==========================================================

Notes:

Previously code handled multiple instances in a single console application

Now have changed it to do a single instance only. With minimal code changes...(i.e. kept [instance] index but it is always 0.

Windows application should call instance_init() once and then in the "main loop" call instance_run().

*/
