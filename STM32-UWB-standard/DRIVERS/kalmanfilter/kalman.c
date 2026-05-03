#include <kalman.h>
#include "instance.h"
#include <math.h>

//表示过程的噪声（系统模型的不确定性），值较小（0.018）表示系统模型较为可靠
const float Q=0.018;     // Q （偏差）为高斯白噪声 不随时间变化 过程噪声协方差 (系统模型误差)

const float R=0.542;     // R  (偏差) 为高斯白噪声 不随时间变化 观测噪声协方差 (传感器测量误差)
//表示观测的噪声（传感器的测量误差），值较大（0.542）表示传感器测量噪声较大

float kalman[MAX_ANCHOR_LIST_SIZE][MAX_TAG_LIST_SIZE][2]={0};//anc tag x_last;p_last
//三维数组存储每个基站(anchor)-标签(tag)对的卡尔曼滤波状态，第一维：基站索引（0-3），第二维：标签索引，第三维：[0] = 上次状态估计值(x_last)，[1] = 上次估计误差协方差(p_last)

//为每个基站-标签对初始化协方差值为0.02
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


float kalman_filter(int kalman_val, int anc_num, int tag_num)
{
		float kg;          // kg 为 kalman filter 用于计算 最优值
		float x_mid;       // 当前的预测值
		float x_now;       // 当前的最优值
		float p_mid;       // 当前的协方差
		float p_now;       // 当前的最优协方差
	
    // 1. 预测阶段
    x_mid = kalman[anc_num][tag_num][0]; // 使用上次的状态估计
    p_mid = kalman[anc_num][tag_num][1] + Q; // 更新协方差（加上过程噪声）
    
    // 2. 更新阶段
    kg = p_mid / (p_mid + R); // 计算卡尔曼增益
    x_now = x_mid + kg * (kalman_val - x_mid); // 融合预测和测量
    p_now = (1 - kg) * p_mid; // 更新协方差

    // 3. 保存状态
    kalman[anc_num][tag_num][1] = p_now; // 保存新协方差
    kalman[anc_num][tag_num][0] = x_now; // 保存新状态
    
    return x_now; // 返回滤波后的值
}


