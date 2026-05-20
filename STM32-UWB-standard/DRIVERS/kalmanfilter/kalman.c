#ifndef __BOARD_H
#define __BOARD_H

#include "stm32f10x.h"

/**********************************************************
*** ZDT_X42_V2.0步进闭环控制例程
*** 编写作者：ZHANGDATOU
*** 技术支持：张大头闭环伺服
*** 淘宝店铺：https://zhangdatou.taobao.com
*** CSDN博客：http s://blog.csdn.net/zhangdatou666
*** qq交流群：262438510
**********************************************************/

void nvic_init(void);
void clock_init(void);
void can_init(void);
void board_init(void);

#endif
 * ============================================================================
 */
#include <kalman.h>
#include "instance.h"
#include <math.h>

/*
 * Q（过程噪声协方差）：系统模型的不确定性
 * 值 0.018 较小，表示我们认为"相邻两次测量间距离变化不大"
 * 如果小车移动很快，可以适当增大 Q 让滤波器响应更快
 */
const float Q = 0.018;

/*
 * R（观测噪声协方差）：传感器测量的不确定性
 * 值 0.542 较大，表示 UWB 测距本身噪声较大
 * 如果 UWB 硬件精度高，可以减小 R 让滤波器更信任测量值
 */
const float R = 0.542;

/*
 * 卡尔曼滤波器状态数组
 * 维度：[基站编号][状态]
 * 状态 [0] = x_last：上次的最优估计值（滤波输出）
 * 状态 [1] = p_last：上次的估计误差协方差（不确定性）
 *
 * 每个基站维护独立的滤波状态，因为不同基站的噪声特性可能不同
 * 例如：基站在空旷位置测距稳定，被遮挡的基站噪声更大
 */
float kalman[MAX_ANCHOR_LIST_SIZE][2] = {0};

/*
 * 【函数】kalman_filter_Init
 * 【功能】初始化所有滤波器状态
 * 【操作】将所有基站的协方差 p 设为 0.02（初始不确定性）
 *        估计值 x 设为 0（后续会被第一个测量值覆盖）
 * 【调用时机】系统启动时调用一次
 */
void kalman_filter_Init(void)
{
    for (int j = 0; j < MAX_ANCHOR_LIST_SIZE; j++)
    {
        kalman[j][1] = 0.02; // 初始协方差，表示"初始时有一定不确定性"
    }
}

/*
 * 【函数】kalman_filter
 * 【功能】对一个测距值执行一步卡尔曼滤波
 * 【参数】
 *   kalman_val - 本次 UWB 原始测距值（单位：mm）
 *   anc_num    - 基站编号（0~3）
 * 【返回】滤波后的平滑距离值（单位：mm）
 *
 * 【算法步骤】
 *   1. 预测：x_mid = x_last（假设距离没变）
 *            p_mid = p_last + Q（不确定性增加）
 *   2. 更新：K = p_mid / (p_mid + R)（卡尔曼增益）
 *            x_now = x_mid + K × (kalman_val - x_mid)（修正预测）
 *            p_now = (1 - K) × p_mid（更新不确定性）
 *   3. 保存：x_last = x_now, p_last = p_now
 *
 * 【白话解释】
 *   第一步：猜这次距离和上次一样，但不太确定（加 Q）
 *   第二步：看测量值和猜的差多少，按比例修正（K 越大越信测量）
 *   第三步：记住这次的结果，下次用
 */
float kalman_filter(int kalman_val, int anc_num)
{
    float kg;      // 卡尔曼增益 K，决定"信预测还是信测量"
    float x_mid;   // 预测值 = 上次最优估计
    float x_now;   // 本次最优估计（输出）
    float p_mid;   // 预测协方差 = 上次协方差 + 过程噪声
    float p_now;   // 本次协方差

    // ===== 第一步：预测 =====
    // 预测值 = 上次的最优估计（假设系统状态没变化）
    x_mid = kalman[anc_num][0];
    // 预测不确定性 = 上次不确定性 + 过程噪声
    // 为什么加 Q？因为即使我们认为距离没变，但实际可能有微小变化，不确定性应该增加
    p_mid = kalman[anc_num][1] + Q;

    // ===== 第二步：更新 =====
    // 卡尔曼增益 K = 预测不确定性 / (预测不确定性 + 观测不确定性)
    // 当 p_mid >> R 时，K→1，完全相信测量值
    // 当 p_mid << R 时，K→0，完全相信预测值
    kg = p_mid / (p_mid + R);

    // 最优估计 = 预测值 + K × (测量值 - 预测值)
    // (kalman_val - x_mid) 是"新息"，即测量值与预测值的差异
    // K 控制我们接受多少新息来修正预测
    x_now = x_mid + kg * (kalman_val - x_mid);

    // 更新协方差：K 越大，不确定性下降越多
    p_now = (1 - kg) * p_mid;

    // ===== 第三步：保存状态，供下次使用 =====
    kalman[anc_num][1] = p_now; // 保存新协方差
    kalman[anc_num][0] = x_now; // 保存新状态

    return x_now; // 返回滤波后的平滑值
}
