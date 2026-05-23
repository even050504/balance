#ifndef __FEEDFORWARD_H
#define __FEEDFORWARD_H

#include "usbd_def.h"

typedef struct
{
    float Kv;
    float Ka;
    float Now_Disturbance;        // 当前扰动量
    float Last_Disturbance;       // 上一次的扰动量
    float Out;
    float Max_Out;
} FeedForward_t;


/**
 * @description: 前馈算法-初始化
 * @param {FeedForward_t} *FF
 * @param {float} Kv
 * @param {float} Ka
 * @param {float} Max_Out
 * @return {*}
 */
void FeedForward_Init(FeedForward_t *FF,float Kv,float Ka,float Max_Out);

/**
 * @description: 前馈算法-计算
 * @param {FeedForward_t} *FF
 * @param {float} dist
 * @return {*}
 */
float FeedForward_Cal(FeedForward_t *FF,float dist);

#endif
