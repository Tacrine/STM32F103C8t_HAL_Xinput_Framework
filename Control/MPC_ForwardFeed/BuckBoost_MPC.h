#ifndef _BuckBoost_MPC_H_
#define _BuckBoost_MPC_H_


typedef struct
{
    float input;        // 当前输入电压
    float output;       // 前馈输出的占空比值
    float target;       // 设定的目标电压
    float full_duty;    // 满量程占空比比较值
    float k_ff;         // 前馈增益系数 (0~1.2)，默认1.0
} BuckBoost_MPC_t;

float Buck_MPC_Update(BuckBoost_MPC_t *gBuckMPC, float input);
float Boost_MPC_Update(BuckBoost_MPC_t *gBuckBoostMPC, float input);

#endif  // _BuckBoost_MPC_H_