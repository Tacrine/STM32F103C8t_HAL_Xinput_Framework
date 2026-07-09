#include "BuckBoost_MPC.h"

/// @brief 效率查表指针，NULL表示不使用查表
/// @note 该参数在Buck_MPC.h中定义，这里只是定义了一个默认值
const float eta = 0.98f;

/// @brief 定义MPC参数结构体
volatile BuckBoost_MPC_t gBuckMPC={
    .input = 0.0f,
    .output = 0.0f,
    .target = 0.0f,
    .full_duty = 0.0f,
    .k_ff = 1.0f,
};
volatile BuckBoost_MPC_t gBoostMPC={
    .input = 0.0f,
    .output = 0.0f,
    .target = 0.0f,
    .full_duty = 0.0f,
    .k_ff = 0.98f,
};


/// @brief 更新Buck MPC前馈输出
/// @param gBuckMPC MPC参数结构体指针
/// @param input 当前输入电压
/// @return 计算得到的占空比值
float Buck_MPC_Update(BuckBoost_MPC_t *gBuckMPC, float input)
{
    gBuckMPC->input = input;

    if (gBuckMPC->input <= 0.0f) {
        gBuckMPC->output = 0.0f;
        return 0.0f;
    }

    gBuckMPC->output = (gBuckMPC->target / (gBuckMPC->input * eta)) * gBuckMPC->full_duty * gBuckMPC->k_ff;
    
    return gBuckMPC->output;
}


/// @brief 更新Boost MPC前馈输出
/// @param gBoostMPC MPC参数结构体指针
/// @param input 当前输入电压
/// @return 计算得到的占空比值
/// @note Boost拓扑: Vout = Vin*eta/(1-D) => D = 1 - Vin*eta/Vout
float Boost_MPC_Update(BuckBoost_MPC_t *gBoostMPC, float input)
{
    gBoostMPC->input = input;

    if (gBoostMPC->input <= 0.0f) {
        gBoostMPC->output = 0.0f;
        return 0.0f;
    }

    gBoostMPC->output = (1 - ((gBoostMPC->input * eta) / gBoostMPC->target)) * gBoostMPC->full_duty * gBoostMPC->k_ff;
    
    return gBoostMPC->output;
}
