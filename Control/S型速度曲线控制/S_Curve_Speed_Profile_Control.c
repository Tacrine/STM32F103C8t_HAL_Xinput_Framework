#include "S_Curve_Speed_Profile_Control.h"

/// @brief 定义S型速度曲线控制器结构体
volatile Tac_S_Curve_Controller S_Curve_Controller;

/// @brief 初始化S型速度曲线控制器
/// @param S_Curve_Controller S型速度曲线控制器结构体
void S_Curve_Controller_Init(Tac_S_Curve_Controller *S_Curve_Controller)
{
    S_Curve_Controller->Minus = 1.0;
    S_Curve_Controller->current = 0.0;
    S_Curve_Controller->target = 0.0;
    S_Curve_Controller->error = 0.0;
    S_Curve_Controller->step = 0.0;
}

/// @brief 更新并计算S型速度曲线控制器输出值
/// @param S_Curve_Controller S型速度曲线控制器结构体
/// @return S型速度曲线控制器输出值，该值为绝对值，需要根据目标做正负赋值处理
float S_Curve_Controller_Update(Tac_S_Curve_Controller *S_Curve_Controller) 
{
    S_Curve_Controller->error = S_Curve_Controller->target - S_Curve_Controller->current; //在该函数执行前需要外部传入结构体成员current
    S_Curve_Controller->step = expf(fabs(S_Curve_Controller->error) / S_Curve_Controller->Minus - 1.0f);
    return S_Curve_Controller->step;
}

/// @brief 全局初始化所有S型速度曲线控制器，位于主程序系统初始化部分
void S_Curve_Controller_All_Init(void)
{
    S_Curve_Controller_Init(&S_Curve_Controller);
    S_Curve_Controller_Init(&Position_Controll);
}

///IEEE-754 浮点数位操作速算,利用 IEEE-754 浮点数在内存中的指数位分布，通过整数加乘位运算拟合 e^X（Schraudolph 算法）。仅需一次乘法和一次加法即可完成计算。
static inline float fast_expf(float x) {
    // 限制输入范围，防止浮点溢出
    if (x > 88.0f) x = 88.0f;
    if (x < -88.0f) return 0.0f;

    union {
        float f;
        int32_t i;
    } eco;

    // 利用 12102203 (1/ln(2) * 2^23) 与指数偏移量快速拟合
    eco.i = (int32_t)(12102203.0f * x + 1064866805.0f);
    return eco.f;
}
