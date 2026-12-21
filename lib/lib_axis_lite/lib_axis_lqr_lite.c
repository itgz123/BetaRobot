/** @file lib_axis_lqr_lite.c
 *  @brief 将通用 lib_lqr 适配为单轴位置闭环，使用与 PID 相同的模型、注入和最终限幅路径。
 */
#include "app_cfg.h"
#include "lib_axis_lqr_lite.h"
#include "lib_math.h"
#include <math.h>

#ifdef LIB_LQR_USED

/** @brief 清反馈工作区、积分及回退标记，保留离线整定的增益。 */
static void ResetLqr(void *context)
{
    AxisLqrLiteInstance *inst = context;
    LibLqrReset(&inst->feedback);
    inst->previous_integral = 0.0f;
    inst->integral_updated = false;
}

/**
 * @brief 按实测减参考构造位置/速度误差，环绕轴取最短角差，返回 ff − Kx (输出侧 Nm)。
 * @note 仅支持位置控制。LQI 使用固定 design_dt 积分；首拍 dt 为零时撤销这一步积分。
 * @return 不支持的模式或计算异常返回 NAN，由控制核丢弃请求。
 */
static float CalculateLqr(void *context, const AxisLiteSample_s *sample, float feedforward)
{
    AxisLqrLiteInstance *inst = context;
    if (sample->mode != AXIS_CONTROL_POSITION)
        return NAN;
    float error = sample->state.position - sample->ref.position;
    const float half = 0.5f * inst->config.wrap_range;
    if (half > 0.0f)
        error = Lib_Math_WrapAngle(error, -half, half);
    const float state[] = {error, sample->state.speed - sample->ref.speed};
    inst->previous_integral = inst->storage[0];
    float torque;
    if (LibLqrCalculate(&inst->feedback, state, NULL, &feedforward, &torque) != LIB_LQR_OK)
        return NAN;
    inst->integral_updated = sample->dt > 0.0f && inst->feedback.cfg.integral_dim;
    if (!inst->integral_updated && inst->feedback.cfg.integral_dim)
        inst->storage[0] = inst->previous_integral;
    return torque;
}

/**
 * @brief 限幅后修正 LQI 积分。若本拍积分力矩与残差 applied−requested 反向，说明加深饱和，先回退。
 * @note 积分到力矩的增益是 −K[2]。开启反算时把残差换回积分单位，最后限制积分幅值。
 */
static void TrackLqr(void *context, float requested, float applied, float gain)
{
    AxisLqrLiteInstance *inst = context;
    if (!inst->integral_updated)
        return;
    const float integral_gain = -inst->config.gain[2];
    const float residual = applied - requested;
    float integral = inst->storage[0];
    if ((integral - inst->previous_integral) * integral_gain * residual < 0.0f)
        integral = inst->previous_integral;
    if (isfinite(gain) && gain > 0.0f)
        integral += fminf(gain * inst->config.design_dt, 1.0f) * residual / integral_gain;
    inst->storage[0] = Lib_Math_Clamp(integral, -inst->config.integral_limit, inst->config.integral_limit);
}

/** @brief 在已有轴上安装 LQR/LQI 回调。状态顺序为位置、速度，映射 [1, 0] 表示只积分位置误差。 */
bool AxisLqrLiteBind(AxisLqrLiteInstance *inst, const AxisLqrLiteConfig_s *config, AxisLiteInstance *axis)
{
    static const float position_map[] = {1.0f, 0.0f};
    if (!inst || !config || !axis || !axis->params || !isfinite(config->design_dt) || config->design_dt <= 0.0f || !isfinite(config->wrap_range) ||
        config->wrap_range < 0.0f || !isfinite(config->integral_limit) || config->integral_limit < 0.0f ||
        (config->gain[2] != 0.0f && config->integral_limit == 0.0f))
        return false;
    inst->config = *config;
    const LibLqrConfig_s cfg = {.state_dim = 2,
                                .input_dim = 1,
                                .integral_dim = config->gain[2] != 0.0f,
                                .dt = config->design_dt,
                                .integral_map = position_map,
                                .integral_limit = &inst->config.integral_limit};
    if (LibLqrInit(&inst->feedback, &cfg, inst->config.gain, inst->storage, LIB_LQR_RUNTIME_SIZE(1, 1)) != LIB_LQR_OK)
        return false;
    axis->controller = (AxisLiteController_s){.context = inst, .calculate = CalculateLqr, .reset = ResetLqr, .track = TrackLqr};
    AxisLiteReset(axis);
    return true;
}

/** @brief 独立使用时先创建自有控制核，再走相同的 Bind 路径；任一初始化失败即返回 false。 */
bool AxisLqrLiteInit(AxisLqrLiteInstance *inst, const AxisLqrLiteConfig_s *config)
{
    if (!inst || !config)
        return false;
    inst->config = *config;
    if (!AxisLiteInit(&inst->axis, &inst->config.params, (AxisLiteController_s){0}, config->design_dt, &config->notch))
        return false;
    return AxisLqrLiteBind(inst, &inst->config, &inst->axis);
}

#endif
