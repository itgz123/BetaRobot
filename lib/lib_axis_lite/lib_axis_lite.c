/** @file lib_axis_lite.c
 *  @brief 统一实现模型前馈、可替换的闭环、力矩陷波和最终限幅。单次控制从 AxisLiteStep 读起。
 */
#include "lib_axis_lite.h"
#include "lib_math.h"
#include <math.h>
#include <stddef.h>

/**
 * @brief 根据采样频率、中心频率、Q 和衰减深度生成二阶陷波器，只在初始化时计算系数。
 * @note 未配置或深度为 0 表示旁路。中心频率须低于采样率一半，系数不稳定时拒绝启用。
 * @return true 表示旁路或系数有效；false 表示配置不合法，轴初始化失败。
 */
static bool InitNotch(AxisNotch_s *filter, const AxisNotchConfig_s *cfg)
{
    if (!cfg || cfg->depth_db == 0.0f)
        return true;
    if (!isfinite(cfg->sample_hz) || !isfinite(cfg->frequency_hz) || !isfinite(cfg->quality) || !isfinite(cfg->depth_db) || cfg->depth_db < 0.0f ||
        cfg->frequency_hz <= 0.0f || cfg->frequency_hz >= 0.5f * cfg->sample_hz || cfg->quality <= 0.0f)
        return false;
    const float omega = M_2PI * cfg->frequency_hz / cfg->sample_hz;
    const float alpha = sinf(omega) / (2.0f * cfg->quality);
    const float beta = alpha * powf(10.0f, -cfg->depth_db / 20.0f);
    filter->b0 = (1.0f + beta) / (1.0f + alpha);
    filter->b1 = -2.0f * cosf(omega) / (1.0f + alpha);
    filter->b2 = (1.0f - beta) / (1.0f + alpha);
    filter->a2 = (1.0f - alpha) / (1.0f + alpha);
    filter->enabled = fabsf(filter->a2) < 1.0f && fabsf(filter->b1) < 1.0f + filter->a2;
    return filter->enabled;
}

/**
 * @brief 对输出侧合力矩 (Nm) 滤波，返回同单位结果。首拍按恒定输入稳态初始化，避免使能时产生瞬态。
 * @note 这里分子和分母的一阶系数相等，故可合并为 b1 × (input − output)，仅保存两项历史。
 */
static float FilterTorque(AxisNotch_s *filter, float input, bool first)
{
    if (!filter->enabled)
        return input;
    if (first)
    {
        filter->delay1 = (1.0f - filter->b0) * input;
        filter->delay2 = (filter->b2 - filter->a2) * input;
    }
    const float output = filter->b0 * input + filter->delay1;
    filter->delay1 = filter->b1 * (input - output) + filter->delay2;
    filter->delay2 = filter->b2 * input - filter->a2 * output;
    return output;
}

/**
 * @brief 校验模型和陷波参数、绑定闭环回调，成功时复位运行状态。减速比未填写时按 1 处理。
 * @note params 按指针保存，控制器上下文也不复制；两者的生命周期必须覆盖整个轴实例。
 */
bool AxisLiteInit(AxisLiteInstance *axis, AxisLiteParams_s *params, AxisLiteController_s controller, float dt_max, const AxisNotchConfig_s *notch)
{
    if (!axis || !params || !isfinite(dt_max) || dt_max < 0.0f || !isfinite(params->gear_ratio) || !isfinite(params->gravity) ||
        !isfinite(params->gravity_offset) || !isfinite(params->torque_bias) || !isfinite(params->inertia) || params->inertia < 0.0f ||
        params->friction_mode > AXIS_FRICTION_NONE || !isfinite(params->friction_speed_deadband) || params->friction_speed_deadband < 0.0f ||
        (params->friction_mode == AXIS_FRICTION_TANH && params->friction_speed_deadband == 0.0f) || !isfinite(params->friction_coulomb_pos) ||
        !isfinite(params->friction_coulomb_neg) || !isfinite(params->friction_viscous_pos) || !isfinite(params->friction_viscous_neg))
        return false;
    AxisLiteInstance next = {.params = params, .controller = controller, .dt_max = dt_max};
    if (!InitNotch(&next.notch, notch))
        return false;
    if (params->gear_ratio == 0.0f)
        params->gear_ratio = 1.0f;
    *axis = next;
    AxisLiteReset(axis);
    return true;
}

/**
 * @brief 清本拍输出、模型计算结果、滤波历史及当前闭环状态，不丢失配置，也不改变 Stage 进度。
 */
void AxisLiteReset(AxisLiteInstance *axis)
{
    if (!axis || !axis->params)
        return;
    axis->sample = (AxisLiteSample_s){0};
    axis->pending = false;
    axis->notch.delay1 = axis->notch.delay2 = 0.0f;
    axis->params->gravity_ff = axis->params->inertia_ff = axis->params->friction_ff = axis->params->total_ff = 0.0f;
    if (axis->controller.reset)
        axis->controller.reset(axis->controller.context);
}

/**
 * @brief 统一处理计算失败：丢弃待限幅请求并复位，返回 false，防止后续误发上一拍力矩。
 */
static bool FailStep(AxisLiteInstance *axis)
{
    AxisLiteReset(axis);
    return false;
}

/**
 * @brief 执行一拍控制：反馈换算 → 模型前馈 → 可选闭环 → 叠加注入 → 陷波 → 电机侧请求。
 * @return false 表示计算失败；DISABLED 是正常复位，返回 true 但 sample.valid 为 false。
 * @note 函数不下发电机。app 可先叠加机构力矩，再调用 AxisLiteLimitTorque 完成这一拍。
 */
bool AxisLiteStep(AxisLiteInstance *axis, const AxisLiteState_s *state, const AxisLiteCommand_s *command, float dt_s)
{
    if (!axis || !axis->params)
        return false;
    if (!command || command->mode > AXIS_CONTROL_POSITION)
        return FailStep(axis);
    if (command->mode == AXIS_CONTROL_DISABLED)
    {
        AxisLiteReset(axis);
        return true;
    }
    if (!state || !isfinite(dt_s) || dt_s < 0.0f || !isfinite(command->injection) || !isfinite(command->ref.position) || !isfinite(command->ref.speed) ||
        !isfinite(command->ref.acceleration) || !isfinite(state->position) || !isfinite(state->speed))
        return FailStep(axis);
    const bool first = !axis->sample.valid || axis->sample.mode != command->mode;
    if (first && axis->sample.valid)
        AxisLiteReset(axis);
    AxisLiteParams_s *params = axis->params;
    const float gear = params->gear_ratio;
    AxisLiteSample_s *sample = &axis->sample;
    *sample = (AxisLiteSample_s){.state = {state->position / gear, state->speed / gear, state->torque * gear},
                                 .ref = command->ref,
                                 .mode = command->mode,
                                 .dt = first ? 0.0f : (axis->dt_max > 0.0f ? fminf(dt_s, axis->dt_max) : dt_s),
                                 .injection = command->injection};
    /* 重力按实际物理角补偿；只有摩擦和惯量可以预览。提前整个参考会改变闭环误差。 */
    const float angle = command->gravity_angle ? *command->gravity_angle : sample->state.position;
    const AxisLiteRef_s *preview = command->preview ? command->preview : &command->ref;
    if (!isfinite(angle) || !isfinite(sample->state.speed) || !isfinite(sample->state.position) || !isfinite(preview->speed) ||
        !isfinite(preview->acceleration))
        return FailStep(axis);
    params->gravity_ff = command->disable_gravity ? 0.0f : AxisLiteGravity(angle, params->gravity, params->gravity_offset, params->torque_bias);
    params->friction_ff = command->gravity_only ? 0.0f : AxisLiteFriction(params, preview->speed);
    params->inertia_ff = command->gravity_only || command->disable_inertia ? 0.0f : params->inertia * preview->acceleration;
    params->total_ff = params->gravity_ff + params->inertia_ff + params->friction_ff;
    if (!isfinite(params->total_ff))
        return FailStep(axis);
    /* 闭环回调返回的已是“反馈 + 前馈”。力矩模式跳过回调，仍允许单独验证模型。 */
    float torque = params->total_ff;
    if (command->mode != AXIS_CONTROL_TORQUE)
    {
        if (!axis->controller.calculate)
            return FailStep(axis);
        torque = axis->controller.calculate(axis->controller.context, sample, params->total_ff);
        sample->feedback = torque - params->total_ff;
    }
    /* 先合成输出侧力矩并陷波，再除以减速比。app 后续叠加的机构力矩不经过该陷波器。 */
    sample->requested = FilterTorque(&axis->notch, torque + command->injection, first) / gear;
    if (!isfinite(sample->requested))
        return FailStep(axis);
    sample->valid = true;
    axis->pending = true;
    return true;
}

/**
 * @brief 将 app 合成后的电机侧总请求限幅，并把饱和前后的力矩换回输出侧，供闭环抗积分饱和。
 * @return 电机侧给定 (Nm)。没有成功 Step、同拍重复限幅或参数非法时复位并返回 0。
 * @note 此处处理最终合力矩，不是实验开始前对注入幅值的合法性检查。
 */
float AxisLiteLimitTorque(AxisLiteInstance *axis, float requested, float motor_limit, float backcalc_gain)
{
    if (!axis || !axis->pending || !isfinite(requested) || !isfinite(motor_limit) || motor_limit < 0.0f)
    {
        AxisLiteReset(axis);
        return 0.0f;
    }
    AxisLiteSample_s *sample = &axis->sample;
    axis->pending = false;
    if (sample->stage_motor_limit > 0.0f)
        motor_limit = fminf(motor_limit, sample->stage_motor_limit);
    sample->requested = requested;
    sample->applied = Lib_Math_Clamp(requested, -motor_limit, motor_limit);
    sample->saturated = sample->applied != requested;
    if (sample->saturated && sample->mode != AXIS_CONTROL_TORQUE && axis->controller.track)
    {
        const float gear = axis->params->gear_ratio;
        axis->controller.track(axis->controller.context, requested * gear, sample->applied * gear, backcalc_gain);
    }
    return sample->applied;
}
