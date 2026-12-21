/** @file lib_axis_pid_compat.c
 *  @brief 把旧接口依赖的 DWT 计时和 VOFA 输出隔离在此。当前云台使用 Step + LimitTorque，不经过本文件。
 */
#include "lib_axis_pid_lite.h"

#if defined(LIB_AXIS_PID_LITE_USED) && defined(LIB_PID_USED) && !defined(LIB_AXIS_NO_LEGACY_IO)
#include "bsp_dwt.h"
#include "drv_vofa.h"

/** @brief 从 base 开始连续写入旧版 PID 的误差、P、I、D、前馈和输出六个通道，不负责发帧。 */
static void RecordPid(uint8_t base, const PIDInstance *pid)
{
    const float channels[] = {pid->error, pid->p_out, pid->i_out, pid->d_out, pid->feedforward_out, pid->output};
    for (uint8_t index = 0; index < 6; ++index)
        VofaSetChannel((uint8_t)(base + index), channels[index]);
}

/** @brief 从 DWT 微秒时间差求 dt，运行一拍并按位掩码填旧版遥测。首次调用或复位后 dt 为零。
 *  @return 电机侧力矩 (Nm)。实验在这里完成限幅；NORMAL 留给旧 app 叠加机构力矩后再限幅。
 */
float AxisPidLiteCalculate(AxisPidLiteInstance *inst, const AxisLiteState_s *state, const AxisLiteRef_s *ref)
{
    if (!inst)
        return 0.0f;
    const uint64_t now = DWT_GetTimeUs();
    const float elapsed = inst->clock_started && now > inst->last_calc_us ? (float)(now - inst->last_calc_us) * 1e-6f : 0.0f;
    inst->last_calc_us = now;
    inst->clock_started = true;
    float setref = AxisPidLiteStep(inst, state, ref, elapsed);
    if (inst->stages.stage != AXIS_LITE_STAGE_NORMAL)
        setref = AxisPidLiteLimitTorque(inst, setref, inst->stages.config.motor_limit, 0.0f);
    const AxisLiteSample_s *sample = &inst->axis.sample;
    if (inst->vofa_enable & AXIS_PID_LITE_VOFA_BASE)
    {
        const float channels[] = {sample->state.position,  sample->state.speed,     sample->state.torque,
                                  sample->ref.position,    sample->ref.speed,       sample->ref.acceleration,
                                  inst->params.gravity_ff, inst->params.inertia_ff, inst->params.friction_ff + sample->injection,
                                  inst->pos_pid.output,    inst->vel_pid.output,    setref};
        for (uint8_t index = 0; index < 12; ++index)
            VofaSetChannel((uint8_t)(inst->vofa_base_ch + index), channels[index]);
    }
    if (inst->vofa_enable & AXIS_PID_LITE_VOFA_POS_PID)
        RecordPid(inst->vofa_pos_pid_base_ch, &inst->pos_pid);
    if (inst->vofa_enable & AXIS_PID_LITE_VOFA_VEL_PID)
        RecordPid(inst->vofa_vel_pid_base_ch, &inst->vel_pid);
    return setref;
}

#endif /* LIB_AXIS_PID_LITE_USED && LIB_PID_USED */
