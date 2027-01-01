#include "lib_motor_power.h"
#include <math.h>

int8_t LibMotorPowerInit(LibMotorPowerInstance_s *inst, const LibMotorPowerConfig_s *cfg)
{
    if (!inst || !inst->rls || inst->rls->dim != 3 || !cfg)
        return -1;
    inst->initialized = 0u;
    if (!isfinite(cfg->kt_init_nm_per_a) || !isfinite(cfg->k1_init_w_per_radps) ||
        !isfinite(cfg->k2_init_w_per_a2) || !isfinite(cfg->k3_idle_w) ||
        !isfinite(cfg->kt_scale_nm_per_a) || !(cfg->kt_scale_nm_per_a > 0.0f) ||
        !isfinite(cfg->k1_scale_w_per_radps) || !(cfg->k1_scale_w_per_radps > 0.0f) ||
        !isfinite(cfg->k2_scale_w_per_a2) || !(cfg->k2_scale_w_per_a2 > 0.0f))
        return -1;
    const float theta_init[3] = {
        cfg->kt_init_nm_per_a / cfg->kt_scale_nm_per_a,
        cfg->k1_init_w_per_radps / cfg->k1_scale_w_per_radps,
        cfg->k2_init_w_per_a2 / cfg->k2_scale_w_per_a2,
    };
    const LibRls_Config_s rls_cfg = {
        .lambda = cfg->lambda,
        .p_init = cfg->p_init,
        .p_min = cfg->p_min,
        .p_max = cfg->p_max,
        .param_min = cfg->param_min,
        .param_max = cfg->param_max,
        .innovation_limit = cfg->innovation_limit_w,
        .fail_policy = LIB_RLS_FAIL_FREEZE,
        .theta_init = theta_init,
    };
    if (LibRlsInit(inst->rls, &rls_cfg) != LIB_RLS_OK)
        return -1;
    inst->cfg = *cfg;
    inst->initialized = 1u;
    return 0;
}

void LibMotorPowerReset(LibMotorPowerInstance_s *inst)
{
    if (inst && inst->initialized)
        (void)LibRlsReset(inst->rls);
}

void LibMotorPowerSetK3(LibMotorPowerInstance_s *inst, float k3_idle_w)
{
    if (inst && inst->initialized && isfinite(k3_idle_w))
        inst->cfg.k3_idle_w = k3_idle_w;
}

static void PowerFillParams(const LibMotorPowerInstance_s *inst, LibMotorPowerOutput_s *out)
{
    out->kt_nm_per_a = inst->rls->theta[0] * inst->cfg.kt_scale_nm_per_a;
    out->k1_w_per_radps = inst->rls->theta[1] * inst->cfg.k1_scale_w_per_radps;
    out->k2_w_per_a2 = inst->rls->theta[2] * inst->cfg.k2_scale_w_per_a2;
    out->k3_idle_w = inst->cfg.k3_idle_w;
    out->update_count = inst->rls->update_count;
    out->frozen = inst->rls->frozen;
}

void LibMotorPowerUpdate(LibMotorPowerInstance_s *inst, const LibMotorPowerInput_s *in, LibMotorPowerOutput_s *out)
{
    if (!out)
        return;
    *out = (LibMotorPowerOutput_s){.status = LIB_RLS_ERR_ARG};
    if (!inst || !inst->initialized)
        return;
    PowerFillParams(inst, out);
    if (!in || !in->count || !in->current_a || !in->speed_radps || !isfinite(in->power_meas_w))
        return;

    float iw = 0.0f, abs_omega = 0.0f, i2 = 0.0f;
    for (size_t i = 0; i < in->count; ++i)
    {
        const float current = in->current_a[i], speed = in->speed_radps[i];
        if (!isfinite(current) || !isfinite(speed))
            return;
        iw += current * speed;
        abs_omega += fabsf(speed);
        i2 += current * current;
    }
    const LibMotorPowerConfig_s *cfg = &inst->cfg;
    out->status = inst->rls->status;
    if (cfg->update_enable && in->valid && !inst->rls->frozen)
    {
        const float phi[3] = {cfg->kt_scale_nm_per_a * iw, cfg->k1_scale_w_per_radps * abs_omega,
                              cfg->k2_scale_w_per_a2 * i2};
        out->status = LibRlsUpdate(inst->rls, phi, in->power_meas_w - cfg->k3_idle_w);
        out->updated = (uint8_t)(out->status == LIB_RLS_OK);
        out->innovation_w = inst->rls->last_innovation;
        PowerFillParams(inst, out);
    }
    out->mechanical_w = out->kt_nm_per_a * iw;
    out->speed_loss_w = out->k1_w_per_radps * abs_omega;
    out->copper_loss_w = out->k2_w_per_a2 * i2;
    out->predicted_power_w = out->mechanical_w + out->speed_loss_w + out->copper_loss_w + out->k3_idle_w;
    out->valid = (uint8_t)isfinite(out->predicted_power_w);
}
