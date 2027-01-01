#ifndef LIB_MOTOR_POWER_H
#define LIB_MOTOR_POWER_H

#include "lib_rls.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 电机组 P = Kt Σ(Iω) + k1 Σ|ω| + k2 ΣI² + k3。组内各电机共用参数。 */
typedef struct
{
    float kt_init_nm_per_a, k1_init_w_per_radps, k2_init_w_per_a2;
    float kt_scale_nm_per_a, k1_scale_w_per_radps, k2_scale_w_per_a2;
    float k3_idle_w; /* 整组静态损耗，单独标定 */
    float lambda, p_init, p_min, p_max;
    float param_min, param_max; /* 归一化后的参数边界 */
    float innovation_limit_w;
    uint8_t update_enable;
} LibMotorPowerConfig_s;

typedef struct
{
    float power_meas_w;
    const float *current_a;   /* 电机侧电流和角速度同向为正，数组各有 count 项 */
    const float *speed_radps;
    size_t count;
    uint8_t valid; /* 调用方的量测更新许可，0 时仍预测 */
} LibMotorPowerInput_s;

typedef struct
{
    float kt_nm_per_a, k1_w_per_radps, k2_w_per_a2, k3_idle_w;
    float mechanical_w, speed_loss_w, copper_loss_w, predicted_power_w, innovation_w;
    LibRls_Status_e status;
    uint32_t update_count;
    uint8_t frozen, valid, updated;
} LibMotorPowerOutput_s;

typedef struct
{
    LibRls_Instance_s *rls;
    LibMotorPowerConfig_s cfg;
    uint8_t initialized;
} LibMotorPowerInstance_s;

/* 每组电机一个静态实例，三维 RLS 工作区由 lib_rls 绑定。 */
#define LIB_MOTOR_POWER_INSTANCE_DEF(name) \
    LIB_RLS_INSTANCE_DEF(name##_rls, 3); \
    static LibMotorPowerInstance_s name = {.rls = &name##_rls}

/* 调用方提供完整的模型和 RLS 配置，初始化后由实例保存副本。 */
int8_t LibMotorPowerInit(LibMotorPowerInstance_s *inst, const LibMotorPowerConfig_s *cfg);
void LibMotorPowerReset(LibMotorPowerInstance_s *inst);
void LibMotorPowerSetK3(LibMotorPowerInstance_s *inst, float k3_idle_w);
void LibMotorPowerUpdate(LibMotorPowerInstance_s *inst, const LibMotorPowerInput_s *in, LibMotorPowerOutput_s *out);

#ifdef __cplusplus
}
#endif
#endif
