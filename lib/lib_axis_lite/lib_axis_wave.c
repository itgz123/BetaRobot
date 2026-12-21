/** @file lib_axis_wave.c
 *  @brief 三种力矩激励的无状态取样函数。输入为相对时间，停止条件和注入上限由实验层检查。
 */
#include "lib_axis_lite.h"
#include "lib_math.h"
#include <math.h>

/**
 * @brief 计算线性扫频力矩 (Nm)，elapsed 是从扫频开始经过的秒数，区间外返回 0。
 * @note 相位是瞬时频率对时间的积分，式中的 0.5 来自积分，不是把扫频范围减半。
 */
float AxisLiteChirp(const ChirpParam_s *params, float elapsed)
{
    if (!params || !(params->duration > 0.0f) || !(elapsed >= 0.0f && elapsed <= params->duration))
        return 0.0f;
    const float fraction = elapsed / params->duration;
    const float frequency = params->start_freq + 0.5f * (params->end_freq - params->start_freq) * fraction;
    const float end = params->amplitude_end > 0.0f ? params->amplitude_end : params->amplitude_start;
    return (params->amplitude_start + (end - params->amplitude_start) * fraction) * Lib_Math_Sin(M_2PI * frequency * elapsed);
}

/**
 * @brief 计算等幅谐波叠加力矩 (Nm)。用正弦求和公式代替逐频循环，耗时不随频点数线性增加。
 * @note elapsed 单位为秒，按 duration 周期重复。整周期处各正弦均为零，直接返回 0 避免除零。
 */
float AxisLiteMultiSine(const MultiSineParam_s *params, float elapsed)
{
    if (!params || !(params->duration > 0.0f) || !isfinite(elapsed) || elapsed < 0.0f)
        return 0.0f;
    const float half = M_PI * remainderf(elapsed, params->duration) / params->duration;
    const float denominator = Lib_Math_Sin(half);
    const float count = (float)params->num_freqs;
    if (denominator == 0.0f)
        return 0.0f;
    return params->amplitude * Lib_Math_Sin(count * half) * Lib_Math_Sin((count + 1.0f) * half) / denominator;
}

/**
 * @brief 按 elapsed (s) 选取逐频单音的频点及局部时间，每个频点从零相位开始，间隔期返回 0 Nm。
 * @note 此函数周期重复；只发一轮的结束判断由 AxisExperimentNext 负责。
 */
float AxisLiteSweep(const SineSweepParam_s *params, float elapsed)
{
    if (!params || !params->num_freqs || !(params->duration > 0.0f) || !isfinite(elapsed) || elapsed < 0.0f)
        return 0.0f;
    const float slot = params->duration + fmaxf(params->interval, 0.0f);
    const float phase = fmodf(elapsed, slot * (float)params->num_freqs);
    const float index = floorf(phase / slot);
    const float local = phase - index * slot;
    const float frequency = params->start_freq + index * params->freq_step;
    return local < params->duration && frequency > 0.0f ? params->amplitude * Lib_Math_Sin(M_2PI * frequency * local) : 0.0f;
}
