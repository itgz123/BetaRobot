#include "lib_input.h"
#include "lib_math_scalar.h"

#ifndef LIB_INPUT_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_INPUT_USED

bool LibInputAxisUpdate(const LibInputAxisConfig_s *cfg, float raw, float *output)
{
    if (output == NULL)
    {
        return false;
    }
    *output = 0.0f;
    if (cfg == NULL || !Lib_Math_IsFinite(raw) || !Lib_Math_IsFinite(cfg->minimum) || !Lib_Math_IsFinite(cfg->center) || !Lib_Math_IsFinite(cfg->maximum) ||
        !(cfg->minimum < cfg->center && cfg->center < cfg->maximum) || !(cfg->deadzone >= 0.0f && cfg->deadzone < 1.0f) ||
        !(cfg->expo >= 0.0f && cfg->expo <= 1.0f) || !Lib_Math_IsFinite(cfg->scale))
    {
        return false;
    }
    const float span = raw < cfg->center ? cfg->center - cfg->minimum : cfg->maximum - cfg->center;
    if (!Lib_Math_IsFinite(span))
    {
        return false;
    }
    const float bounded = Lib_Math_Clamp(raw, cfg->minimum, cfg->maximum);
    const float normalized = (bounded - cfg->center) / span;
    const float magnitude = MAX(0.0f, Lib_Math_Fabs(normalized) - cfg->deadzone) / (1.0f - cfg->deadzone);
    const float curved = magnitude * (1.0f + cfg->expo * (magnitude * magnitude - 1.0f));
    *output = Lib_Math_CopySign(curved, normalized) * (cfg->reverse ? -cfg->scale : cfg->scale);
    return true;
}

bool LibInputSwitchInit(LibInputSwitchInstance_s *inst, const LibInputSwitchConfig_s *cfg)
{
    if (inst == NULL)
    {
        return false;
    }
    *inst = (LibInputSwitchInstance_s){0};
    if (cfg == NULL || cfg->thresholds == NULL || cfg->threshold_count == 0u || !Lib_Math_IsFinite(cfg->hysteresis) || cfg->hysteresis < 0.0f)
    {
        return false;
    }
    for (size_t index = 0; index < cfg->threshold_count; ++index)
    {
        const float threshold = cfg->thresholds[index];
        if (!Lib_Math_IsFinite(threshold + cfg->hysteresis) || !Lib_Math_IsFinite(threshold - cfg->hysteresis) ||
            (index > 0u && threshold - cfg->hysteresis <= cfg->thresholds[index - 1u] + cfg->hysteresis))
        {
            return false;
        }
    }
    inst->cfg = *cfg;
    return true;
}

bool LibInputSwitchUpdate(LibInputSwitchInstance_s *inst, float raw)
{
    if (inst == NULL || inst->cfg.thresholds == NULL)
    {
        return false;
    }
    inst->changed = false;
    if (!Lib_Math_IsFinite(raw))
    {
        inst->valid = false;
        return false;
    }
    const float margin = inst->valid ? inst->cfg.hysteresis : 0.0f;
    inst->previous = inst->position;
    while (inst->position < inst->cfg.threshold_count && raw >= inst->cfg.thresholds[inst->position] + margin)
    {
        ++inst->position;
    }
    while (inst->position > 0u && raw < inst->cfg.thresholds[inst->position - 1u] - margin)
    {
        --inst->position;
    }
    inst->changed = inst->valid && inst->previous != inst->position;
    inst->valid = true;
    return true;
}

LibInputButtonOutput_s LibInputButtonUpdate(LibInputButtonInstance_s *inst, const LibInputButtonConfig_s *cfg, bool raw, uint64_t now_us)
{
    LibInputButtonOutput_s output = {0};
    if (inst == NULL)
    {
        return output;
    }
    if (cfg == NULL || now_us < inst->last_us)
    {
        *inst = (LibInputButtonInstance_s){0};
        return output;
    }
    inst->last_us = now_us;
    const bool previous = inst->debounce.value;
    output.pressed = LibSignalDebounceUpdate(&inst->debounce, raw, now_us, cfg->debounce_us, cfg->debounce_us);
    output.rising = output.pressed && !previous;
    output.falling = !output.pressed && previous;
    if (output.rising)
    {
        inst->pressed_us = now_us;
        inst->long_sent = false;
    }
    if (output.pressed || output.falling)
    {
        output.hold_us = now_us - inst->pressed_us;
        if (!inst->long_sent && cfg->long_press_us != 0u && output.hold_us >= cfg->long_press_us)
        {
            output.long_press = true;
            inst->long_sent = true;
            inst->pending_click = false;
        }
    }
    if (output.falling && !inst->long_sent)
    {
        output.short_press = true;
        output.double_click = inst->pending_click && now_us - inst->click_us <= cfg->double_click_us;
        inst->pending_click = !output.double_click && cfg->double_click_us != 0u;
        inst->click_us = now_us;
    }
    return output;
}

#endif
