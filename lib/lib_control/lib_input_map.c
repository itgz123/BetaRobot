#include "lib_input_map.h"
#include "lib_math_scalar.h"

#ifndef LIB_INPUT_MAP_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_INPUT_MAP_USED

bool LibInputMapInit(LibInputMapInstance_s *inst, const LibInputMapRule_s *rules, size_t count, size_t input_count, size_t action_count)
{
    if (inst == NULL)
    {
        return false;
    }
    *inst = (LibInputMapInstance_s){0};
    if (rules == NULL || count == 0u)
    {
        return false;
    }
    for (size_t index = 0; index < count; ++index)
    {
        const LibInputMapRule_s *rule = &rules[index];
        if (rule->input >= input_count || rule->action >= action_count || (unsigned)rule->mode > LIB_INPUT_MAP_DELTA || !Lib_Math_IsFinite(rule->gain))
        {
            return false;
        }
    }
    *inst = (LibInputMapInstance_s){rules, count, input_count, action_count};
    return true;
}

static void ClearActions(float *actions, size_t count)
{
    for (size_t index = 0; index < count; ++index)
    {
        actions[index] = 0.0f;
    }
}

bool LibInputMapUpdate(const LibInputMapInstance_s *inst, const LibInputMapSample_s *inputs, size_t input_count, float *actions, size_t action_count)
{
    if (actions == NULL)
    {
        return false;
    }
    ClearActions(actions, action_count);
    if (inst == NULL || inst->rules == NULL || inputs == NULL || input_count != inst->input_count || action_count != inst->action_count)
    {
        return false;
    }
    for (size_t index = 0; index < inst->count; ++index)
    {
        const LibInputMapRule_s *rule = &inst->rules[index];
        const LibInputMapSample_s *sample = &inputs[rule->input];
        float value;
        switch (rule->mode)
        {
        case LIB_INPUT_MAP_AXIS:
            value = sample->axis;
            break;
        case LIB_INPUT_MAP_DELTA:
            value = sample->delta;
            break;
        case LIB_INPUT_MAP_LEVEL:
            value = sample->level ? 1.0f : 0.0f;
            break;
        case LIB_INPUT_MAP_RISING:
            value = sample->rising ? 1.0f : 0.0f;
            break;
        case LIB_INPUT_MAP_FALLING:
            value = sample->falling ? 1.0f : 0.0f;
            break;
        default:
            ClearActions(actions, action_count);
            return false;
        }
        actions[rule->action] += value * rule->gain;
        if (!Lib_Math_IsFinite(actions[rule->action]))
        {
            ClearActions(actions, action_count);
            return false;
        }
    }
    return true;
}

#endif
