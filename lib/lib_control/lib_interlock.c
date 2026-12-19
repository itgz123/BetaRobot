#include "lib_interlock.h"

#ifndef LIB_INTERLOCK_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_INTERLOCK_USED

bool LibInterlockInit(LibInterlockInstance_s *inst, const LibInterlockRule_s *rules, size_t count)
{
    if (inst == NULL)
    {
        return false;
    }
    *inst = (LibInterlockInstance_s){0};
    if (rules == NULL || count == 0u || count > 32u)
    {
        return false;
    }
    uint32_t used = 0u;
    for (size_t index = 0; index < count; ++index)
    {
        const uint32_t bit = rules[index].reason;
        if (rules[index].check == NULL || bit == 0u || (bit & (bit - 1u)) != 0u || (used & bit) != 0u)
        {
            return false;
        }
        used |= bit;
    }
    inst->rules = rules;
    inst->count = count;
    return true;
}

LibInterlockResult_s LibInterlockUpdate(LibInterlockInstance_s *inst, const void *snapshot)
{
    LibInterlockResult_s result = {0};
    if (inst == NULL || inst->rules == NULL || snapshot == NULL)
    {
        return result;
    }
    for (size_t index = 0; index < inst->count; ++index)
    {
        const LibInterlockRule_s *rule = &inst->rules[index];
        if (rule->check(snapshot))
        {
            result.active |= rule->reason;
        }
    }
    result.valid = true;
    result.allowed = result.active == 0u;
    result.entered = result.active & ~inst->active;
    result.cleared = inst->active & ~result.active;
    inst->active = result.active;
    return result;
}

#endif
