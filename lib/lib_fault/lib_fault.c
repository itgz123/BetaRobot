#include "lib_fault.h"
#include <stddef.h>

#ifndef LIB_FAULT_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_FAULT_USED

bool LibFaultInit(LibFaultInstance_s *inst, const LibFaultConfig_s *cfg)
{
    if (inst == NULL)
    {
        return false;
    }
    if (cfg == NULL || cfg->recovery < LIB_FAULT_AUTO || cfg->recovery > LIB_FAULT_LATCH)
    {
        *inst = (LibFaultInstance_s){0};
        return false;
    }
    *inst = (LibFaultInstance_s){.cfg = *cfg};
    return true;
}

LibFaultResult_s LibFaultUpdate(LibFaultInstance_s *inst, bool asserted, bool acknowledge, uint64_t now_us)
{
    if (inst == NULL || inst->cfg.recovery == 0)
    {
        return (LibFaultResult_s){.blocked = true};
    }
    const bool was_active = inst->filter.value;
    const bool was_blocked = was_active || inst->latched;
    const bool active = LibSignalDebounceUpdate(&inst->filter, asserted, now_us, inst->cfg.assert_delay_us, inst->cfg.clear_delay_us);
    if (active && !was_active)
    {
        if (inst->occurrence_count == 0u)
        {
            inst->first_time_us = now_us;
        }
        if (inst->occurrence_count < UINT32_MAX)
        {
            ++inst->occurrence_count;
        }
        inst->last_time_us = now_us;
        inst->latched = inst->cfg.recovery != LIB_FAULT_AUTO;
    }
    if (inst->latched && inst->cfg.recovery == LIB_FAULT_ACK)
    {
        if (!active && !asserted && inst->ack_ready && acknowledge)
        {
            inst->latched = false;
        }
        inst->ack_ready = !active && !asserted && !acknowledge;
    }
    const bool blocked = active || inst->latched;
    return (LibFaultResult_s){
        .valid = true, .active = active, .latched = inst->latched, .blocked = blocked, .entered = blocked && !was_blocked, .cleared = !blocked && was_blocked};
}

#endif
