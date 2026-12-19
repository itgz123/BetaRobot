#include "lib_rearm.h"
#include <stddef.h>

#ifndef LIB_REARM_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_REARM_USED

bool LibRearmInit(LibRearmInstance_s *inst, LibRearmPolicy_e policy)
{
    if (inst == NULL)
    {
        return false;
    }
    *inst = (LibRearmInstance_s){0};
    if (policy < LIB_REARM_REQUIRE_RELEASE || policy > LIB_REARM_REQUIRE_CONFIRM)
    {
        return false;
    }
    inst->policy = policy;
    return true;
}

void LibRearmReset(LibRearmInstance_s *inst)
{
    if (inst != NULL)
    {
        inst->armed = false;
        inst->confirm_ready = false;
    }
}

LibRearmOutput_s LibRearmUpdate(LibRearmInstance_s *inst, const LibRearmInput_s *input)
{
    LibRearmOutput_s result = {0};
    if (inst == NULL || input == NULL || input->reset || !input->input_valid || !input->permission)
    {
        LibRearmReset(inst);
        return result;
    }
    if (!inst->armed)
    {
        switch (inst->policy)
        {
        case LIB_REARM_REQUIRE_RELEASE:
            inst->armed = input->released;
            result.waiting_release = !inst->armed;
            break;
        case LIB_REARM_REQUIRE_NEUTRAL:
            inst->armed = input->neutral;
            result.waiting_neutral = !inst->armed;
            break;
        case LIB_REARM_REQUIRE_CONFIRM:
            inst->armed = inst->confirm_ready && input->confirm;
            inst->confirm_ready = !input->confirm;
            result.waiting_confirm = !inst->armed;
            break;
        default:
            return result;
        }
    }
    result.armed = inst->armed;
    return result;
}

#endif
