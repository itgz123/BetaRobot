#include "lib_arbiter.h"

#ifndef LIB_ARBITER_STANDALONE
#include "app_cfg.h"
#endif

#ifdef LIB_ARBITER_USED

bool LibArbiterInit(LibArbiterInstance_s *inst, const LibArbiterRule_s *rules, size_t count)
{
    if (inst == NULL)
    {
        return false;
    }
    *inst = (LibArbiterInstance_s){.owner = LIB_ARBITER_NONE};
    if (rules == NULL || count == 0u)
    {
        return false;
    }
    for (size_t index = 0; index < count; ++index)
    {
        if (rules[index].source == LIB_ARBITER_NONE || rules[index].evaluate == NULL)
        {
            return false;
        }
    }
    inst->rules = rules;
    inst->count = count;
    return true;
}

LibArbiterResult_s LibArbiterUpdate(LibArbiterInstance_s *inst, const void *snapshot)
{
    LibArbiterResult_s result = {
        .status = LIB_ARBITER_ERROR,
        .previous = LIB_ARBITER_NONE,
        .owner = LIB_ARBITER_NONE,
        .matched_source = LIB_ARBITER_NONE,
    };
    if (inst == NULL || inst->rules == NULL)
    {
        return result;
    }

    result.previous = inst->owner;
    if (snapshot != NULL)
    {
        result.status = LIB_ARBITER_NO_MATCH;
        for (size_t index = 0; index < inst->count; ++index)
        {
            const LibArbiterRule_s *rule = &inst->rules[index];
            const LibArbiterVote_s vote = rule->evaluate(snapshot);
            if (vote.vote == LIB_ARBITER_SKIP)
            {
                continue;
            }
            result.matched_source = rule->source;
            result.reason = vote.reason;
            if (vote.vote == LIB_ARBITER_TAKE)
            {
                result.status = LIB_ARBITER_SELECTED;
                result.owner = rule->source;
            }
            else
            {
                result.status = (vote.vote == LIB_ARBITER_BLOCK) ? LIB_ARBITER_BLOCKED : LIB_ARBITER_ERROR;
            }
            break;
        }
    }
    result.changed = result.owner != result.previous;
    inst->owner = result.owner;
    return result;
}

#endif
