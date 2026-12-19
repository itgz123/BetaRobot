#include "lib_sequence.h"

#ifndef LIB_SEQUENCE_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_SEQUENCE_USED

bool LibSequenceInit(LibSequenceInstance_s *inst, const LibSequenceStep_s *steps, size_t count, void *ctx)
{
    if (inst == NULL)
    {
        return false;
    }
    *inst = (LibSequenceInstance_s){.status = LIB_SEQUENCE_FAILED};
    if (steps == NULL || count == 0u)
    {
        return false;
    }
    for (size_t index = 0; index < count; ++index)
    {
        if (steps[index].completed == NULL)
        {
            return false;
        }
    }
    *inst = (LibSequenceInstance_s){.steps = steps, .count = count, .ctx = ctx};
    return true;
}

LibSequenceStatus_e LibSequenceStatus(const LibSequenceInstance_s *inst)
{
    return inst != NULL && inst->steps != NULL ? inst->status : LIB_SEQUENCE_FAILED;
}

const LibSequenceStep_s *LibSequenceCurrent(const LibSequenceInstance_s *inst)
{
    return LibSequenceStatus(inst) == LIB_SEQUENCE_RUNNING ? &inst->steps[inst->index] : NULL;
}

bool LibSequenceStart(LibSequenceInstance_s *inst)
{
    if (LibSequenceStatus(inst) != LIB_SEQUENCE_IDLE)
    {
        return false;
    }
    inst->status = LIB_SEQUENCE_RUNNING;
    return true;
}

static void AbortStep(LibSequenceInstance_s *inst, LibSequenceStatus_e status)
{
    const LibSequenceStep_s *step = LibSequenceCurrent(inst);
    if (step != NULL)
    {
        inst->status = status;
        if (inst->entered && step->cancel != NULL)
        {
            step->cancel(inst->ctx);
        }
        inst->entered = false;
    }
}

void LibSequenceCancel(LibSequenceInstance_s *inst)
{
    AbortStep(inst, LIB_SEQUENCE_CANCELLED);
}

void LibSequenceReset(LibSequenceInstance_s *inst)
{
    if (inst != NULL && inst->steps != NULL)
    {
        LibSequenceCancel(inst);
        inst->index = 0u;
        inst->status = LIB_SEQUENCE_IDLE;
    }
}

LibSequenceStatus_e LibSequenceUpdate(LibSequenceInstance_s *inst, uint64_t now_us)
{
    const LibSequenceStep_s *step = LibSequenceCurrent(inst);
    if (step == NULL)
    {
        return LibSequenceStatus(inst);
    }
    if (!inst->entered)
    {
        inst->entered = true;
        inst->entered_us = now_us;
        if (step->enter != NULL)
        {
            step->enter(inst->ctx);
        }
    }
    if (now_us < inst->entered_us || (step->timeout_us != 0u && now_us - inst->entered_us >= step->timeout_us))
    {
        AbortStep(inst, LIB_SEQUENCE_TIMEOUT);
        return inst->status;
    }
    if (step->update != NULL)
    {
        step->update(inst->ctx);
    }
    if (step->failed != NULL && step->failed(inst->ctx))
    {
        AbortStep(inst, LIB_SEQUENCE_FAILED);
    }
    else if (step->completed(inst->ctx))
    {
        if (step->exit != NULL)
        {
            step->exit(inst->ctx);
        }
        inst->entered = false;
        if (++inst->index == inst->count)
        {
            inst->status = LIB_SEQUENCE_COMPLETED;
        }
    }
    return inst->status;
}

#endif
