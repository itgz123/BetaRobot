#include "lib_behavior.h"

#ifndef LIB_BEHAVIOR_STANDALONE
#include "app_cfg.h"
#endif
#ifdef LIB_BEHAVIOR_USED

bool LibBehaviorInit(LibBehaviorInstance_s *inst, const LibBehaviorNode_s *nodes, size_t count, void *ctx)
{
    if (inst == NULL)
    {
        return false;
    }
    *inst = (LibBehaviorInstance_s){0};
    if (nodes == NULL || count == 0u || nodes[0].span != count)
    {
        return false;
    }
    size_t parent = 0u;
    for (size_t index = 0; index < count; ++index)
    {
        const LibBehaviorNode_s *node = &nodes[index];
        while (parent != 0u && index == parent + nodes[parent].span)
        {
            parent = nodes[parent].parent;
        }
        if (node->parent != parent || node->span == 0u || node->span > parent + nodes[parent].span - index)
        {
            return false;
        }
        if (node->kind == LIB_BEHAVIOR_LEAF)
        {
            if (node->tick == NULL || node->span != 1u)
            {
                return false;
            }
        }
        else
        {
            if ((node->kind != LIB_BEHAVIOR_SELECTOR && node->kind != LIB_BEHAVIOR_SEQUENCE) || node->span < 2u || node->tick != NULL || node->cancel != NULL)
            {
                return false;
            }
            parent = index;
        }
    }
    inst->nodes = nodes;
    inst->ctx = ctx;
    return true;
}

void LibBehaviorReset(LibBehaviorInstance_s *inst)
{
    if (inst != NULL && inst->nodes != NULL)
    {
        const LibBehaviorNode_s *leaf = &inst->nodes[inst->cursor];
        if (inst->running && leaf->cancel != NULL)
        {
            leaf->cancel(inst->ctx);
        }
        inst->cursor = 0u;
        inst->running = false;
    }
}

LibBehaviorStatus_e LibBehaviorUpdate(LibBehaviorInstance_s *inst)
{
    if (inst == NULL || inst->nodes == NULL)
    {
        return LIB_BEHAVIOR_ERROR;
    }
    const LibBehaviorNode_s *nodes = inst->nodes;
    while (nodes[inst->cursor].kind != LIB_BEHAVIOR_LEAF)
    {
        ++inst->cursor;
    }
    const LibBehaviorStatus_e status = nodes[inst->cursor].tick(inst->ctx);
    if (status == LIB_BEHAVIOR_RUNNING)
    {
        inst->running = true;
        return status;
    }
    if (status != LIB_BEHAVIOR_SUCCESS && status != LIB_BEHAVIOR_FAILURE)
    {
        LibBehaviorReset(inst);
        return LIB_BEHAVIOR_ERROR;
    }
    inst->running = false;
    while (inst->cursor != 0u)
    {
        const size_t parent = nodes[inst->cursor].parent;
        const size_t next = inst->cursor + nodes[inst->cursor].span;
        const bool advance = (nodes[parent].kind == LIB_BEHAVIOR_SEQUENCE) == (status == LIB_BEHAVIOR_SUCCESS);
        if (advance && next < parent + nodes[parent].span)
        {
            inst->cursor = next;
            return LIB_BEHAVIOR_RUNNING;
        }
        inst->cursor = parent;
    }
    return status;
}

#endif
