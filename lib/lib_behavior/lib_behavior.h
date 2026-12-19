#ifndef LIB_BEHAVIOR_H
#define LIB_BEHAVIOR_H

#include <stdbool.h>
#include <stddef.h>

typedef enum
{
    LIB_BEHAVIOR_SEQUENCE,
    LIB_BEHAVIOR_SELECTOR,
    LIB_BEHAVIOR_LEAF
} LibBehaviorKind_e;

typedef enum
{
    LIB_BEHAVIOR_ERROR,
    LIB_BEHAVIOR_RUNNING,
    LIB_BEHAVIOR_SUCCESS,
    LIB_BEHAVIOR_FAILURE
} LibBehaviorStatus_e;

typedef struct
{
    LibBehaviorKind_e kind;
    size_t parent;
    size_t span;
    LibBehaviorStatus_e (*tick)(void *ctx);
    void (*cancel)(void *ctx);
} LibBehaviorNode_s;

typedef struct
{
    const LibBehaviorNode_s *nodes;
    size_t cursor;
    void *ctx;
    bool running;
} LibBehaviorInstance_s;

#ifdef __cplusplus
extern "C"
{
#endif
    bool LibBehaviorInit(LibBehaviorInstance_s *inst, const LibBehaviorNode_s *nodes, size_t count, void *ctx);
    LibBehaviorStatus_e LibBehaviorUpdate(LibBehaviorInstance_s *inst);
    void LibBehaviorReset(LibBehaviorInstance_s *inst);
#ifdef __cplusplus
}
#endif
#endif
