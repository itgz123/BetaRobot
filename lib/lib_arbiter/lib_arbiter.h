#ifndef LIB_ARBITER_H
#define LIB_ARBITER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef int32_t LibArbiterSource_t;
#define LIB_ARBITER_NONE ((LibArbiterSource_t) - 1)

typedef enum
{
    LIB_ARBITER_SKIP = 1,
    LIB_ARBITER_TAKE,
    LIB_ARBITER_BLOCK
} LibArbiterVote_e;

typedef struct
{
    LibArbiterVote_e vote;
    uint32_t reason;
} LibArbiterVote_s;

typedef LibArbiterVote_s (*LibArbiterEvaluate_fn)(const void *snapshot);

typedef struct
{
    LibArbiterSource_t source;
    LibArbiterEvaluate_fn evaluate;
} LibArbiterRule_s;

typedef struct
{
    const LibArbiterRule_s *rules;
    size_t count;
    LibArbiterSource_t owner;
} LibArbiterInstance_s;

typedef enum
{
    LIB_ARBITER_ERROR = 0,
    LIB_ARBITER_NO_MATCH,
    LIB_ARBITER_SELECTED,
    LIB_ARBITER_BLOCKED
} LibArbiterStatus_e;

typedef struct
{
    LibArbiterStatus_e status;
    LibArbiterSource_t previous;
    LibArbiterSource_t owner;
    LibArbiterSource_t matched_source;
    uint32_t reason;
    bool changed;
} LibArbiterResult_s;

#ifdef __cplusplus
extern "C"
{
#endif

    bool LibArbiterInit(LibArbiterInstance_s *inst, const LibArbiterRule_s *rules, size_t count);
    LibArbiterResult_s LibArbiterUpdate(LibArbiterInstance_s *inst, const void *snapshot);

#ifdef __cplusplus
}
#endif

#endif
