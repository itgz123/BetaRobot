#ifndef LIB_SEQUENCE_H
#define LIB_SEQUENCE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum
{
    LIB_SEQUENCE_IDLE,
    LIB_SEQUENCE_RUNNING,
    LIB_SEQUENCE_COMPLETED,
    LIB_SEQUENCE_CANCELLED,
    LIB_SEQUENCE_TIMEOUT,
    LIB_SEQUENCE_FAILED
} LibSequenceStatus_e;

typedef struct
{
    uint32_t id;
    void (*enter)(void *ctx);
    void (*update)(void *ctx);
    bool (*completed)(const void *ctx);
    bool (*failed)(const void *ctx);
    void (*exit)(void *ctx);
    void (*cancel)(void *ctx);
    uint64_t timeout_us;
} LibSequenceStep_s;

typedef struct
{
    const LibSequenceStep_s *steps;
    size_t count;
    size_t index;
    void *ctx;
    uint64_t entered_us;
    LibSequenceStatus_e status;
    bool entered;
} LibSequenceInstance_s;

#ifdef __cplusplus
extern "C"
{
#endif
    bool LibSequenceInit(LibSequenceInstance_s *inst, const LibSequenceStep_s *steps, size_t count, void *ctx);
    bool LibSequenceStart(LibSequenceInstance_s *inst);
    LibSequenceStatus_e LibSequenceUpdate(LibSequenceInstance_s *inst, uint64_t now_us);
    void LibSequenceCancel(LibSequenceInstance_s *inst);
    void LibSequenceReset(LibSequenceInstance_s *inst);
    const LibSequenceStep_s *LibSequenceCurrent(const LibSequenceInstance_s *inst);
    LibSequenceStatus_e LibSequenceStatus(const LibSequenceInstance_s *inst);
#ifdef __cplusplus
}
#endif
#endif
