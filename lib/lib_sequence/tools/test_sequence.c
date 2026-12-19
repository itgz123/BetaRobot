#include "lib_sequence.h"
#include <assert.h>

typedef struct
{
    bool ready;
    bool failed;
    int calls;
} Context;

static void Count(void *ctx)
{
    ++((Context *)ctx)->calls;
}

static bool Ready(const void *ctx)
{
    return ((const Context *)ctx)->ready;
}

static bool Failed(const void *ctx)
{
    return ((const Context *)ctx)->failed;
}

int main(void)
{
    const LibSequenceStep_s steps[] = {{.id = 1, .enter = Count, .completed = Ready, .failed = Failed, .cancel = Count, .timeout_us = 5},
                                       {.id = 2, .completed = Ready, .exit = Count}};
    Context ctx = {0};
    LibSequenceInstance_s seq;
    assert(LibSequenceInit(&seq, steps, 2, &ctx));
    assert(LibSequenceStart(&seq) && !LibSequenceStart(&seq));
    assert(LibSequenceUpdate(&seq, 0) == LIB_SEQUENCE_RUNNING && ctx.calls == 1);
    assert(LibSequenceUpdate(&seq, 5) == LIB_SEQUENCE_TIMEOUT && ctx.calls == 2);
    LibSequenceCancel(&seq);
    assert(ctx.calls == 2);
    LibSequenceReset(&seq);
    assert(LibSequenceStart(&seq));
    ctx.ready = true;
    assert(LibSequenceUpdate(&seq, 6) == LIB_SEQUENCE_RUNNING && LibSequenceCurrent(&seq)->id == 2);
    assert(LibSequenceUpdate(&seq, 7) == LIB_SEQUENCE_COMPLETED && ctx.calls == 4);
    LibSequenceReset(&seq);
    assert(LibSequenceStart(&seq));
    ctx.failed = true;
    assert(LibSequenceUpdate(&seq, 8) == LIB_SEQUENCE_FAILED && ctx.calls == 6);
    LibSequenceReset(&seq);
    assert(LibSequenceStart(&seq));
    ctx.ready = ctx.failed = false;
    LibSequenceUpdate(&seq, 9);
    LibSequenceCancel(&seq);
    assert(LibSequenceStatus(&seq) == LIB_SEQUENCE_CANCELLED && ctx.calls == 8);
}
