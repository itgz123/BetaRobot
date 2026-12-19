#include "lib_arbiter.h"

#include <assert.h>
#include <stdio.h>

#define RULE_COUNT(table) (sizeof(table) / sizeof((table)[0]))

enum
{
    SOURCE_SBUS,
    SOURCE_OFFICIAL,
    SOURCE_VISION,
    REASON_DISABLED = 10
};

typedef struct
{
    bool sbus_online;
    bool enabled;
    bool official_ready;
    bool vision_ready;
} Input_s;

static LibArbiterVote_s Sbus(const void *snapshot)
{
    const Input_s *input = snapshot;
    if (!input->sbus_online)
    {
        return (LibArbiterVote_s){.vote = LIB_ARBITER_SKIP};
    }
    if (!input->enabled)
    {
        return (LibArbiterVote_s){.vote = LIB_ARBITER_BLOCK, .reason = REASON_DISABLED};
    }
    return (LibArbiterVote_s){.vote = LIB_ARBITER_TAKE};
}

static LibArbiterVote_s Official(const void *snapshot)
{
    const Input_s *input = snapshot;
    return (LibArbiterVote_s){.vote = input->official_ready ? LIB_ARBITER_TAKE : LIB_ARBITER_SKIP};
}

static LibArbiterVote_s Vision(const void *snapshot)
{
    const Input_s *input = snapshot;
    return (LibArbiterVote_s){.vote = input->vision_ready ? LIB_ARBITER_TAKE : LIB_ARBITER_SKIP};
}

static LibArbiterVote_s Unexpected(const void *snapshot)
{
    (void)snapshot;
    assert(false);
    return (LibArbiterVote_s){0};
}

static LibArbiterVote_s Invalid(const void *snapshot)
{
    (void)snapshot;
    return (LibArbiterVote_s){0};
}

static void TestOperator(void)
{
    static const LibArbiterRule_s rules[] = {{SOURCE_SBUS, Sbus}, {SOURCE_OFFICIAL, Official}};
    LibArbiterInstance_s arbiter;
    assert(LibArbiterInit(&arbiter, rules, RULE_COUNT(rules)));
    Input_s input = {0};
    LibArbiterResult_s result = LibArbiterUpdate(&arbiter, &input);
    assert(result.status == LIB_ARBITER_NO_MATCH && !result.changed && result.owner == LIB_ARBITER_NONE);

    input.official_ready = true;
    result = LibArbiterUpdate(&arbiter, &input);
    assert(result.status == LIB_ARBITER_SELECTED && result.owner == SOURCE_OFFICIAL);
    assert(result.previous == LIB_ARBITER_NONE && result.changed);
    assert(!LibArbiterUpdate(&arbiter, &input).changed);

    input.sbus_online = true;
    input.enabled = true;
    result = LibArbiterUpdate(&arbiter, &input);
    assert(result.owner == SOURCE_SBUS && result.previous == SOURCE_OFFICIAL && result.changed);

    input.enabled = false;
    result = LibArbiterUpdate(&arbiter, &input);
    assert(result.status == LIB_ARBITER_BLOCKED && result.owner == LIB_ARBITER_NONE && result.changed);
    assert(result.matched_source == SOURCE_SBUS && result.reason == REASON_DISABLED);
    input.sbus_online = false;
    result = LibArbiterUpdate(&arbiter, &input);
    assert(result.owner == SOURCE_OFFICIAL && result.previous == LIB_ARBITER_NONE && result.reason == 0u);
    input.official_ready = false;
    result = LibArbiterUpdate(&arbiter, &input);
    assert(result.status == LIB_ARBITER_NO_MATCH && result.changed && result.owner == LIB_ARBITER_NONE);
}

static void TestIndependentPolicies(void)
{
    static const LibArbiterRule_s assisted[] = {{SOURCE_VISION, Vision}, {SOURCE_OFFICIAL, Official}};
    static const LibArbiterRule_s manual[] = {{SOURCE_OFFICIAL, Official}};
    LibArbiterInstance_s first;
    LibArbiterInstance_s second;
    assert(LibArbiterInit(&first, assisted, RULE_COUNT(assisted)));
    assert(LibArbiterInit(&second, manual, RULE_COUNT(manual)));
    Input_s input = {.official_ready = true, .vision_ready = true};
    assert(LibArbiterUpdate(&first, &input).owner == SOURCE_VISION);
    assert(LibArbiterUpdate(&second, &input).owner == SOURCE_OFFICIAL);
    input.vision_ready = false;
    LibArbiterResult_s result = LibArbiterUpdate(&first, &input);
    assert(result.previous == SOURCE_VISION && result.owner == SOURCE_OFFICIAL && result.changed);
    assert(!LibArbiterUpdate(&second, &input).changed);
}

static void TestErrorsAndShortCircuit(void)
{
    static const LibArbiterRule_s rules[] = {{SOURCE_SBUS, Sbus}, {SOURCE_OFFICIAL, Unexpected}};
    static const LibArbiterRule_s invalid_vote[] = {{SOURCE_SBUS, Invalid}, {SOURCE_OFFICIAL, Unexpected}};
    static const LibArbiterRule_s missing_callback[] = {{SOURCE_SBUS, NULL}};
    static const LibArbiterRule_s reserved[] = {{LIB_ARBITER_NONE, Sbus}};
    LibArbiterInstance_s arbiter = {0};
    Input_s input = {.sbus_online = true, .enabled = true};
    assert(!LibArbiterInit(NULL, rules, RULE_COUNT(rules)));
    assert(!LibArbiterInit(&arbiter, NULL, 1u));
    assert(!LibArbiterInit(&arbiter, rules, 0u));
    assert(!LibArbiterInit(&arbiter, missing_callback, 1u));
    assert(!LibArbiterInit(&arbiter, reserved, 1u));
    assert(LibArbiterUpdate(NULL, &input).status == LIB_ARBITER_ERROR);
    assert(LibArbiterUpdate(&arbiter, &input).status == LIB_ARBITER_ERROR);
    assert(LibArbiterInit(&arbiter, rules, RULE_COUNT(rules)));
    assert(LibArbiterUpdate(&arbiter, &input).owner == SOURCE_SBUS);
    LibArbiterResult_s result = LibArbiterUpdate(&arbiter, NULL);
    assert(result.status == LIB_ARBITER_ERROR && result.changed && arbiter.owner == LIB_ARBITER_NONE);
    input.enabled = false;
    assert(LibArbiterUpdate(&arbiter, &input).status == LIB_ARBITER_BLOCKED);
    assert(LibArbiterInit(&arbiter, invalid_vote, RULE_COUNT(invalid_vote)));
    result = LibArbiterUpdate(&arbiter, &input);
    assert(result.status == LIB_ARBITER_ERROR && result.owner == LIB_ARBITER_NONE);
}

int main(void)
{
    TestOperator();
    TestIndependentPolicies();
    TestErrorsAndShortCircuit();
    puts("lib_arbiter: PASS");
    return 0;
}
