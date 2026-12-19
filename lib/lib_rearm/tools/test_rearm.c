#include "lib_rearm.h"
#include <assert.h>

int main(void)
{
    LibRearmInstance_s inst;
    LibRearmInput_s input = {.input_valid = true, .permission = true, .confirm = true};
    assert(LibRearmInit(&inst, LIB_REARM_REQUIRE_CONFIRM));
    assert(LibRearmUpdate(&inst, &input).waiting_confirm);
    input.confirm = false;
    assert(!LibRearmUpdate(&inst, &input).armed);
    input.confirm = true;
    assert(LibRearmUpdate(&inst, &input).armed);
    input.reset = true;
    assert(!LibRearmUpdate(&inst, &input).armed);
    input.reset = false;
    assert(!LibRearmUpdate(&inst, &input).armed);
    assert(LibRearmInit(&inst, LIB_REARM_REQUIRE_RELEASE));
    input.released = true;
    input.input_valid = false;
    assert(!LibRearmUpdate(&inst, &input).armed);
    input.input_valid = true;
    assert(LibRearmUpdate(&inst, &input).armed);
    input.released = false;
    assert(LibRearmUpdate(&inst, &input).armed);
    input.permission = false;
    assert(!LibRearmUpdate(&inst, &input).armed);
    assert(LibRearmInit(&inst, LIB_REARM_REQUIRE_NEUTRAL));
    input.permission = true;
    assert(LibRearmUpdate(&inst, &input).waiting_neutral);
    input.neutral = true;
    assert(LibRearmUpdate(&inst, &input).armed);
}
