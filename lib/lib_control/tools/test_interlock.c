#include "lib_interlock.h"
#include <assert.h>

static bool First(const void *snapshot)
{
    return (*(const unsigned *)snapshot & 1u) != 0u;
}

static bool Second(const void *snapshot)
{
    return (*(const unsigned *)snapshot & 2u) != 0u;
}

int main(void)
{
    LibInterlockRule_s rules[] = {{1u, First}, {2u, Second}};
    LibInterlockInstance_s inst;
    assert(LibInterlockInit(&inst, rules, 2));
    unsigned input = 3u;
    LibInterlockResult_s result = LibInterlockUpdate(&inst, &input);
    assert(!result.allowed && result.entered == 3u && result.active == 3u);
    assert(!LibInterlockUpdate(&inst, NULL).allowed);
    input = 2u;
    result = LibInterlockUpdate(&inst, &input);
    assert(result.cleared == 1u && result.entered == 0u && !result.allowed);
    input = 0u;
    assert(LibInterlockUpdate(&inst, &input).allowed);
    rules[1].reason = 1u;
    assert(!LibInterlockInit(&inst, rules, 2));
    assert(!LibInterlockUpdate(&inst, &input).allowed);
}
