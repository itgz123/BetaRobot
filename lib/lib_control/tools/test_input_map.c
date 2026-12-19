#include "lib_input_map.h"
#include <assert.h>
#include "lib_math_scalar.h"

int main(void)
{
    const LibInputMapRule_s rules[] = {{0, 0, LIB_INPUT_MAP_LEVEL, 1}, {1, 0, LIB_INPUT_MAP_LEVEL, -1}, {1, 1, LIB_INPUT_MAP_DELTA, 2}};
    LibInputMapInstance_s inst;
    LibInputMapSample_s sample[] = {{.level = true}, {.level = true, .delta = 2}};
    float actions[2];
    assert(!LibInputMapInit(&inst, rules, 3, 1, 2));
    assert(LibInputMapInit(&inst, rules, 3, 2, 2));
    assert(LibInputMapUpdate(&inst, sample, 2, actions, 2) && actions[0] == 0 && actions[1] == 4);
    sample[1].level = false;
    sample[1].delta = NAN;
    assert(!LibInputMapUpdate(&inst, sample, 2, actions, 2) && actions[0] == 0 && actions[1] == 0);
    assert(!LibInputMapUpdate(&inst, sample, 1, actions, 2));
}
