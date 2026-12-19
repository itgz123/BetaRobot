#include "lib_behavior.h"
#include <assert.h>

static LibBehaviorStatus_e Tick(void *ctx)
{
    return *(LibBehaviorStatus_e *)ctx;
}

static void Cancel(void *ctx)
{
    *(LibBehaviorStatus_e *)ctx = LIB_BEHAVIOR_ERROR;
}

int main(void)
{
    LibBehaviorNode_s nodes[] = {{LIB_BEHAVIOR_SELECTOR, 0, 5, NULL, NULL},
                                 {LIB_BEHAVIOR_SEQUENCE, 0, 3, NULL, NULL},
                                 {LIB_BEHAVIOR_LEAF, 1, 1, Tick, NULL},
                                 {LIB_BEHAVIOR_LEAF, 1, 1, Tick, Cancel},
                                 {LIB_BEHAVIOR_LEAF, 0, 1, Tick, NULL}};
    LibBehaviorInstance_s tree;
    LibBehaviorStatus_e status = LIB_BEHAVIOR_SUCCESS;
    assert(LibBehaviorInit(&tree, nodes, 5, &status));
    assert(LibBehaviorUpdate(&tree) == LIB_BEHAVIOR_RUNNING && tree.cursor == 3);
    status = LIB_BEHAVIOR_RUNNING;
    assert(LibBehaviorUpdate(&tree) == LIB_BEHAVIOR_RUNNING && tree.cursor == 3);
    LibBehaviorReset(&tree);
    assert(status == LIB_BEHAVIOR_ERROR && tree.cursor == 0);
    status = LIB_BEHAVIOR_FAILURE;
    assert(LibBehaviorUpdate(&tree) == LIB_BEHAVIOR_RUNNING && tree.cursor == 4);
    assert(LibBehaviorUpdate(&tree) == LIB_BEHAVIOR_FAILURE && tree.cursor == 0);
    status = LIB_BEHAVIOR_SUCCESS;
    assert(LibBehaviorUpdate(&tree) == LIB_BEHAVIOR_RUNNING);
    assert(LibBehaviorUpdate(&tree) == LIB_BEHAVIOR_SUCCESS);
    nodes[3].parent = 0;
    assert(!LibBehaviorInit(&tree, nodes, 5, &status));
    assert(LibBehaviorUpdate(&tree) == LIB_BEHAVIOR_ERROR);
}
