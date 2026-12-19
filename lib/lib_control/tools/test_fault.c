#include "lib_fault.h"
#include <assert.h>

int main(void)
{
    LibFaultInstance_s fault = {0};
    LibFaultConfig_s cfg = {.recovery = LIB_FAULT_ACK, .assert_delay_us = 3, .clear_delay_us = 2};
    assert(LibFaultUpdate(&fault, false, false, 0).blocked);
    assert(LibFaultInit(&fault, &cfg));
    assert(!LibFaultUpdate(&fault, true, false, 0).blocked);
    assert(LibFaultUpdate(&fault, true, false, 3).entered);
    assert(LibFaultUpdate(&fault, false, true, 4).active);
    assert(LibFaultUpdate(&fault, false, true, 6).latched);
    assert(LibFaultUpdate(&fault, false, false, 7).blocked);
    assert(LibFaultUpdate(&fault, false, true, 8).cleared);
    assert(fault.occurrence_count == 1 && fault.first_time_us == 3);
    cfg.recovery = LIB_FAULT_LATCH;
    assert(LibFaultInit(&fault, &cfg));
    LibFaultUpdate(&fault, true, false, 0);
    LibFaultUpdate(&fault, true, false, 3);
    LibFaultUpdate(&fault, false, false, 4);
    assert(LibFaultUpdate(&fault, false, true, 6).blocked);
    cfg.recovery = LIB_FAULT_AUTO;
    assert(LibFaultInit(&fault, &cfg));
    LibFaultUpdate(&fault, true, false, 1);
    LibFaultUpdate(&fault, true, false, 4);
    LibFaultUpdate(&fault, false, false, 5);
    assert(LibFaultUpdate(&fault, false, false, 7).cleared);
}
