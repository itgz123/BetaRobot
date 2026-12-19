#include "lib_signal.h"
#include <assert.h>
#include "lib_math_scalar.h"

int main(void)
{
    LibSignalTimer_s timer = {0};
    assert(!LibSignalOnDelayUpdate(&timer, true, 0, 5));
    assert(!LibSignalOnDelayUpdate(&timer, false, 4, 5));
    assert(!LibSignalOnDelayUpdate(&timer, true, 5, 5));
    assert(LibSignalOnDelayUpdate(&timer, true, 10, 5));
    assert(LibSignalOffDelayUpdate(&timer, false, 11, 4));
    assert(!LibSignalOffDelayUpdate(&timer, false, 15, 4));
    timer = (LibSignalTimer_s){0};
    assert(LibSignalPulseUpdate(&timer, true, 100, 2));
    assert(!LibSignalPulseUpdate(&timer, true, 102, 2));
    assert(!LibSignalPulseUpdate(&timer, false, 103, 2));
    assert(LibSignalPulseUpdate(&timer, true, 104, 2));
    assert(!LibSignalPulseUpdate(&timer, true, 1, 2));
    LibSignalFreshness_s fresh = {0};
    assert(!LibSignalFresh(&fresh, 0, 10));
    LibSignalMark(&fresh, 0);
    assert(LibSignalFresh(&fresh, 9, 10) && !LibSignalFresh(&fresh, 10, 10));
    LibSignalEdge_s edge = {0};
    LibSignalEdgeUpdate(&edge, true);
    assert(edge.rising && !edge.falling);
    LibSignalEdgeUpdate(&edge, false);
    assert(edge.falling && !edge.rising);
    assert(!LibSignalHysteresis(false, 1, 0, 2) && LibSignalHysteresis(true, 1, 0, 2));
    assert(!LibSignalLatch(true, true, true) && LibSignalLatch(false, true, false));
    assert(LibSignalWindow(1, 0, 1) && !LibSignalWindow(NAN, 0, 1));
}
