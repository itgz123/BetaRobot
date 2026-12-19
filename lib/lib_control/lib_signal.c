#include "lib_signal.h"
#include "lib_math_scalar.h"
#include <stddef.h>

#ifndef LIB_SIGNAL_STANDALONE
#include "app_cfg.h"
#endif
#if defined(LIB_SIGNAL_USED) || defined(LIB_INPUT_USED) || defined(LIB_FAULT_USED)

void LibSignalEdgeUpdate(LibSignalEdge_s *edge, bool input)
{
    if (edge != NULL)
    {
        edge->rising = input && !edge->previous;
        edge->falling = !input && edge->previous;
        edge->previous = input;
    }
}

bool LibSignalDebounceUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t rise_us, uint64_t fall_us)
{
    if (timer == NULL)
    {
        return false;
    }
    if (input == timer->value)
    {
        timer->pending = false;
        return timer->value;
    }
    if (!timer->pending || now_us < timer->since_us)
    {
        timer->since_us = now_us;
        timer->pending = true;
    }
    if (now_us - timer->since_us >= (input ? rise_us : fall_us))
    {
        timer->value = input;
        timer->pending = false;
    }
    return timer->value;
}

bool LibSignalOnDelayUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t delay_us)
{
    return LibSignalDebounceUpdate(timer, input, now_us, delay_us, 0u);
}

bool LibSignalOffDelayUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t delay_us)
{
    return LibSignalDebounceUpdate(timer, input, now_us, 0u, delay_us);
}

bool LibSignalPulseUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t width_us)
{
    if (timer == NULL)
    {
        return false;
    }
    if (input && !timer->value)
    {
        timer->since_us = now_us;
        timer->pending = true;
    }
    timer->value = input;
    timer->pending = timer->pending && now_us >= timer->since_us && now_us - timer->since_us < width_us;
    return timer->pending;
}

bool LibSignalHysteresis(bool previous, float input, float low, float high)
{
    return Lib_Math_IsFinite(input) && Lib_Math_IsFinite(low) && Lib_Math_IsFinite(high) && low < high && (previous ? input > low : input >= high);
}

bool LibSignalWindow(float input, float low, float high)
{
    return Lib_Math_IsFinite(input) && Lib_Math_IsFinite(low) && Lib_Math_IsFinite(high) && input >= low && input <= high;
}

bool LibSignalLatch(bool previous, bool set, bool reset)
{
    return !reset && (set || previous);
}

void LibSignalMark(LibSignalFreshness_s *signal, uint64_t now_us)
{
    if (signal != NULL)
    {
        signal->last_us = now_us;
        signal->received = true;
    }
}

bool LibSignalFresh(const LibSignalFreshness_s *signal, uint64_t now_us, uint64_t timeout_us)
{
    return signal != NULL && signal->received && now_us >= signal->last_us && now_us - signal->last_us < timeout_us;
}

#endif
