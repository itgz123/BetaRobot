#ifndef LIB_SIGNAL_H
#define LIB_SIGNAL_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool previous;
    bool rising;
    bool falling;
} LibSignalEdge_s;

typedef struct
{
    uint64_t since_us;
    bool pending;
    bool value;
} LibSignalTimer_s;

typedef struct
{
    uint64_t last_us;
    bool received;
} LibSignalFreshness_s;

#ifdef __cplusplus
extern "C"
{
#endif

    void LibSignalEdgeUpdate(LibSignalEdge_s *edge, bool input);
    bool LibSignalDebounceUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t rise_us, uint64_t fall_us);
    bool LibSignalOnDelayUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t delay_us);
    bool LibSignalOffDelayUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t delay_us);
    bool LibSignalPulseUpdate(LibSignalTimer_s *timer, bool input, uint64_t now_us, uint64_t width_us);
    bool LibSignalHysteresis(bool previous, float input, float low, float high);
    bool LibSignalWindow(float input, float low, float high);
    bool LibSignalLatch(bool previous, bool set, bool reset);
    void LibSignalMark(LibSignalFreshness_s *signal, uint64_t now_us);
    bool LibSignalFresh(const LibSignalFreshness_s *signal, uint64_t now_us, uint64_t timeout_us);

#ifdef __cplusplus
}
#endif
#endif
