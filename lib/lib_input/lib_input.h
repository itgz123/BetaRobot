#ifndef LIB_INPUT_H
#define LIB_INPUT_H

#include "lib_signal.h"
#include <stddef.h>

typedef struct
{
    float minimum;
    float center;
    float maximum;
    float deadzone;
    float expo;
    float scale;
    bool reverse;
} LibInputAxisConfig_s;

typedef struct
{
    const float *thresholds;
    size_t threshold_count;
    float hysteresis;
} LibInputSwitchConfig_s;

typedef struct
{
    LibInputSwitchConfig_s cfg;
    size_t position;
    size_t previous;
    bool changed;
    bool valid;
} LibInputSwitchInstance_s;

typedef struct
{
    uint64_t debounce_us;
    uint64_t long_press_us;
    uint64_t double_click_us;
} LibInputButtonConfig_s;

typedef struct
{
    LibSignalTimer_s debounce;
    uint64_t pressed_us;
    uint64_t click_us;
    uint64_t last_us;
    bool long_sent;
    bool pending_click;
} LibInputButtonInstance_s;

typedef struct
{
    bool pressed;
    bool rising;
    bool falling;
    bool short_press;
    bool long_press;
    bool double_click;
    uint64_t hold_us;
} LibInputButtonOutput_s;

#ifdef __cplusplus
extern "C"
{
#endif

    bool LibInputAxisUpdate(const LibInputAxisConfig_s *cfg, float raw, float *output);
    bool LibInputSwitchInit(LibInputSwitchInstance_s *inst, const LibInputSwitchConfig_s *cfg);
    bool LibInputSwitchUpdate(LibInputSwitchInstance_s *inst, float raw);
    LibInputButtonOutput_s LibInputButtonUpdate(LibInputButtonInstance_s *inst, const LibInputButtonConfig_s *cfg, bool raw, uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif
