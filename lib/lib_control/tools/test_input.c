#include "lib_input.h"
#include <assert.h>
#include "lib_math_scalar.h"

int main(void)
{
    LibInputAxisConfig_s axis = {.minimum = -2, .maximum = 1, .deadzone = 0.1f, .scale = 2, .reverse = true};
    float value;
    assert(LibInputAxisUpdate(&axis, -3, &value) && value == 2);
    assert(LibInputAxisUpdate(&axis, -0.1f, &value) && value == 0);
    assert(!LibInputAxisUpdate(&axis, NAN, &value) && value == 0);
    const float thresholds[] = {-0.5f, 0.5f};
    LibInputSwitchConfig_s cfg = {thresholds, 2, 0.1f};
    LibInputSwitchInstance_s knob;
    assert(LibInputSwitchInit(&knob, &cfg));
    assert(LibInputSwitchUpdate(&knob, 0.5f) && knob.position == 2 && !knob.changed);
    assert(LibInputSwitchUpdate(&knob, 0.45f) && knob.position == 2);
    assert(LibInputSwitchUpdate(&knob, -1) && knob.changed && knob.position == 0);
    assert(!LibInputSwitchUpdate(&knob, NAN) && !knob.valid);
    cfg.hysteresis = 1;
    assert(!LibInputSwitchInit(&knob, &cfg));
    LibInputButtonConfig_s button_cfg = {.long_press_us = 10, .double_click_us = 5};
    LibInputButtonInstance_s button = {0};
    assert(LibInputButtonUpdate(&button, &button_cfg, true, 0).rising);
    assert(LibInputButtonUpdate(&button, &button_cfg, false, 2).short_press);
    assert(LibInputButtonUpdate(&button, &button_cfg, true, 3).pressed);
    assert(LibInputButtonUpdate(&button, &button_cfg, false, 5).double_click);
    assert(LibInputButtonUpdate(&button, &button_cfg, true, 6).rising);
    assert(LibInputButtonUpdate(&button, &button_cfg, true, 16).long_press);
    assert(!LibInputButtonUpdate(&button, &button_cfg, true, 17).long_press);
    assert(!LibInputButtonUpdate(&button, &button_cfg, false, 18).short_press);
}
