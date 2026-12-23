betarobot_module(CORE SOURCES
    hal_can/hal_can.c
    hal_gpio/hal_gpio.c
    hal_tim/hal_tim.c)

set(MODULE_INCLUDE_DIRS
    hal_can
    hal_gpio
    hal_tim
)
