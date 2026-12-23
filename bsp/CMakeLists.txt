betarobot_module(BSP_APP DEPENDS BSP_FREERTOS BSP_DWT_CYCCNT BSP_SYS_STATUS SOURCES bsp_app/bsp_app.c)
betarobot_module(BSP_SYS_STATUS SOURCES bsp_sys_status/bsp_sys_status.c)
betarobot_module(BSP_DWT_CYCCNT SOURCES bsp_dwt/bsp_dwt_cyccnt.c)
betarobot_module(BSP_DWT_PERF SOURCES bsp_dwt/bsp_dwt_perf.c)
betarobot_module(BSP_DWT_COMPARE SOURCES bsp_dwt/bsp_dwt_compare.c)
betarobot_module(BSP_DWT_PCSAMPLE SOURCES bsp_dwt/bsp_dwt_pcsample.c)
betarobot_module(BSP_GPIO DEPENDS BSP_DWT_CYCCNT SOURCES bsp_gpio/bsp_gpio.c)
betarobot_module(BSP_LOG DEPENDS BSP_USART LIB_FORMAT SOURCES bsp_log/bsp_log.c)
betarobot_module(BSP_SPI DEPENDS BSP_DWT_CYCCNT SOURCES bsp_spi/bsp_spi.c)
betarobot_module(BSP_I2C DEPENDS BSP_DWT_CYCCNT SOURCES bsp_i2c/bsp_i2c.c)
betarobot_module(BSP_TIM DEPENDS BSP_DWT_CYCCNT SOURCES bsp_tim/bsp_tim.c)
betarobot_module(BSP_USART DEPENDS BSP_DWT_CYCCNT SOURCES bsp_usart/bsp_usart.c)
betarobot_module(BSP_ADC SOURCES bsp_adc/bsp_adc.c)
betarobot_module(BSP_CAN DEPENDS BSP_DWT_CYCCNT SOURCES
    bsp_can/bsp_fdcan.c
    bsp_can/bsp_bxcan.c)
betarobot_module(BSP_FREERTOS SOURCES bsp_freertos/bsp_freertos.c)
betarobot_module(BSP_FREERTOS_STATUS DEPENDS BSP_FREERTOS BSP_DWT_CYCCNT SOURCES bsp_freertos_status/bsp_freertos_status.c)
betarobot_module(BSP_USB DEPENDS BSP_DWT_CYCCNT SOURCES bsp_usb/bsp_usb.c)
betarobot_module(BSP_STACK_GUARD SOURCES bsp_stack_guard/bsp_stack_guard.c)
betarobot_module(BSP_CAN_LIST_LUT DEPENDS BSP_CAN)

set(MODULE_INCLUDE_DIRS
    .
    bsp_assert
    bsp_app
    bsp_sys_status
    bsp_dwt
    bsp_gpio
    bsp_common
    bsp_log
    bsp_spi
    bsp_i2c
    bsp_tim
    bsp_usart
    bsp_adc
    bsp_can
    bsp_freertos
    bsp_freertos_status
    bsp_usb
    bsp_stack_guard
)
