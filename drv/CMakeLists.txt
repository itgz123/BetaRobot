betarobot_module(DRV_SBUS DEPENDS BSP_USART DAEMON SOURCES drv_sbus/drv_sbus.c)
betarobot_module(DRV_DBUS DEPENDS BSP_USART DAEMON SOURCES drv_dbus/drv_dbus.c)
betarobot_module(DRV_BMI088 DEPENDS BSP_GPIO BSP_SPI DAEMON SOURCES drv_bmi088/drv_bmi088.c)
betarobot_module(DRV_IST8310 DEPENDS BSP_GPIO BSP_I2C DAEMON SOURCES drv_ist8310/drv_ist8310.c)
betarobot_module(DAEMON DEPENDS BSP_DWT_CYCCNT SOURCES drv_daemon/drv_daemon.c)
betarobot_module(DRV_TX_SLOT SOURCES drv_tx_slot/drv_tx_slot.c)
betarobot_module(VOFA_API SOURCES drv_vofa/drv_vofa.c)
betarobot_module(VOFA DEPENDS BSP_USART DRV_TX_SLOT VOFA_API)
betarobot_module(DRV_DMMOTOR DEPENDS BSP_CAN DAEMON SOURCES drv_motor/drv_dmmotor/drv_dmmotor.c)
betarobot_module(DRV_RSMOTOR DEPENDS BSP_CAN DAEMON SOURCES drv_motor/drv_rsmotor/drv_rsmotor.c)
betarobot_module(DRV_LKMOTOR DEPENDS BSP_CAN DAEMON SOURCES drv_motor/drv_lkmotor/drv_lkmotor.c)
betarobot_module(DRV_DJIMOTOR_BROADCAST DEPENDS BSP_CAN DAEMON SOURCES drv_motor/drv_djimotor_broadcast/drv_djimotor_broadcast.c)
betarobot_module(DRV_LKMOTOR_BROADCAST DEPENDS BSP_CAN DAEMON SOURCES drv_motor/drv_lkmotor_broadcast/drv_lkmotor_broadcast.c)
betarobot_module(DRV_SUPER_CAP_YQ2027 DEPENDS BSP_CAN DAEMON SOURCES drv_super_cap_yq2027/drv_super_cap_yq2027.c)
betarobot_module(DRV_REFEREE2026 DEPENDS BSP_USART DAEMON LIB_CRC SOURCES
    drv_referee2026/public/referee2026_proto.c
    drv_referee2026/drv_referee2026.c
    drv_referee2026/link_common/referee2026_common.c
    drv_referee2026/link_video/referee2026_video.c
    drv_referee2026/link_none/referee2026_none.c
    drv_referee2026/link_radar/referee2026_radar.c)
betarobot_module(DRV_TERMINAL_LITE DEPENDS BSP_USART DRV_TX_SLOT LIB_FORMAT SOURCES drv_terminal_lite/drv_terminal_lite.c)
betarobot_module(DRV_BUZZER DEPENDS BSP_TIM LIB_MUSIC SOURCES drv_buzzer_simple/drv_buzzer_simple.c)
betarobot_module(DRV_COMM DEPENDS BSP_CAN BSP_USART BSP_USB DAEMON LIB_CRC LIB_HAMMING SOURCES
    drv_comm/drv_comm.c
    drv_comm/media/comm_media.c
    drv_comm/media/comm_media_usart.c
    drv_comm/media/comm_media_usb.c
    drv_comm/media/comm_media_usb_simple.c
    drv_comm/media/comm_media_can_pkt0.c
    drv_comm/media/comm_media_can_idseq.c
    drv_comm/proto/comm_proto.c
    drv_comm/proto/comm_proto_raw.c
    drv_comm/proto/comm_proto_custom.c
    drv_comm/proto/comm_proto_ext.c)
betarobot_module(REFEREE2026_LINK_COMMON DEPENDS DRV_REFEREE2026)
betarobot_module(REFEREE2026_LINK_VIDEO DEPENDS DRV_REFEREE2026)
betarobot_module(REFEREE2026_LINK_NONE DEPENDS DRV_REFEREE2026)
betarobot_module(REFEREE2026_LINK_RADAR DEPENDS DRV_REFEREE2026)

set(MODULE_INCLUDE_DIRS
    drv_bmi088
    drv_ist8310
    drv_sbus
    drv_dbus
    drv_daemon
    drv_tx_slot
    drv_vofa
    drv_motor/drv_dmmotor
    drv_motor/drv_rsmotor
    drv_motor/drv_lkmotor
    drv_motor/drv_djimotor_broadcast
    drv_motor/drv_lkmotor_broadcast
    drv_super_cap_yq2027
    # referee2026：模块根放公开接口头 + public 放协议层公共件，link_* 各自放本链路的公开头（用哪条 include 哪个）
    drv_referee2026
    drv_referee2026/public
    drv_referee2026/link_common
    drv_referee2026/link_video
    drv_referee2026/link_none
    drv_referee2026/link_radar
    drv_terminal_lite
    drv_buzzer_simple
    # comm开始
    drv_comm/
    drv_comm/media
    drv_comm/proto
    # comm结束
)
