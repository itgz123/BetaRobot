#pragma once

#include "bsp.h"

#define CPU_CORE CORTEX_M7
#define BSP_CAN_IP BSP_CAN_IP_FDCAN
#define HAS_FPU 1
#define HAS_DSP 1
#define HAS_CORDIC 1
#define HAS_CRC 1
#define HAS_FMAC 1
#define HAS_MPU 1
#define HAS_RAMECC 1

#define DMA_RAM __attribute__((section(".ram_d1")))
#define ITCM_RAM __attribute__((section(".itcmram")))
#define ALIGN_4 __attribute__((aligned(4)))
