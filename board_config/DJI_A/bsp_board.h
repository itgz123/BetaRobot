#pragma once

#include "bsp.h"

#define CPU_CORE CORTEX_M4
#define BSP_CAN_IP BSP_CAN_IP_BXCAN
#define HAS_FPU 1
#define HAS_DSP 1
#define HAS_CORDIC 0
#define HAS_CRC 1
#define HAS_FMAC 0
#define HAS_MPU 1
#define HAS_RAMECC 0

#define DMA_RAM
#define ITCM_RAM
#define ALIGN_4
