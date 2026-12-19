/**
 * @file drv_planner.c
 * @brief 单轴运动规划器驱动实现
 * @author TRW
 * @date 2026-08-22
 */

#include "drv_planner.h"
#include "bsp_dwt.h"
#include "lib_math_scalar.h"
#include <stddef.h>

int8_t PlannerInit(PlannerInstance *inst, const Planner_Init_Config_s *cfg)
{
    return LibPlannerInit(inst, cfg) ? 0 : -1;
}

void PlannerCalculate(PlannerInstance *inst, const PlannerInput_s *in, PlannerOutput_s *out)
{
    if (!LibPlannerUpdate(inst, in, DWT_GetTimeUs(), out) && out != NULL && in != NULL && Lib_Math_IsFinite(in->current_position))
    {
        out->position = in->current_position;
    }
}
