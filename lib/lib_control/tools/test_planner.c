#include "lib_planner.h"
#include <assert.h>
#include "lib_math_scalar.h"

int main(void)
{
    LibPlannerInstance_s planner;
    LibPlannerConfig_s cfg = {.position_mode = LIB_PLANNER_POS_LIMITED, .pos_limit_min = -1, .pos_limit_max = 1, .max_speed = 2, .max_acc = 5};
    LibPlannerInput_s input = {.current_position = 0.95f, .target_cmd = 1};
    LibPlannerOutput_s output;
    assert(LibPlannerInit(&planner, &cfg));
    assert(LibPlannerUpdate(&planner, &input, 0, &output) && output.position == input.current_position && output.acceleration == 5);
    assert(LibPlannerUpdate(&planner, &input, 50000, &output) && output.position == 1 && output.speed == 0 && output.acceleration == 0);
    input.target_cmd = -1;
    assert(LibPlannerUpdate(&planner, &input, 500000, &output) && Lib_Math_Fabs(output.position - 0.9f) < 1e-6f);
    input.current_position = 1;
    cfg.position_mode = LIB_PLANNER_POS_WRAP;
    assert(LibPlannerInit(&planner, &cfg));
    assert(LibPlannerUpdate(&planner, &input, 1, &output) && output.position == -1 && output.speed == -2);
    input.target_cmd = NAN;
    assert(!LibPlannerUpdate(&planner, &input, 2, &output) && output.speed == 0);
    input.current_position = 0.5f;
    input.target_cmd = 1;
    assert(LibPlannerUpdate(&planner, &input, 3, &output) && output.position == 0.5f);
    cfg.pos_limit_max = -1;
    assert(!LibPlannerInit(&planner, &cfg));
}
