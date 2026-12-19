#ifndef LIB_PLANNER_H
#define LIB_PLANNER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    LIB_PLANNER_POS_LIMITED = 0,    // 限幅模式：位置限幅到 [pos_limit_min, pos_limit_max]
    LIB_PLANNER_POS_WRAP = 1,       // 环绕模式：位置归一化到 [pos_limit_min, pos_limit_max)
    LIB_PLANNER_POS_CONTINUOUS = 2, // 连续模式：不限幅
} LibPlannerPositionMode_e;

/*============================================
 *              初始化配置
 *============================================*/
typedef struct
{
    uint8_t position_mode; // 位置模式
    float pos_limit_min;   // 位置下限 (rad)，LIMITED: 限幅下限, WRAP: 归一化下限
    float pos_limit_max;   // 位置上限 (rad)，LIMITED: 限幅上限, WRAP: 归一化上限
    float max_speed;       // 最大速度 (rad/s)
    float max_acc;         // 最大加速度 (rad/s²)
    float acc_error_gain;  // 速度误差 → 加速度前馈的增益 (1/s)，<=0 用默认值
                           // （旧实现等效为 1/dt = 500 1/s，实测会把测速噪声放大成自激）
} LibPlannerConfig_s;

/*============================================
 *              计算输入（反馈 + 目标）
 *============================================*/
typedef struct
{
    float current_position;     // 当前位置 (rad)；仅用于播种累加器（seed=1 或首次调用），不参与外推
    float current_speed;        // 当前速度 (rad/s)
    float current_acceleration; // 当前加速度 (rad/s²)，无加速度反馈时填 0
    float target_cmd;           // 目标指令 (-1~1)，如 dbus 摇杆通道值；内部按 max_speed 缩放为设定速度
    uint8_t seed;               // 播种标志：1 = 本拍用 current_position 重置内部位置累加器
                                //   （失能期间每拍置 1；视觉交还通道源的首拍置 1）。
                                //   ⚠ 每个调用点都必须显式赋值，否则读到未初始化值会引起随机播种。
} LibPlannerInput_s;

/*============================================
 *              计算输出（设定值）
 *============================================*/
typedef struct
{
    float position;     // 设定位置 (rad)
    float speed;        // 设定速度 (rad/s)
    float acceleration; // 设定加速度 (rad/s²)
} LibPlannerOutput_s;

/*============================================
 *              实例结构体
 *============================================*/
typedef struct
{
    LibPlannerConfig_s cfg; // 配置（初始化写入，运行期只读）
    uint64_t last_time_us;  // 上次计算时间戳 (us)
    uint8_t init_flag;
    float ref_position;     // 位置设定累加器（开环积分结果，内部状态）
    uint8_t position_valid; // 累加器有效标志，0=尚未播种（首次 Calculate 强制用反馈播种）
} LibPlannerInstance_s;

#ifdef __cplusplus
extern "C"
{
#endif
    bool LibPlannerInit(LibPlannerInstance_s *inst, const LibPlannerConfig_s *cfg);
    bool LibPlannerUpdate(LibPlannerInstance_s *inst, const LibPlannerInput_s *in, uint64_t now_us, LibPlannerOutput_s *out);
#ifdef __cplusplus
}
#endif
#endif
