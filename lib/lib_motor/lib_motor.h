/**
 * @file lib_motor.h
 * @brief 电机串级与并联 PID 控制核：位置/速度/电流 + 反馈后处理（lib 层）
 *
 * ═══════════════════ 分层定位 ═══════════════════
 *   drv_motor : 纯协议（字节 ↔ 物理量、收发），不做闭环/滤波/方向/多圈/偏置，
 *                无虚表、无使能状态，把"跨帧推断与策略"全部留给上层
 *   本模块     : lib 层 —— 把 lib_pid 的三个 PID 与"电机反馈后处理策略"组合
 *                起来，对上给 app 一个可直接驱动的三环控制对象
 *   app        : 胶水 —— 从 DrvXxxGetData 取一帧反馈填进 LibMotorFeedback_s，
 *                调 LibMotorSetRef 拿到下发量交给 DrvXxxSetRef / GroupSend
 *
 * ═══════════════════ 为什么本模块不依赖任何 drv 头 ═══════════════════
 * 它只认 LibMotorFeedback_s（位置/速度/电流/时间戳），对后端完全无关 ——
 * DM/RS/LK/DJI 广播乃至非 CAN 电机都能喂进来。
 *
 * ═══════════════════ 环路与单位 ═══════════════════
 *   loop_type 按位选择 ANGLE、SPEED、CURRENT，串级支持 0..7 的全部组合。
 *   CASCADE（默认）由位置到速度再到电流，跳过未启用的环。ref 属于最外层启用环。
 *   PARALLEL 要求位置和速度同时启用，两个 PID 各输出 A，相加限幅后可接电流环。
 *   电流环的反馈和目标均为 A，末级输出单位由驱动协议和增益决定（例如 GM6020_V 为 V）。
 *   未启用电流环时，位置或速度控制输出为 A。开环直接输出 ref × motor_direction。
 *   各环前馈与该环的输出同量纲，位置环从串级切到并联时须重新配置增益、前馈和限幅。
 * 方向：由 cfg.motor_direction（输出端）/ cfg.feedback_direction（反馈端）统一声明，app 不必
 * 再手写负号（复刻旧 drv_motor 的 MotorDirection_e 手法）。两者须**成对**设置 —— 只反一个
 * 会变成正反馈（见 app_shoot 的方向说明）。
 *
 * ═══════════════════ 反馈后处理（drv 明确上交的策略） ═══════════════════
 *   位置：多圈累加 → 偏置 → 方向(feedback_direction) → 归一化(WRAP)，顺序照搬旧 drv_motor
 *   速度/电流：各自一阶低通（速度用 cfg.lpf_rc，电流用 cfg.current_lpf_rc，<=0 透传）
 *              后乘 feedback_direction（LPF 状态存未修正值）
 *   输出：控制结果（开环时是 ref）乘 motor_direction
 *   位置模式：LIMITED(限幅) / WRAP(归一化) / CONTINUOUS(不限幅)
 *
 *   ⚠ 反馈后处理与"使能 / 开环"无关：只要传入有效帧就更新 inst->data。失能时保持位置连续，
 *     开环时 inst->data 也能被 app 正常读取（旧 drv_motor 的开环同样会 GetData）。
 *
 * ═══════════════════ 反馈帧去重与中断恢复 ═══════════════════
 *   同一 timestamp_us 的帧只后处理一次（控制频率可以高于 CAN 反馈帧率，app 会重复喂同一帧）；
 *   位置回绕判据与低通用的 dt 取**帧时间差**而不是 app 传入的 dt，与调用频率解耦。
 *   帧间隔超过 stale_gap（未配置时回退用 dt_max）视为通信中断：恢复的第一帧重新播种
 *   各环微分状态与低通状态，避免拿断前的测量值求导打出 D 尖峰。
 * @note WRAP 模式下的角度环测量值：对外 `data.position` 仍是归一化值，但环内改用
 *       **未归一化**的连续位置（position_continuous）。误差归一化只保住 P/I；
 *       "微分先行"算的是 last_measure−measure，若两边都用归一化值，跨窗口边界时
 *       两者会差一个整周期，打出一个巨大的 D 冲击。参考值则取离连续位置最近的
 *       等价代表，误差仍是"最短角差"。
 * @note 每个环第一次计算时会把 last_measure 播种为当前测量值（pid_seeded），
 *       避免 Config/Disable 后第一拍按 (0−measure)/dt 打一下。
 * 减速比不在这里（设计文档明确归 axis/chassis，电机侧是纯电机量）。
 *
 * ═══════════════════ dt ═══════════════════
 * dt 由 app 每次调用传入，单位为秒。电流环每拍运行，位置和速度独立按基础调用分频。
 * 首拍立即计算，之后按各环累计 dt 更新 PID，未到期时保持上次输出（含该环前馈）。
 * ⚠ APP_TASK_DEF 给 app 的 dt 是**毫秒**（bsp_app.h），须 ×0.001f 换算后传入。
 *
 * ═══════════════════ 使用顺序 ═══════════════════
 * @code
 *     DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(m);
 *     DRV_DJIMOTOR_BROADCAST_GROUP_DEF(m_group);
 *     LIB_MOTOR_INSTANCE_DEF(ctrl);
 *
 *     DrvDJIMotorBroadcastRegister(&m);
 *     DrvDJIMotorBroadcastConfig(&m, &(DrvDJIMotorBroadcastConfig_s){ ... });
 *     LibMotorRegister(&ctrl);
 *     LibMotorConfig(&ctrl, &(LibMotor_Config_s){
 *         .loop_type = LIB_MOTOR_LOOP_SPEED,
 *         .position_span = 6.2831853f,
 *         .pid[LIB_MOTOR_STAGE_SPEED] = { .kp = 0.1f },
 *     });
 *     LibMotorEnable(&ctrl);
 *
 *     // 周期任务（dt 为秒）：
 *     DrvDJIMotorBroadcastData_s d = DrvDJIMotorBroadcastGetData(&m);
 *     LibMotorFeedback_s fb = { .position = d.position, .speed = d.speed,
 *                                  .current = d.current, .timestamp_us = d.timestamp_us };
 *     float out = LibMotorSetRef(&ctrl, ref, &fb, dt_ms * 0.001f);
 *     DrvDJIMotorBroadcastSetRef(&m, out);
 *     DrvDJIMotorBroadcastGroupSend(&m_group);
 * @endcode
 */

#ifndef __LIB_MOTOR_H
#define __LIB_MOTOR_H


/* 依赖被组合的算法层：lib_pid（PID）+ lib_math（角度/限幅）（任一未开则整体不编译） */
#if defined(LIB_MOTOR_USED) && defined(LIB_PID_USED) && defined(LIB_MATH_USED)

#include "lib_pid.h"
#include "lib_math.h"

/*============================ 枚举 ============================*/

/**
 * @brief PID 数组下标 = 级联环序（由外向内）；末项为环数，兼作 pid[] 维度
 */
typedef enum : uint8_t
{
    LIB_MOTOR_STAGE_ANGLE = 0,   /* 最外环：位置 (rad) */
    LIB_MOTOR_STAGE_SPEED = 1,   /* 中间环：速度 (rad/s) */
    LIB_MOTOR_STAGE_CURRENT = 2, /* 最内环：电流 (A) */
    LIB_MOTOR_STAGE_NUM = 3,     /* 环数 = pid[] 数组维度 */
} LibMotorStage_e;

/**
 * @brief 环路选择位掩码：各环 = 1 << 对应 stage
 */
typedef enum : uint8_t
{
    LIB_MOTOR_LOOP_OPEN = 0x00,                            /* 开环：ref 直接作输出 */
    LIB_MOTOR_LOOP_ANGLE = 1 << LIB_MOTOR_STAGE_ANGLE,     /* 最外环：measure = 位置 (rad) */
    LIB_MOTOR_LOOP_SPEED = 1 << LIB_MOTOR_STAGE_SPEED,     /* 中间环：measure = 速度 (rad/s) */
    LIB_MOTOR_LOOP_CURRENT = 1 << LIB_MOTOR_STAGE_CURRENT, /* 最内环：measure = 电流 (A) */
} LibMotorLoop_e;

/* 连接方式与参与环路的掩码分开设置。 */
typedef enum : uint8_t
{
    LIB_MOTOR_CASCADE = 0,
    LIB_MOTOR_PARALLEL = 1,
} LibMotorLoopMode_e;

/* 全部闭环环路位 */
#define LIB_MOTOR_LOOP_ALL (LIB_MOTOR_LOOP_ANGLE | LIB_MOTOR_LOOP_SPEED | LIB_MOTOR_LOOP_CURRENT)

typedef enum : uint8_t
{
    LIB_MOTOR_POS_LIMITED = 0,    /* 限幅：setpoint 限到 [min,max] */
    LIB_MOTOR_POS_WRAP = 1,       /* 环绕：setpoint 归一化、误差归一化 */
    LIB_MOTOR_POS_CONTINUOUS = 2, /* 连续：不限幅 */
} LibMotorPositionMode_e;

typedef enum : uint8_t
{
    LIB_MOTOR_FF_DISABLE = 0,  /* 无前馈 */
    LIB_MOTOR_FF_EXTERNAL = 1, /* 用外部指针前馈 */
} LibMotorFeedforwardSrc_e;

typedef enum : uint8_t
{
    LIB_MOTOR_LPF_DISABLE = 0, /* 速度不滤波（透传） */
    LIB_MOTOR_LPF_ENABLE = 1,  /* 速度一阶低通，RC 见 cfg.lpf_rc；电流另由 cfg.current_lpf_rc 控制 */
} LibMotorLpf_e;

/**
 * @brief 电机方向：+1 正向 / -1 反向（可直接与物理量相乘）
 * @note motor_direction 修正**安装方向**（作用在 SetRef 返回值上）；
 *       feedback_direction 修正**反馈极性**（作用在 position/speed/current 上）。
 *       两者须成对设置 —— 只反一个会变成正反馈（这是本模块用配置项取代 app 手写负号的
 *       全部意义所在）。与旧 drv_motor 的 MotorDirection_e 同义；本模块自有命名，避免与
 *       旧头符号撞名。
 * @note Config 会把非 REVERSE 的值（含未初始化的 0）一律归一为 NORMAL —— 存量配置不写
 *       这两项即保持"正向"原行为。
 */
typedef enum : int8_t
{
    LIB_MOTOR_DIRECTION_NORMAL = 1,   /* 正向 */
    LIB_MOTOR_DIRECTION_REVERSE = -1, /* 反向 */
} LibMotorDirection_e;

/*============================ 反馈输入 ============================*/

/**
 * @brief app 从 DrvXxxGetData 拷进来的一帧协议原始量
 * @note 都是**未处理**的：未累加、未偏置、未滤波。跨帧推断与策略由本模块做。
 * @note position 的语义随后端：DJI/LK 单圈 [0,2π)；DM/RS [-p_max, p_max]（跨边界回绕），
 *       后者须把 cfg.position_span 设为 2*p_max 才能正确累加。
 * @note timestamp_us == 0 视为"尚无数据"，闭环返回 0，开环仍可输出。
 * @note 方向取反由 cfg.feedback_direction 统一处理：这里一律填**协议原始量**，不要自己加符号。
 */
typedef struct
{
    float position;        /* rad */
    float speed;           /* rad/s */
    float current;         /* A */
    uint64_t timestamp_us; /* CAN 帧到达时间戳 (us) */
} LibMotorFeedback_s;

/*============================ 配置结构体 ============================*/

/**
 * @brief lib_motor 配置结构体（Config 时整份拷贝进实例）
 * @note 外部前馈指针须由 app 保证长期有效（Config 只存指针）。
 */
typedef struct
{
    /* ---- 控制模式 ---- */
    LibMotorLoop_e loop_type; /* 环路位掩码，见 LibMotorLoop_e */

    /* ---- 方向（不写或为 0 时按 NORMAL 处理，见 LibMotorDirection_e） ---- */
    LibMotorDirection_e motor_direction;    /* 输出方向：SetRef 返回值 × 本值 */
    LibMotorDirection_e feedback_direction; /* 反馈方向：position/speed/current × 本值 */

    /* ---- 位置模式 ---- */
    LibMotorPositionMode_e position_mode;
    float angle_limit_min; /* LIMITED: 限幅下界 / WRAP: 归一化下界 */
    float angle_limit_max; /* LIMITED: 限幅上界 / WRAP: 归一化上界 */
    float position_span;   /* 单范围回绕跨度 (rad)，<=0 则不做多圈累加 */
    float position_offset; /* 位置偏置 (rad)：累加后叠加 */

    /* ---- 速度/电流低通 ---- */
    LibMotorLpf_e lpf_enable; /* 速度低通开关（只管速度；电流见 current_lpf_rc） */
    float lpf_rc;             /* 速度低通时间常数 (s)，<=0 视为不用（透传） */
    float current_lpf_rc;     /* 电流低通时间常数 (s)，<=0 透传。最内环默认**不滤**：
                               * 电流环里塞一个大 RC 会直接吃掉相位裕度，需要时才显式给值 */
    uint8_t speed_ma_enable;  /* 1 = 速度在 IIR 之后再串 2 点滑动平均（零点在 fs/2）。
                               * 消电机静止时编码器 LSB 抖动经内部测速形成的 Nyquist 交替；
                               * 低频只多半个采样周期延迟（500 Hz 下 1 ms，0.9 Hz 处 -0.36°）。
                               * 默认 0，不影响存量轴 */

    /* ---- 前馈来源（三环各一，DISABLE 或指针为空则前馈 0） ---- */
    LibMotorFeedforwardSrc_e angle_feedforward_src;
    LibMotorFeedforwardSrc_e speed_feedforward_src;
    LibMotorFeedforwardSrc_e current_feedforward_src;
    float *angle_feedforward_ptr;
    float *speed_feedforward_ptr;
    float *current_feedforward_ptr;

    /* ---- PID（按 stage 下标；只初始化参与环路的那些） ---- */
    PID_Init_Config_s pid[LIB_MOTOR_STAGE_NUM];

    /* ---- 其他 ---- */
    float dt_max;        /* 单帧 dt 上限 (s)，<=0 不钳位 */
    float stale_gap;     /* 反馈中断判据 (s)：相邻帧时间差大于此值视为通信中断，恢复首帧重新播种
                          * 各环微分状态与低通状态（防止 D 用断前的测量值求导打尖峰）。
                          * <=0 时回退用 dt_max；两者都 <=0 则不检测 */
    uint8_t vofa_enable; /* 1 = 每帧写 VOFA CH1~CH3 并发送；默认 0 */

    /* ---- 连接方式和分频。零初始化沿用每拍串级。 ---- */
    LibMotorLoopMode_e loop_mode;
    uint16_t angle_div;           /* 位置环每 N 次有效控制调用更新一次，0 与 1 等效 */
    uint16_t speed_div;           /* 速度环同样相对基础调用分频，不与 angle_div 相乘 */
    float parallel_current_limit; /* 并联两支路合成电流的绝对值上限 (A)，0 不限 */
} LibMotor_Config_s;

/*============================ 输出数据结构 ============================*/

/**
 * @brief 处理后的反馈量（由 app 直接读 inst->data）
 */
typedef struct
{
    double position;       /* 处理后多圈位置 (rad)：累加 + 偏置(+WRAP 归一化) */
    float position_single; /* 原始单范围位置 (rad)，未乘 feedback_direction */
    int64_t position_cnt;  /* 回绕计数 */
    float speed;           /* 处理后速度 (rad/s)：按 cfg.lpf_rc 低通，未开则透传 */
    float current;         /* 处理后电流 (A)：按 cfg.current_lpf_rc 低通，<=0 透传 */
    uint64_t timestamp_us;
} LibMotor_Data_t;

/*============================ 实例结构体 ============================*/

typedef struct
{
    float elapsed_s;      /* 从上次更新到本拍的累计控制时间 */
    uint16_t skip;        /* 下次计算前还需保持的拍数 */
} LibMotorDivider_s;

typedef struct LibMotorInstance
{
    PIDInstance pid[LIB_MOTOR_STAGE_NUM]; /* 各环 output 同时用于分频保持 */
    LibMotor_Config_s cfg;                /* 配置快照（含 app 传入的指针） */

    /* 反馈后处理状态 */
    float position_single_last;              /* 上次原始位置，用于回绕检测 */
    int64_t position_cnt;                    /* 回绕累加计数 */
    double position_continuous;              /* 连续多圈位置 (rad)：累加+偏置+方向后**不归一化**，供角度环微分 */
    float speed_lpf_state;                   /* 速度低通状态（存 IIR 输出） */
    float speed_ma_prev;                     /* 2 点滑动平均的上一帧速度（IIR 输出） */
    float current_lpf_state;                 /* 电流低通状态 */
    uint64_t feedback_last_ts;               /* 上一帧已处理反馈的 CAN 时间戳 (us)：同帧去重 + 帧间隔 dt */
    uint8_t lpf_seeded;                      /* 低通状态是否已播种（Config/Reset/中断恢复后首帧用原始值播种） */
    uint8_t speed_ma_seeded;                 /* 滑动平均是否已播种（首帧直接透传） */
    uint8_t has_last;                        /* 是否已收到过一帧 */
    uint8_t pid_seeded[LIB_MOTOR_STAGE_NUM]; /* 各环首次计算是否已播种 last_measure */

    LibMotorDivider_s angle_clock;
    LibMotorDivider_s speed_clock;
    uint8_t enable;
    uint8_t registered;

    LibMotor_Data_t data; /* 最近一帧处理后反馈（app 直接读） */
} LibMotorInstance;

/*============================ 实例定义宏 ============================*/

/**
 * @brief 定义控制实例（纯计算对象，无硬件句柄）
 * @example LIB_MOTOR_INSTANCE_DEF(friction_motor_ctrl);
 */
#define LIB_MOTOR_INSTANCE_DEF(name) static LibMotorInstance name = {0}

/*============================ 公开接口 ============================*/

/**
 * @brief 注册（纯计算对象无硬件，仅清零并标记）
 * @param inst 实例指针
 * @return 0 成功，-1 失败
 * @note 调用一次即可，要求在 Config 之前
 */
int8_t LibMotorRegister(LibMotorInstance *inst);

/**
 * @brief 配置（可重入；会重置反馈累加与 PID 状态）
 * @param inst 实例指针
 * @param cfg  配置结构体指针
 * @return 0 成功，-1 参数非法（未知环路、并联缺位置或速度、并联限幅非法等），原配置不变
 * @note 复刻旧 drv_motor：位置环/速度环的 PID 自动补 PID_ENABLE_TRAPEZOID_INTEGRAL；
 *       位置模式为 WRAP 时位置环自动启用误差归一化（范围 = max-min）。
 *       CURRENT 环不做这些默认（新环，保持 app 配置原样）。
 * @note 不改动既有使能态（使能须显式调 LibMotorEnable）。
 */
int8_t LibMotorConfig(LibMotorInstance *inst, const LibMotor_Config_s *cfg);

/**
 * @brief 传入一帧反馈并计算，返回下发量（由 app 周期任务调用）
 * @param inst 实例指针
 * @param ref  参考值（按 loop_type 解释：位置/速度/电流；开环时直接作输出）
 * @param fb   一帧反馈（协议原始量）。NULL 或 timestamp_us==0 视为无数据
 * @param dt   本帧步长 (s)，由 app 传入（APP_TASK_DEF 的 dt 是 ms，须 ×0.001f）
 * @return 下发量。未使能或闭环无反馈时返回 0，开环时为 ref × motor_direction
 * @note 本函数同时承担「设参考值」与「算一帧」两职；处理后的反馈见 inst->data。
 * @note ⚠ **反馈后处理与使能/开环无关**：只要 fb 有效就更新多圈累加/方向/偏置/低通，
 *       失能时输出恒 0，开环时输出 = ref × motor_direction。失能期间也必须每拍喂 fb ——
 *       这样手动转动电机后再使能，位置是连续的。
 * @note 同一 fb（timestamp_us 相同）只会被后处理一次；各环仍按控制调用分频。
 * @note 并联时 ref 是目标位置，目标速度为 0。跟踪运动轨迹使用 LibMotorSetRefWithSpeed。
 */
float LibMotorSetRef(LibMotorInstance *inst, float ref, const LibMotorFeedback_s *fb, float dt);

/**
 * @brief 在 LibMotorSetRef 的最外环 ref 之外，给定独立的目标速度 (rad/s)。
 * @note 同时启用 ANGLE 和 SPEED 时，ref 是位置 (rad)。并联时 speed_ref 是速度 PID 目标，
 *       串级时作为位置 PID 的速度前馈，与 angle_feedforward_ptr 相加，请避免重复给定。
 *       其他掩码忽略 speed_ref，与 LibMotorSetRef 完全相同。
 */
float LibMotorSetRefWithSpeed(LibMotorInstance *inst, float ref, float speed_ref, const LibMotorFeedback_s *fb, float dt);

/**
 * @brief 使能（仅置软件标志；协议层使能由 app 调 DrvXxxSendCmd）
 */
void LibMotorEnable(LibMotorInstance *inst);

/**
 * @brief 失能（清标志并复位 PID；停机还需 app 把返回值 0 下发）
 */
void LibMotorDisable(LibMotorInstance *inst);

/**
 * @brief 复位（清三个 PID 状态与低通状态，不清位置累加）
 */
void LibMotorReset(LibMotorInstance *inst);

#endif /* LIB_MOTOR_USED && LIB_PID_USED && LIB_MATH_USED */

#endif /* __LIB_MOTOR_H */
