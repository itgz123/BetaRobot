/**
 * @file drv_djimotor_broadcast.c
 * @brief DJI 电机（M3508 / M2006 / GM6020 / GM6020_V）纯协议广播驱动实现（一拖四组帧）
 * @author TRW
 * @date 2026-09-21
 *
 * @note 职责边界见 drv_djimotor_broadcast.h：只做字节 ↔ 物理量，不做闭环/滤波/方向/累加/零点
 *
 * @note **两种发送量纲**：电流控制型号的设定值是扭矩 (Nm)，按 Kt 换成电流 raw；
 *       GM6020_V 的设定值是电压 (V)，直接换成电压 raw（不经过 Kt）。
 *       反馈侧不受影响：两种 GM6020 都回"实际转矩电流"，统一按 ±16384 ↔ ±3 A 解。
 *
 * @note **大端陷阱**：DJI 总线是大端（MSB first），而 Cortex-M 是小端。
 *       打包/解析一律用显式字节移位，绝不把控制帧建模成 int16_t[4] 之类的联合体
 *       —— 那种写法在小端机上会整帧字节序反掉，且因为上位机测试也是小端而抓不到。
 */

#include "drv_djimotor_broadcast.h"
#include "app_cfg.h"

#ifdef DRV_DJIMOTOR_BROADCAST_USED

#if defined(HAL_CAN_MODULE_ENABLED) || defined(HAL_FDCAN_MODULE_ENABLED)

#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>
#include <string.h>

#ifndef DRV_DJIMOTOR_BC_LOG_LIMIT
#define DRV_DJIMOTOR_BC_LOG_LIMIT 10
#endif // !DRV_DJIMOTOR_BC_LOG_LIMIT
LOG_INSTANCE_DEF(g_drv_djimotor_bc_log, "drv_djimotor_bc", DRV_DJIMOTOR_BC_LOG_LIMIT);

/*============================================
 *              协议常量
 *============================================*/
/* 组/槽位推导基准：slot = (rx_id - 0x201) % 4，group = (rx_id - 0x201) / 4 */
#define DRV_DJI_GROUP_ID_BASE 0x201u

#define DRV_DJI_ENCODER_RESOLUTION 8192u  // 14 位编码器，整圈 8192
#define DRV_DJI_TWO_PI 6.283185307179586f // 2π

#define DRV_DJI_ENCODER_TO_RAD (DRV_DJI_TWO_PI / 8192.0f) // 编码器原始值 → rad
#define DRV_DJI_RPM_TO_RADPS (DRV_DJI_TWO_PI / 60.0f)     // 转速 rpm → rad/s

/* GM6020 电压控制满量程电压：官方文档只规定 raw 范围 ±25000，未给 V↔raw 比例；
 * 默认按额定 24 V 线性映射（±25000 ↔ ±24 V）。
 * 需要"1 raw = 1 mV"之类的其它标定时，在 app_cfg.h 里覆盖本宏（如 25.0f）即可。 */
#ifndef DRV_DJI_GM6020_V_FULL_SCALE_V
#define DRV_DJI_GM6020_V_FULL_SCALE_V 24.0f
#endif

/*============================================
 *              电机参数表
 *
 * rx_id_base / tx_id / 发送量程 / 反馈电流量程 只由型号决定。
 * 发送侧分两类：
 *   - 电流控制（M3508/M2006/GM6020）：设定值 Nm，raw = Nm / (Kt × A/raw)
 *   - 电压控制（GM6020_V）          ：设定值 V， raw = V / (V/raw)，不经过 Kt
 * 反馈侧两类 GM6020 都回"实际转矩电流"，统一按 ±16384 ↔ ±3 A 解。
 *============================================*/
typedef struct
{
    uint16_t rx_id_base;    // 反馈 ID 基址：rx_id = rx_id_base + motor_id
    uint16_t tx_id[2];      // 控制帧 ID：tx_id[0] 用于 id1-4，tx_id[1] 用于 id5-8
    uint8_t id_max;         // 合法 ID 上限（1~id_max）
    uint8_t tx_is_voltage;  // 发送侧设定值单位：1=电压 (V)，0=扭矩 (Nm)
    float tx_raw_max;       // 发送侧 ±raw 量程
    float tx_unit_max;      // 发送侧满量程物理量：电压控制 = V；电流控制 = A（乘 Kt 前）
    float rx_raw_max;       // 反馈电流 ±raw 量程
    float rx_current_max_a; // 反馈电流满量程 (A)
} DrvDJIMotorBroadcastParams_s;

static const DrvDJIMotorBroadcastParams_s s_dji_params[DRV_DJI_MODEL_NUM] = {
    [DRV_DJI_MODEL_M3508] =
        {
            .rx_id_base = 0x200u,
            .tx_id = {0x200u, 0x1FFu},
            .id_max = 8u,
            .tx_is_voltage = 0u,
            .tx_raw_max = 16384.0f,
            .tx_unit_max = 20.0f,
            .rx_raw_max = 16384.0f,
            .rx_current_max_a = 20.0f,
        },
    [DRV_DJI_MODEL_M2006] =
        {
            .rx_id_base = 0x200u,
            .tx_id = {0x200u, 0x1FFu},
            .id_max = 8u,
            .tx_is_voltage = 0u,
            .tx_raw_max = 10000.0f,
            .tx_unit_max = 10.0f,
            .rx_raw_max = 10000.0f,
            .rx_current_max_a = 10.0f,
        },
    [DRV_DJI_MODEL_GM6020] =
        {
            .rx_id_base = 0x204u,
            .tx_id = {0x1FEu, 0x2FEu},
            .id_max = 7u,
            .tx_is_voltage = 0u,
            .tx_raw_max = 16384.0f,
            .tx_unit_max = 3.0f,
            .rx_raw_max = 16384.0f,
            .rx_current_max_a = 3.0f,
        },
    /* GM6020 电压控制：raw 范围 ±25000，满量程电压由 DRV_DJI_GM6020_V_FULL_SCALE_V 决定
     * （默认 24 V 额定电压；实际输出电压随母线电压缩放）。 */
    [DRV_DJI_MODEL_GM6020_V] =
        {
            .rx_id_base = 0x204u,
            .tx_id = {0x1FFu, 0x2FFu},
            .id_max = 7u,
            .tx_is_voltage = 1u,
            .tx_raw_max = 25000.0f,
            .tx_unit_max = DRV_DJI_GM6020_V_FULL_SCALE_V,
            .rx_raw_max = 16384.0f,
            .rx_current_max_a = 3.0f,
        },
};

_Static_assert(sizeof(s_dji_params) / sizeof(s_dji_params[0]) == DRV_DJI_MODEL_NUM, "DJI 参数表长度必须等于型号数");

/*============================================
 *              CAN 接收回调（ISR）
 *
 * 就地解析写进双缓冲里"当前 ISR 正在写"的那一份，写完翻索引。
 * 读者读的是另一份，所以永远拿到完整的一帧，不会被半截数据打断。
 *============================================*/
static void DrvDJIMotorBroadcastRxCallback(CANInstance *can, const CAN_Pack_s *pack)
{
    if (!can || !can->parent)
        return;

    DrvDJIMotorBroadcast_s *inst = (DrvDJIMotorBroadcast_s *)can->parent;

    /* 喂狗：DJI 反馈帧无回显字节，收到该 rx_id 的帧即说明通信在线 */
    if (inst->daemon)
        DaemonReload(inst->daemon);

    const uint8_t *d = pack->data;

    /* 大端解码：高字节在前，与端序无关（移位天然得到补码） */
    uint16_t raw_encoder = (uint16_t)(((uint16_t)d[0] << 8) | (uint16_t)d[1]);
    int16_t raw_speed = (int16_t)(((uint16_t)d[2] << 8) | (uint16_t)d[3]);
    int16_t raw_current = (int16_t)(((uint16_t)d[4] << 8) | (uint16_t)d[5]);

    const DrvDJIMotorBroadcastProtocolMap_s *map = &inst->proto_map;
    DrvDJIMotorBroadcastData_s *out = &inst->data[inst->data_idx];

    out->position = (float)raw_encoder * map->encoder_to_rad; // 单圈 [0, 2π)
    out->speed = (float)raw_speed * map->rpm_to_radps;
    out->current = (float)raw_current * map->a_per_lsb;
    out->torque = (float)raw_current * map->nm_per_lsb;
    out->temperature = (int8_t)d[6];
    out->error = d[7];
    out->timestamp_us = DWT_GetTimeUs();

    /* flip 双缓冲索引：写完才翻，读者看不到半截帧 */
    inst->data_idx = (uint8_t)(!inst->data_idx);
}

/*============================================
 *        CAN 错误 / 逐帧发送结果（drv 层错误处理）
 *
 * app 不主动检查错误，bsp 两条上报通道就都得由本层接住：
 *   - err_callback        ：总线/硬件级事件。它是**外设级广播**（同一条总线上的所有实例
 *                           都收到同一个原因，见 bsp_can.h 契约），故本层只做限频日志，
 *                           不做"只对自己成立"的状态复位（那会误伤同总线的其他实例）；
 *   - tx_complete_callback：**逐帧**结果。result != BSP_OK 即这一帧确实没发出去
 *                           （仲裁失败 / 发送错误 / 被取消 / 溯源丢失）——
 *                           旧实现只计"入队失败"（CANTransmit 的返回值），
 *                           帧入队之后的失败是全静默的。
 * 本层不做策略性动作：控制帧是周期性的，丢一帧下一周期自然补上；重试只会拖乱控制周期。
 *============================================*/

static void DrvDJIMotorBroadcastErrHook(CANInstance *can, CAN_ErrReason_e reason)
{
    (void)can; /* 广播：错误归整条总线，不属于某个实例；分类计数在 bsp 的 s_*_status[] 里 */

    /* 限频靠 LOG_INSTANCE_DEF 的 times_per_second（CAN_ERR_PROTOCOL 在总线异常时可每帧一次，
     * 没有这个上限会刷屏），细分原因/错误计数器见 bsp/bsp_can.md 的状态变量表 */
    BSPLOG(&g_drv_djimotor_bc_log, (reason == CAN_ERR_BUS_OFF) ? LOG_LEVEL_ERROR : LOG_LEVEL_WARNING, "CAN bus error, reason=%u", (unsigned)reason);
}

static void DrvDJIMotorBroadcastTxHook(CANInstance *can, uint32_t tx_mailbox, BSP_Status_e result)
{
    /* 组播帧经"该 tx_id 的首个成员"的 CAN 实例发出（GroupSend 的 tx_cans[]），
     * 故 can->parent 必然落回组内某个成员，再由它取回组 */
    DrvDJIMotorBroadcast_s *inst = (can != NULL) ? (DrvDJIMotorBroadcast_s *)can->parent : NULL;

    (void)tx_mailbox; /* 一帧带 4 个电机，失败不摊到具体电机，也不需要区分帧来源 */
    if (inst == NULL || inst->group == NULL || result == BSP_OK)
        return;

    inst->group->tx_fail++; /* 与 GroupSend 记的"入队失败"共用组计数器（只增不清，调试用） */
    BSPLOG(&g_drv_djimotor_bc_log, LOG_LEVEL_WARNING, "group frame not sent (result=%d)", (int)result);
}

/*============================================
 *              注册
 *============================================*/
/**
 * @brief 注册 DJI 广播电机实例（仅调用一次）
 * @note 只注册 CAN/Daemon 实例，不配置电机参数（由 Config 负责）
 */
int8_t DrvDJIMotorBroadcastRegister(DrvDJIMotorBroadcast_s *inst)
{
    if (!inst)
        return -1;

    /* 防重复注册 */
    if (inst->can && inst->can->parent == inst)
        return -1;

    if (inst->can)
    {
        if (CANRegister(inst->can) != BSP_OK)
            return -1;
        inst->can->parent = inst;
    }

    if (inst->daemon)
        DaemonRegister(inst->daemon);

    return 0;
}

/*============================================
 *              配置
 *============================================*/
/**
 * @brief 配置 DJI 广播电机并挂到组（可重复调用）
 * @note 要求先 Register。失败路径不动组成员关系。
 */
int8_t DrvDJIMotorBroadcastConfig(DrvDJIMotorBroadcast_s *inst, const DrvDJIMotorBroadcastConfig_s *cfg)
{
    if (!inst || !cfg || !cfg->group)
        return -1;

    DrvDJIMotorBroadcastGroup_s *group = cfg->group;

    /* 组表按 can_e 索引，索引发生在 CANConfig 之前，必须显式边界检查 */
    if (cfg->can_e >= CAN_NUM_MAX)
        return -1;
    if (cfg->model >= DRV_DJI_MODEL_NUM)
        return -1;
    if (cfg->torque_constant <= 0.0f)
        return -1;

    /* 型号参数表在边界检查之后再取，下面所有推导都来自它 */
    const DrvDJIMotorBroadcastParams_s *params = &s_dji_params[cfg->model];

    /* GM6020/GM6020_V 只有 ID 1~7（8 号会和 0x20C 之外的保留区冲突） */
    if (cfg->motor_id < 1u || cfg->motor_id > params->id_max)
        return -1;

    uint16_t rx_id = (uint16_t)(params->rx_id_base + cfg->motor_id);
    uint16_t tx_id = params->tx_id[(cfg->motor_id - 1u) / 4u];
    uint8_t slot = (uint8_t)((rx_id - DRV_DJI_GROUP_ID_BASE) % DRV_DJI_BC_SLOTS);

    /* 组归属：一条总线一组，成员必须同 can_e */
    if (group->member_count == 0u)
        group->can_e = cfg->can_e;
    else if (group->can_e != cfg->can_e)
        return -1;

    /* 槽位冲突：空 → 占；属于自己 → 原地更新；别人 → 拒绝
     * （同族 id 冲突靠这里拦：M3508 id5 与 GM6020 id1 都落 rx 0x205 / 槽位 0；
     *   GM6020_V id1-4 与 M3508/M2006 id5-8 共用 0x1FF，也是同 id 才冲突） */
    if (group->slots[slot] && group->slots[slot] != inst)
        return -1;

    /* CAN 滤波器 + 工作模式：只收本电机 rx_id 的反馈帧 */
    if (inst->can)
    {
        inst->can_filter.mode = CAN_FILTER_MODE_LIST;
        inst->can_filter.id0 = rx_id;
        inst->can_filter.id1 = CAN_ID_UNUSED;
        inst->can_filter.frame_type = CAN_STANDARD_DATA_FRAME;
        inst->can_filter.callback = DrvDJIMotorBroadcastRxCallback;

        CAN_Config_s can_cfg = {
            .can_e = cfg->can_e,
            .mode = CAN_FRAME_FORMAT_CLASSIC,
            .parent = inst, /* 必须：CANConfig 会覆盖 parent，不设则回调取 can->parent 失效 */
            .filters = &inst->can_filter,
            .filter_num = 1,
            .tx_complete_callback = DrvDJIMotorBroadcastTxHook, /* 逐帧结果：这一帧到底发出去没有 */
            .err_callback = DrvDJIMotorBroadcastErrHook,        /* 总线/硬件级事件（ISR 广播） */
        };
        if (CANConfig(inst->can, &can_cfg) != BSP_OK)
            return -1;
    }

    /* 协议映射：预计算 raw ↔ 物理量换算因子
     * 发送侧：电流控制先把 A/raw 乘 Kt 变成 Nm/raw；电压控制直接用 V/raw。
     * 反馈侧：两种 GM6020 都是 ±3 A ↔ ±16384，与发送模式无关。 */
    DrvDJIMotorBroadcastProtocolMap_s *map = &inst->proto_map;

    float tx_unit_per_raw = params->tx_unit_max / params->tx_raw_max;
    if (!params->tx_is_voltage)
        tx_unit_per_raw *= cfg->torque_constant;

    map->torque_constant = cfg->torque_constant;
    map->tx_raw_max = params->tx_raw_max;
    map->tx_unit_per_raw = tx_unit_per_raw;
    map->inv_tx_unit_per_raw = 1.0f / tx_unit_per_raw;
    map->a_per_lsb = params->rx_current_max_a / params->rx_raw_max;
    map->nm_per_lsb = cfg->torque_constant * map->a_per_lsb;
    map->encoder_to_rad = DRV_DJI_ENCODER_TO_RAD;
    map->rpm_to_radps = DRV_DJI_RPM_TO_RADPS;

    /* 标识与超时 */
    inst->model = cfg->model;
    inst->motor_id = cfg->motor_id;
    inst->rx_id = rx_id;
    inst->tx_id = tx_id;
    inst->timeout_ms = cfg->timeout_ms;

    /* 槽位簿记：先释放旧槽位（仅当旧组该槽位仍指向自己），再占新槽位。
     * 顺序不能反：新槽位校验通过之前若先释放旧槽位，失败时成员关系就残缺了。 */
    if (inst->group && inst->group->slots[inst->slot] == inst)
    {
        inst->group->slots[inst->slot] = NULL;
        if (inst->group->member_count > 0u)
            inst->group->member_count--;
    }
    group->slots[slot] = inst;
    group->member_count++; /* 上一步释放的若是同一槽位，这里补回，净效果不变 */

    inst->group = group;
    inst->slot = slot;

    /* 状态清零（无使能开关，设定值一律归零：重新绑定/换槽后必须重新 SetRef 才会再输出；
     * 双缓冲清零后 GetData 在收到首帧前自然返回全 0） */
    inst->ref = 0.0f;
    memset(inst->data, 0, sizeof(inst->data));
    inst->data_idx = 0;

    /* daemon：只当通信看门狗用，**刻意不挂离线回调**。
     * ① 离线事件的检测、状态转换与日志都由 drv_daemon 自己完成（OFFLINE / back ONLINE，
     *    见 drv_daemon.c），本层再挂一个每次 tick 都被调用的回调只会重复动作、刷日志；
     * ② 广播协议没有"恢复帧"（无协议级使能/清错可重发），本层也没有算法层状态可复位
     *    （旧驱动的回调是 reset PID，那属于算法层）；
     * ③ 真正的"发送侧出问题"已由 ErrHook / TxHook 接住（错误与逐帧结果都进组计数与日志）。 */
    if (inst->daemon)
    {
        Daemon_Config_s daemon_cfg = {
            .callback = NULL,
            .fault_action = cfg->fault_action,
            .owner_id = inst,
            .reload_count = cfg->reload_count,
        };
        DaemonConfig(inst->daemon, &daemon_cfg);
    }

    return 0;
}

/*============================================
 *              设定值
 *============================================*/
void DrvDJIMotorBroadcastSetRef(DrvDJIMotorBroadcast_s *inst, float ref)
{
    if (!inst)
        return;
    inst->ref = ref;
}

/*============================================
 *              组发送
 *============================================*/
/**
 * @brief 发送一组 DJI 控制帧
 * @param group 广播组（app 持有）
 *
 * @note 按 rx_id 分组时，组 1（rx 0x205~0x208）可能同时挂：
 *         - M3508/M2006 id5-8 → tx 0x1FF
 *         - GM6020 id1-4      → tx 0x1FE
 *         - GM6020_V id1-4    → tx 0x1FF（与 M3508/M2006 id5-8 共帧，同 id 才冲突）
 *       rx 不冲突可以共组；帧 ID 不同的（0x1FF 与 0x1FE）按 tx_id 分别发。
 *       同 tx_id 的不同型号共用一帧，各自按本型号的量纲换算后写自己的通道。
 *       tx_id 不匹配的槽位必须留 0，否则会把一个电机的设定值写进另一型号的帧里。
 */
void DrvDJIMotorBroadcastGroupSend(DrvDJIMotorBroadcastGroup_s *group)
{
    if (!group || group->member_count == 0u)
        return;

    /* Step 1: 收集组内出现过的不同 tx_id 及发送所需的 CAN 实例/超时（实际最多 2 种） */
    uint16_t tx_ids[DRV_DJI_BC_SLOTS];
    CANInstance *tx_cans[DRV_DJI_BC_SLOTS];
    uint32_t tx_timeouts[DRV_DJI_BC_SLOTS];
    uint8_t tx_count = 0;

    for (uint8_t i = 0; i < DRV_DJI_BC_SLOTS; i++)
    {
        DrvDJIMotorBroadcast_s *inst = group->slots[i];
        if (!inst || !inst->can)
            continue;

        uint8_t found = 0;
        for (uint8_t j = 0; j < tx_count; j++)
        {
            if (tx_ids[j] == inst->tx_id)
            {
                found = 1;
                break;
            }
        }
        if (found)
            continue;

        tx_ids[tx_count] = inst->tx_id;
        tx_cans[tx_count] = inst->can;            /* 同组同 can_e，用哪个成员的实例都一样 */
        tx_timeouts[tx_count] = inst->timeout_ms; /* 沿用该成员的 Config 超时 */
        tx_count++;
    }

    /* Step 2: 每个 tx_id 一个控制帧，槽位 = 帧内通道序号 */
    for (uint8_t t = 0; t < tx_count; t++)
    {
        CAN_Pack_s pack = {.id = tx_ids[t], .frame_type = CAN_STANDARD_DATA_FRAME, .len = 8};

        for (uint8_t i = 0; i < DRV_DJI_BC_SLOTS; i++)
        {
            int16_t raw = 0;
            DrvDJIMotorBroadcast_s *inst = group->slots[i];

            if (inst && inst->can && inst->tx_id == tx_ids[t])
            {
                const DrvDJIMotorBroadcastProtocolMap_s *map = &inst->proto_map;

                /* 设定值 → 电调 raw（电流控制：Nm；电压控制：V），先钳位再四舍五入
                 * （保证钳位后的值不会溢出 int16） */
                float raw_f = inst->ref * map->inv_tx_unit_per_raw;
                if (!isfinite(raw_f))
                    raw_f = 0.0f;
                if (raw_f < -map->tx_raw_max)
                    raw_f = -map->tx_raw_max;
                else if (raw_f > map->tx_raw_max)
                    raw_f = map->tx_raw_max;

                raw = (int16_t)(raw_f >= 0.0f ? raw_f + 0.5f : raw_f - 0.5f);
            }

            /* 大端写入（MSB first）：负数取补码后天然得到正确的两个字节 */
            pack.data[i * 2] = (uint8_t)((uint16_t)raw >> 8);
            pack.data[i * 2 + 1] = (uint8_t)((uint16_t)raw & 0xFFu);
        }

        /* 组播帧一帧带 4 个电机，失败摊到哪个电机都不对 → 记在组上（见 GroupSend 的说明） */
        if (CANTransmit(tx_cans[t], &pack, tx_timeouts[t], NULL, NULL) != BSP_OK)
            group->tx_fail++;
    }
}

/*============================================
 *              反馈获取
 *============================================*/
DrvDJIMotorBroadcastData_s DrvDJIMotorBroadcastGetData(const DrvDJIMotorBroadcast_s *inst)
{
    DrvDJIMotorBroadcastData_s zero = {0};
    if (!inst)
        return zero;

    /* ISR 写的是 data[data_idx]，就绪的是另一个。
     * 一帧都没收到时 data[] 仍是 Config 清零后的全 0，故无需 data_valid 标志。
     * 需要判"是否收到过"看 timestamp_us == 0（真实帧的时间戳不会为 0）。 */
    return inst->data[!inst->data_idx];
}

#endif /* HAL_CAN_MODULE_ENABLED || HAL_FDCAN_MODULE_ENABLED */

#endif /* DRV_DJIMOTOR_BROADCAST_USED */
