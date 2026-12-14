/**
 * @file bsp_fdcan.c
 * @brief FDCAN驱动封装实现（H7 平台，经典 CAN / CAN FD）
 *
 * @note 与 bsp_bxcan.c 共用统一接口（CANRegister / CANConfig / CANTransmit）。
 *       发送/接收机制跟随 CubeMX 配置（首次配置时读 hfdcan->Init 自动适配）：
 *         - 接收：Rx FIFO0（全局过滤全通，只走 Rx FIFO），收帧后软件过滤分发
 *         - 发送：Tx FIFO（HAL_FDCAN_AddMessageToTxFifoQ），tx_free_level = 剩余可发送元素数
 *         - 发送完成：Tx Event FIFO + MessageMarker 溯源（8-bit = 代际 3 位 | 槽位 5 位，见下方私有宏），
 *           对应 BxCAN 的邮箱索引
 *       额外负责发送溯源与逐帧结果收口、错误分类统计与总线级错误广播、Tx Event 丢失后的
 *       marker 池回收。
 *       本文件仅在 BSP_CAN_IP == BSP_CAN_IP_FDCAN 时编译。
 */

#include "bsp_can.h"
#include "app_cfg.h"

#ifdef BSP_CAN_USED

#if BSP_CAN_IP == BSP_CAN_IP_FDCAN

#include "bsp_assert.h"
#include "bsp_log.h"
#include "bsp_dwt.h"

/*------------- 私有宏 --------------*/
#define FDCAN_TX_MARKER_NUM 32 // 槽位数（对应 BxCAN 的 3 个邮箱索引；TxEventsNbr=32 和 TxFifoQueueElmtsNbr=32 都是 32）

/* 硬件 MessageMarker 是 8-bit，故拆成 [代际 3 位 | 槽位 5 位]：
 *   高 3 位 = 该槽位的"代际"，槽位每次被回收就 +1（模 8）
 *   低 5 位 = 槽位号 0~31（对外出参 tx_mailbox 用的就是这个编码后的值，属于不透明标记，
 *            调用方只应原样回传给回调做比对，不要解释它的数值）
 * 为什么要代际：槽位回收后会被新帧复用，而旧帧的 Tx Event 可能仍在 FIFO 里排队。
 * 事件弹出时只带 MessageMarker，若无代际就无法区分"这是我这次发的帧"还是"上一轮的旧帧"，
 * 会把上一轮帧的结果错误地记到新的发起者头上（并提前清掉它正在等结果的槽）。
 * 3 位代际意味着一帧从入队到事件弹出之间要经历 8 次回收（≈256 个丢失事件）才会撞车，
 * 而 8-bit 是硬件上限，故取满。 */
#define FDCAN_TX_MARKER_SLOT_BITS 5
#define FDCAN_TX_MARKER_SLOT_MASK ((uint32_t)FDCAN_TX_MARKER_NUM - 1u)
#define FDCAN_TX_MARKER_GEN_MASK 0x07u

/* marker 槽"在途超时"阈值（us）：正常一帧在 1Mbps 总线上几百 us 内必收到 Tx Event，
 * 这里取远大于合法在途时间的值。仅用于 marker 池满时的兜底回收（见 FDCAN_ReclaimStale）：
 * 槽被占超过这个时间还没收口，说明事件永久丢了 / 槽泄漏了，不回收就是永久 BSP_BUSY。 */
#ifndef FDCAN_TX_MARKER_TIMEOUT_US
#define FDCAN_TX_MARKER_TIMEOUT_US 50000u
#endif

/* DLC 码（0~15）→ 实际字节数（与 HAL 内部 DLCtoBytes 表一致） */
static const uint8_t s_fdcan_dlc_bytes[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

/*------------- 私有变量 --------------*/
#ifndef BSP_FDCAN_LOG_LIMIT
#define BSP_FDCAN_LOG_LIMIT 10
#endif                                                         // !BSP_FDCAN_LOG_LIMIT
LOG_INSTANCE_DEF(g_can_log, "bsp_fdcan", BSP_FDCAN_LOG_LIMIT); // CAN 日志实例
static uint8_t s_can_idx = 0;
#if CAN_INSTANCE_NUM > 0
static CANInstance *s_can_instance[CAN_INSTANCE_NUM] = {NULL};
#else
static CANInstance **s_can_instance = NULL;
#endif

// 发送溯源表：每个 FDCAN 的每个 MessageMarker 当前属于哪个实例（发送完成回调据此回调）
static CANInstance *s_fdcan_tx_owner[CAN_NUM_MAX][FDCAN_TX_MARKER_NUM] = {{NULL}};

// 槽位代际表：见 FDCAN_TX_MARKER_SLOT_BITS 处的说明。仅在回收（Reclaim）一个槽时 +1，
// 用于让"回收前发出的旧帧"的迟到 Tx Event 能被识别出来并丢弃。
static uint8_t s_fdcan_tx_gen[CAN_NUM_MAX][FDCAN_TX_MARKER_NUM] = {{0}};

// 槽位占用时刻（DWT us）：仅用于 FDCAN_ReclaimStale 判断"在途太久"的兜底回收
static uint64_t s_fdcan_tx_stamp[CAN_NUM_MAX][FDCAN_TX_MARKER_NUM];

// 槽位对应的 Tx FIFO 元素号（0~31）：发送超时分支只取消本实例的帧时，需要按元素号写 TXBCR。
// 只有 owner 非空时才有意义；入队成功后在入队临界区里记录（见 CANTransmit）。
static uint8_t s_fdcan_tx_elem[CAN_NUM_MAX][FDCAN_TX_MARKER_NUM];

// 外设启动标志：全部初始化步骤成功后才置位。HAL State 中途失败后无法据此重试，必须用独立标志兜底
static uint8_t s_fdcan_started[CAN_NUM_MAX] = {0};

#if defined(BSP_CAN_LIST_LUT_USED)
/*------------- 接收 LIST 查表加速（标准 ID 直接索引，省双重循环线性扫描） -------------
 * s_fdcan_list_lut[CAN][ID] = 该标准 ID 的 LIST filter 所属实例（CANConfig 时登记）
 * 分发时按 ID 直接索引命中实例（再扫该实例 filters 精确匹配），替代全 CAN 线性扫描。
 * 一个 (CAN, ID) 只存一个实例指针：同 ID 多实例注册时后写覆盖前写（后注册实例优先）。
 */
static CANInstance *s_fdcan_list_lut[CAN_NUM_MAX][0x800]; /* 标准 ID(0~0x7FF) → 实例指针 */

/* 调试辅助：该 CAN 是否已有 LIST 标准帧查表槽位被登记（1=被覆盖过，调试器直接 Watch） */
volatile uint8_t s_fdcan_list_lut_used[CAN_NUM_MAX] = {0};
#endif

/*------------- CAN 外设状态/错误统计（调试用，调试器直接 Watch s_fdcan_status） --------------*/

/**
 * @brief FDCAN 外设状态与错误统计（每 CAN 一份）
 * @note 纯调试辅助：只增不清，需要清零可在调试器里直接写 0。
 *       信息来源：错误回调（①）、RxFIFO0 FULL/MESSAGE_LOST（②）、CANTransmit 的失败返回（③）、
 *       TxEventFifo 事件与 FULL/LOST（④），外加便于"判断当前状态"的实时快照。
 */
typedef struct
{
    /* 收发计数 */
    uint32_t tx_ok;           /* 发送完成次数（TxEventFifo 弹事件，每事件 +1） */
    uint32_t tx_fail;         /* CANTransmit 返回非 BSP_OK 次数 */
    uint32_t tx_busy;         /* └ 其中"资源满且不等待"（BSP_BUSY）的次数——含 marker 池被占满 */
    uint32_t tx_timeout;      /* └ 其中等 Tx FIFO 耗尽 timeout_ms（BSP_TIMEOUT）的次数 */
    uint32_t tx_isr_clamp;    /* 中断上下文里被钳成"不等待"的发送次数（见 CANTransmit 入口） */
    uint32_t tx_abort;        /* 被 CANRecover / 发送超时主动取消的在途帧数 */
    uint32_t tx_abort_late;   /* 取消请求迟到、帧仍发出去的事件数（Tx Event 的 IN_SPITE_OF_ABORT） */
    uint32_t rx_ok;           /* 成功收帧次数 */
    uint32_t rx_full;         /* RxFIFO0 FULL 事件次数 */
    uint32_t rx_lost;         /* RxFIFO0 MESSAGE_LOST 丢帧次数 */
    uint32_t tx_event_lost;   /* TxEventFifo FULL/LOST 次数（溯源表丢失） */
    uint32_t marker_reclaim;  /* 因溯源丢失而回收的 marker 槽数（TxEvent FULL/LOST 或 CANRecover） */
    uint32_t tx_result_stale; /* 代际不符而丢弃的迟到 Tx Event 数（槽位已被回收并复用，结果不能归给新占用者） */
    /* 错误计数 */
    uint32_t err_bus_off;    /* bus-off 进入次数 */
    uint32_t err_passive;    /* error passive 进入次数 */
    uint32_t err_warning;    /* error warning 进入次数 */
    uint32_t err_event;      /* 硬件累计错误事件数（ECR.CEL 差值累加，CEL 饱和 255 但取增量不受影响） */
    uint32_t err_ram_access; /* Message RAM 访问失败次数（IR.IRA，配置级严重故障，正常从不触发） */
    /* 恢复计数（CANRecover） */
    uint32_t recover_ok;   /* 恢复后总线可用次数 */
    uint32_t recover_fail; /* 恢复后仍 bus-off / Tx FIFO 仍占满的次数 */
    /* 实时状态快照（最近一次采样） */
    uint8_t bus_off;       /* PSR.BO */
    uint8_t error_passive; /* PSR.EP */
    uint8_t error_warning; /* PSR.EW */
    uint8_t lec;           /* PSR.LEC 上次错误码 */
    uint8_t tec;           /* ECR.TEC */
    uint8_t rec;           /* ECR.REC */
    uint8_t tx_free;       /* TXFQS 空闲元素数（发送后采样） */
    uint8_t tx_owner_busy; /* 已入队但结果尚未收口的帧数（应 ≤ 32，总线安静时归零；长期不归零=marker 池泄漏） */
    uint8_t rx_fifo0_fill; /* RXF0S.F0FL（收帧回调入口采样，反映突发深度） */
    uint64_t last_err_us;  /* 最近一次错误回调的 DWT 时间戳（us），用于判断错误是否已经停止 */
} CAN_FdcanStatus_s;

/* 调试时 Watch 查看；volatile 保证调试器读到实时值、ISR 内写不被优化 */
volatile CAN_FdcanStatus_s s_fdcan_status[CAN_NUM_MAX];

/* ECR.CEL 上次采样值（用于把硬件错误日志差值累加进 err_event） */
static uint8_t s_fdcan_hw_err_log[CAN_NUM_MAX] = {0};

/*------------- 私有函数：工具 --------------*/

/**
 * @brief hfdcan → can_e 索引（hfdcan_1/2/3 对应 can_map 下标）
 */
static uint8_t FDCAN_HcanToIndex(const FDCAN_HandleTypeDef *hfdcan)
{
    uint8_t i;

    for (i = 0; i < CAN_NUM_MAX; i++)
    {
        if (can_map[i].handle == hfdcan)
            return i;
    }
    return CAN_NUM_MAX;
}

/**
 * @brief 采样并统计 Message RAM 访问失败（IR.IRA 粘滞位）
 * @param can_idx can_e 索引
 * @param hfdcan  FDCAN 句柄
 * @retval 1 本次采样发现新的 RAM 访问失败；0 没有
 * @note IRQHandler 对 RAM_ACCESS_FAILURE 只置 hfdcan->ErrorCode 无回调，故在各回调里采样清零。
 *       RAM 访问失败为配置级严重故障（正常运行时从不触发）。返回值交给调用方广播
 *       CAN_ERR_HW —— 本函数在文件前部定义，拿不到后面才定义的 FDCAN_NotifyError。
 */
static uint8_t FDCAN_SampleRamAccessFail(uint8_t can_idx, FDCAN_HandleTypeDef *hfdcan)
{
    if (can_idx >= CAN_NUM_MAX)
        return 0;
    if (hfdcan->ErrorCode & HAL_FDCAN_ERROR_RAM_ACCESS)
    {
        s_fdcan_status[can_idx].err_ram_access++;
        CLEAR_BIT(hfdcan->ErrorCode, HAL_FDCAN_ERROR_RAM_ACCESS);
        return 1;
    }
    return 0;
}

/**
 * @brief 字节数 → DLC 码（FD 帧按不小于 len 的档位取整）
 * @retval >=0 DLC 码（0~15）
 * @retval -1  len > 64，超出 FD 上限（兜底；正常流程 CANTransmit 入口已校验，此处防御非法 DLC 写入）
 */
static int32_t FDCAN_BytesToDlc(uint8_t len)
{
    if (len <= 8)
        return len; // DLC 0~8 与字节数一致
    if (len <= 12)
        return FDCAN_DLC_BYTES_12;
    if (len <= 16)
        return FDCAN_DLC_BYTES_16;
    if (len <= 20)
        return FDCAN_DLC_BYTES_20;
    if (len <= 24)
        return FDCAN_DLC_BYTES_24;
    if (len <= 32)
        return FDCAN_DLC_BYTES_32;
    if (len <= 48)
        return FDCAN_DLC_BYTES_48;
    if (len <= 64)
        return FDCAN_DLC_BYTES_64;
    return -1;
}

/**
 * @brief FDCAN 元素尺寸枚举 → 实际字节数（与 TxElmtSize 越界校验配套）
 * @param elmt_size HAL 数据元素尺寸枚举（FDCAN_DATA_BYTES_*）
 * @retval 对应字节数（未知值退回 8，保证按最小值校验不误拒）
 */
static uint8_t FDCAN_ElmtSizeToBytes(uint32_t elmt_size)
{
    switch (elmt_size)
    {
    case FDCAN_DATA_BYTES_8:
        return 8;
    case FDCAN_DATA_BYTES_12:
        return 12;
    case FDCAN_DATA_BYTES_16:
        return 16;
    case FDCAN_DATA_BYTES_20:
        return 20;
    case FDCAN_DATA_BYTES_24:
        return 24;
    case FDCAN_DATA_BYTES_32:
        return 32;
    case FDCAN_DATA_BYTES_48:
        return 48;
    case FDCAN_DATA_BYTES_64:
        return 64;
    default:
        return 8;
    }
}

/**
 * @brief 帧类型与工作模式兼容性检查（FD 帧格式没有 RTR 位，不存在远程帧）
 * @param mode       实例工作模式（CAN_Mode_Type_e）
 * @param frame_type 帧类型（CAN_Frame_Type_e）
 * @retval 0  兼容
 * @retval -1 不兼容：非经典模式下出现远程帧
 * @note 经典模式（CAN_FRAME_FORMAT_CLASSIC）允许远程帧；FD/FD_BRS 模式拒绝远程帧。
 */
static int8_t FDCAN_CheckFrameTypeCompatible(CAN_Mode_Type_e mode, CAN_Frame_Type_e frame_type)
{
    if (mode == CAN_FRAME_FORMAT_CLASSIC)
        return 0;
    if (frame_type == CAN_STANDARD_REMOTE_FRAME || frame_type == CAN_EXTENDED_REMOTE_FRAME)
    {
        BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "FD 模式(mode=%d)不支持远程帧(frame_type=%d)，FD 帧格式无 RTR 位!", mode, frame_type);
        return -1;
    }
    return 0;
}

#if defined(BSP_CAN_LIST_LUT_USED)
/*------------- 接收 LIST 查表：登记（宏 BSP_CAN_LIST_LUT_USED 启用，否则走下方循环判断） --------------*/

/**
 * @brief 判断 filter 是否可被 LIST 查表覆盖（LIST 模式 + 标准帧类型 + 至少一个 ID 在 0~0x7FF）
 * @note 与 CAN_FilterMatch 的 LIST 分支对齐：标准帧 pack->id <= 0x7FF，ID >0x7FF 视为 unused
 *       （永远匹配不到标准帧，不落槽）；frame_type 为标准数据/远程帧。
 */
static uint8_t FDCAN_ListLutCoverable(const CAN_Filter_s *f)
{
    if (f->mode != CAN_FILTER_MODE_LIST)
        return 0;
    if (f->frame_type != CAN_STANDARD_DATA_FRAME && f->frame_type != CAN_STANDARD_REMOTE_FRAME)
        return 0;
    if ((f->id0 > 0x7FF) && (f->id1 > 0x7FF))
        return 0;
    return 1;
}

/**
 * @brief 登记实例的 LIST 标准帧 filter 到查表槽位（CANConfig 调用，增量注册/重配置天然支持）
 * @note 只登记「标准帧 + LIST 模式」且 ID 合法的 filter：id0 必填（≤0x7FF）、id1 可空
 *       （CAN_ID_UNUSED 表示仅匹配 id0）；任一真实 ID >0x7FF 属配置非法，整条跳过不入表（日志告警）。
 *       同 (CAN, ID) 已被其他实例占用时后写覆盖前写，后注册实例优先。
 */
static void FDCAN_ListLutRegister(CANInstance *inst)
{
    uint8_t ci = inst->can_e;
    uint8_t j;

    if (ci >= CAN_NUM_MAX)
        return;
    for (j = 0; j < inst->filter_num; j++)
    {
        CAN_Filter_s *f = &inst->filters[j];

        if (f->callback == NULL)
            continue; /* 无回调，循环路径也跳过，不入表 */
        if (f->mode != CAN_FILTER_MODE_LIST)
            continue; /* MASK/RANGE 不入表，由循环兜底 */
        /* 扩展帧 LIST 不入表（29 位 ID 允许 >0x7FF），由循环兜底 */
        if (f->frame_type != CAN_STANDARD_DATA_FRAME && f->frame_type != CAN_STANDARD_REMOTE_FRAME)
            continue;

        /* 标准帧 LIST 校验：id0 必填、id1 可空(CAN_ID_UNUSED)；任一真实 ID >0x7FF 判非法，整条跳过 */
        if ((f->id0 > 0x7FF) || ((f->id1 != CAN_ID_UNUSED) && (f->id1 > 0x7FF)))
        {
            BSPLOG(&g_can_log, LOG_LEVEL_WARNING, "LIST 标准帧 filter ID 非法(id0=0x%lX id1=0x%lX)整条跳过，不入表", (unsigned long)f->id0,
                   (unsigned long)f->id1);
            continue;
        }
        /* 登记槽位并标记该 CAN 查表已被覆盖（调试直接 Watch s_fdcan_list_lut_used） */
        s_fdcan_list_lut_used[ci] = 1;
        if ((f->id0 == f->id1) || (f->id1 == CAN_ID_UNUSED))
            s_fdcan_list_lut[ci][(uint16_t)f->id0] = inst; /* 单 ID：只落 id0 一槽 */
        else
        {
            s_fdcan_list_lut[ci][(uint16_t)f->id0] = inst; /* 双 ID：id0/id1 各落一槽 */
            s_fdcan_list_lut[ci][(uint16_t)f->id1] = inst;
        }
    }
}
#endif

/*------------- 私有函数：发送溯源与逐帧结果收口 --------------*/

/**
 * @brief 当前是否处于可阻塞等待的上下文（任务上下文且非临界区）
 * @note 判据与 USART_CanBlockingAbort / SPI_CanBlockingAbort 一致。
 *       这里挡的**不是死锁**——等待用 DWT 计时，不依赖 tick，ISR 里等不会卡死；
 *       挡的是"在中断里空转"：Tx FIFO 满时等待循环必然跑满 timeout_ms，而 comm media
 *       的续发钩子正是在 CAN 中断里以 timeout_ms=1 调 CANTransmit。
 */
static uint8_t FDCAN_CanWait(void)
{
    return ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) && (__get_BASEPRI() == 0U)) ? 1U : 0U;
}

/**
 * @brief 采样"已入队但结果尚未收口"的帧数（marker 池泄漏指示）
 * @note 正常应 ≤ FDCAN_TX_MARKER_NUM，总线安静时归零；长期不归零说明 marker 槽没被回收，
 *       攒满 32 个后该实例就再也发不出帧（见 FDCAN_ReclaimMarkers）。
 */
static uint8_t FDCAN_OwnerBusyCount(uint8_t can_idx)
{
    uint8_t i, n = 0;

    for (i = 0; i < FDCAN_TX_MARKER_NUM; i++)
    {
        if (s_fdcan_tx_owner[can_idx][i] != NULL)
            n++;
    }
    return n;
}

/** 槽位号 → 对外/硬件用的 MessageMarker（低 5 位槽位 + 高 3 位代际） */
static uint32_t FDCAN_MarkerEncode(uint8_t can_idx, uint8_t slot)
{
    return (((uint32_t)s_fdcan_tx_gen[can_idx][slot] & FDCAN_TX_MARKER_GEN_MASK) << FDCAN_TX_MARKER_SLOT_BITS) | ((uint32_t)slot & FDCAN_TX_MARKER_SLOT_MASK);
}

/** 从 MessageMarker 取槽位号 */
static uint8_t FDCAN_MarkerSlot(uint32_t marker)
{
    return (uint8_t)(marker & FDCAN_TX_MARKER_SLOT_MASK);
}

/** 从 MessageMarker 取代际 */
static uint8_t FDCAN_MarkerGen(uint32_t marker)
{
    return (uint8_t)((marker >> FDCAN_TX_MARKER_SLOT_BITS) & FDCAN_TX_MARKER_GEN_MASK);
}

/**
 * @brief 原子摘取一个 marker 槽（"读 owner → 置 NULL → 推进代际"三步不可分）
 * @param can_idx    can_e 索引（已校验）
 * @param slot       槽位号（已校验 < FDCAN_TX_MARKER_NUM）
 * @param bump_gen   1 = 同时推进该槽代际（回收路径，见 FDCAN_ReclaimMarkers）；
 *                   0 = 只摘槽（Tx Event 正常收口，代际不动）
 * @param marker_out 出参：摘到槽时写回"按摘取**前**的代际编码"的 MessageMarker，
 *                   即与 CANTransmit 出参一致、上层用来比对的那个值；可为 NULL
 * @return 槽里原来的 owner；槽本就没人认领时返回 NULL（= 已被别的路径收口）
 *
 * @note 为什么必须原子：同一个 marker 的收尾会被多条路径同时观察到 —— Tx Event FIFO 中断
 *       （正常收口、以及 FIFO 满时的就地回收）与 bsp 任务上下文的 CANRecover / 发送超时回收。
 *       它们不在同一优先级，"读→清"之间被抢占就会让两条路径拿到同一个非空 owner 并各回调
 *       一次（头文件虽把 tx_complete_callback 定为幂等，但"同一帧只通知一次"是这条溯源
 *       机制的基本承诺，不该靠上层兜底）；更糟的是回收路径会推进代际，若在"推进代际"与
 *       "回调"之间被抢占，迟到的 Tx Event 会被判成代际不符而丢弃 —— 那一帧的发起者就永远
 *       等不到结果了。代价只有一次 4 条指令的临界区，且临界区里不做任何回调。
 */
static CANInstance *FDCAN_TakeMarker(uint8_t can_idx, uint8_t slot, uint8_t bump_gen, uint32_t *marker_out)
{
    CANInstance *inst;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    inst = s_fdcan_tx_owner[can_idx][slot];
    if (inst != NULL)
    {
        if (marker_out != NULL)
            *marker_out = FDCAN_MarkerEncode(can_idx, slot); /* 摘取前的代际 */
        s_fdcan_tx_owner[can_idx][slot] = NULL;
        if (bump_gen)
            s_fdcan_tx_gen[can_idx][slot] = (uint8_t)((s_fdcan_tx_gen[can_idx][slot] + 1u) & FDCAN_TX_MARKER_GEN_MASK);
    }
    if (primask == 0U)
        __enable_irq();

    return inst;
}

/**
 * @brief 分配一个空闲 marker 槽并登记所属实例
 * @param marker 出参：**编码后**的 MessageMarker（代际<<5 | 槽位），既写进硬件也回给调用方
 * @note 先登记再入队：消息入队后可能立即发送、事件随之中断触发，需保证此时槽已登记
 */
static int8_t FDCAN_AllocMarker(uint8_t can_idx, CANInstance *instance, uint32_t *marker)
{
    uint8_t i;
    uint32_t primask = __get_PRIMASK();
    int8_t ret = -1;
    uint64_t now = DWT_GetTimeUs(); /* 临界区外取时刻，进临界区后只做赋值 */

    /* "找到空槽 → 登记"必须原子：回收路径（Tx Event FIFO 满 / CANRecover，可能在 ISR 里）
     * 随时会把某个槽置 NULL，若在这两步之间插进来，本函数会把刚被别人认领的槽再分一次
     * ——两个实例共用一个 marker 槽，后到的事件结果就记到错误的发起者头上了。 */
    __disable_irq();
    for (i = 0; i < FDCAN_TX_MARKER_NUM; i++)
    {
        if (s_fdcan_tx_owner[can_idx][i] == NULL)
        {
            s_fdcan_tx_owner[can_idx][i] = instance;
            s_fdcan_tx_stamp[can_idx][i] = now; /* 供 FDCAN_ReclaimStale 判断在途是否超时 */
            *marker = FDCAN_MarkerEncode(can_idx, i);
            ret = 0;
            break;
        }
    }
    if (primask == 0U)
        __enable_irq();

    return ret;
}

/** 释放一个 marker 槽（入队失败时用；不带代际变更——该帧从未进硬件，不会有事件回来） */
static void FDCAN_FreeMarker(uint8_t can_idx, uint32_t marker)
{
    s_fdcan_tx_owner[can_idx][FDCAN_MarkerSlot(marker)] = NULL;
}

/**
 * @brief 逐帧结果收口：查溯源表 → 清槽 → 回调所属实例（成功与失败共用一条路径）
 * @param can_idx can_e 索引
 * @param marker  编码后的 MessageMarker（代际<<5 | 槽位 0~31），来自 Tx Event
 * @param result  BSP_OK=帧已真正发出；BSP_HW_ERR=被取消 / 溯源丢失
 * @note **先清槽再回调**：回调内可能立即再次发送并复用同一槽。
 *       槽为空（该帧已由另一条路径收口，或溯源信息已丢）时只计数、不回调。
 * @note **代际不符的事件丢弃**：槽位被回收（CANRecover / 事件丢失）后会被新帧复用，
 *       而旧帧的事件可能仍在 FIFO 里。若它的代际与该槽当前代际不符，说明这是上一轮
 *       的迟到事件，其结果不能记到当前占用者头上（也不能清掉它正在等结果的槽）。
 * @note 代际校验与摘槽在**同一个临界区**里做（不像 bxCAN 那样能单靠"先清后回调"）：
 *       这里多了一层"代际必须仍匹配"的前置判断，若判断与摘槽之间被 CANRecover 抢占
 *       （它推进代际、把槽换给下一帧），本函数就会把**新占用者**当成这条迟到事件的主人。
 */
static void FDCAN_TxResultHandler(uint8_t can_idx, uint32_t marker, BSP_Status_e result)
{
    CANInstance *inst;
    uint8_t slot;
    uint8_t stale;
    uint32_t primask;

    if (can_idx >= CAN_NUM_MAX)
        return;

    slot = FDCAN_MarkerSlot(marker);
    if (slot >= FDCAN_TX_MARKER_NUM)
        return;

    primask = __get_PRIMASK();
    __disable_irq();
    stale = (FDCAN_MarkerGen(marker) != (s_fdcan_tx_gen[can_idx][slot] & FDCAN_TX_MARKER_GEN_MASK)) ? 1U : 0U;
    inst = stale ? NULL : s_fdcan_tx_owner[can_idx][slot];
    if (!stale)
        s_fdcan_tx_owner[can_idx][slot] = NULL; /* 先清槽再回调：回调内可立即复用本槽 */
    if (primask == 0U)
        __enable_irq();

    if (stale)
    {
        s_fdcan_status[can_idx].tx_result_stale++;
        return;
    }

    if (result == BSP_OK)
        s_fdcan_status[can_idx].tx_ok++;

    s_fdcan_status[can_idx].tx_owner_busy = FDCAN_OwnerBusyCount(can_idx);
    if (inst != NULL && inst->tx_complete_callback != NULL)
        inst->tx_complete_callback(inst, marker, result);
}

/**
 * @brief 回收全部 marker 槽并把结果通知给发起者（BSP_HW_ERR）
 * @param can_idx can_e 索引
 * @param reclaim 1=原因是溯源信息已丢失（Tx Event FIFO 满/丢），0=主动取消（CANRecover）
 * @retval 回收的槽数
 *
 * @note **为什么必须显式回收**：marker 槽只有弹出一个 Tx Event 才会被释放，而
 *       ① Tx Event FIFO 满时新事件直接丢弃（TEFL），丢失的事件永远补不回来；
 *       ② 被成功取消的帧**不产生 Tx Event**（M_CAN 只在"已发出"或"取消请求迟到"时写事件）。
 *       两种情况都会让槽位永久占用，攒满 32 个该实例就再也发不出帧（"All 32 TX markers
 *       in flight"），且没有任何回调会来告诉上层。这里把它们统一放掉。
 * @note **代价**：无法按 marker 区分"哪些帧真的丢了"，一律按失败上报，故最多有 32 帧会被
 *       上层重发（接收端若按序号去重可自动消掉重复）。这个取舍是刻意的：marker 池泄漏是
 *       **永久性**死锁，而多收几帧只是短暂冗余。
 * @note 回收时一并推进该槽的**代际**（见 FDCAN_TX_MARKER_SLOT_BITS）：被回收的帧可能
 *       仍会写出 Tx Event（取消请求迟到 = 帧其实发出去了），代际一变，那条迟到事件就会被
 *       FDCAN_TxResultHandler 识别为陈旧结果丢弃，不会算到下一个占用者头上。
 */
static uint8_t FDCAN_ReclaimMarkers(uint8_t can_idx, uint8_t reclaim)
{
    uint8_t i, n = 0;

    if (can_idx >= CAN_NUM_MAX)
        return 0;

    for (i = 0; i < FDCAN_TX_MARKER_NUM; i++)
    {
        uint32_t marker = 0;
        /* 原子摘取（同时推进代际）：本函数既会被 Tx Event FIFO 中断调用，也会被任务上下文的
         * CANRecover / 发送超时回收调用，非原子就会与中断抢同一个槽（见 FDCAN_TakeMarker） */
        CANInstance *owner = FDCAN_TakeMarker(can_idx, i, 1, &marker);

        if (owner == NULL)
            continue; /* 已被另一条路径收口 */

        n++;
        if (reclaim)
            s_fdcan_status[can_idx].marker_reclaim++;
        else
            s_fdcan_status[can_idx].tx_abort++;
        if (owner->tx_complete_callback != NULL)
            owner->tx_complete_callback(owner, marker, BSP_HW_ERR);
    }
    s_fdcan_status[can_idx].tx_owner_busy = FDCAN_OwnerBusyCount(can_idx);
    return n;
}

/** 单个置位 bit 的序号（0~31）；无置位返回 0xFF
 *  @note HAL_FDCAN_GetLatestTxFifoQRequestBuffer 返回的是单 bit 掩码（1<<缓冲区号），
 *        这里只用来把掩码换算成元素号，不用编译器内建（工程按 ISO C 编译）。 */
static uint8_t FDCAN_SingleBitIndex(uint32_t mask)
{
    uint8_t i;

    for (i = 0; i < 32U; i++)
    {
        if ((mask & (1U << i)) != 0U)
            return i;
    }
    return 0xFFU;
}

/**
 * @brief 只取消/回收属于指定实例的在途帧（发送超时分支用）
 * @param can_idx  can_e 索引
 * @param instance 超时的那个 CANInstance
 *
 * @note 为什么不能 `AbortTxRequest(0xFFFFFFFF)`：Tx FIFO 同一条总线上是所有实例共享的，
 *       整掩码会把同总线其他实例（如 CAN_2 上的底盘 comm）正在发的帧一起取消，并让它们的
 *       发起者收到失败回调。超时是**实例级**事实，动作必须只落在该实例自己的帧上；
 *       总线级的"全部取消 + 必要时重启外设"是 CANRecover 的职责（它要求 bus-off 或
 *       FIFO 满且 TEC≥128 才动手）。
 * @note 取消与回收在同一个关中断段里完成：先按槽里记录的元素号过滤 TXBRP（只取消仍 pending
 *       的元素，避免误伤已被复用的元素），再原子摘槽并推进代际；回调在开中断后逐个发，
 *       迟到的 Tx Event 会因代际不符被 FDCAN_TxResultHandler 丢弃。
 * @note 只有开启 Tx Event（有 marker）才能按实例归因；没开时本函数不取消任何东西，
 *       返回等待上层通过 CANRecover 做总线级恢复。
 */
static void FDCAN_AbortInstanceTx(uint8_t can_idx, CANInstance *instance, FDCAN_HandleTypeDef *hfdcan)
{
    uint32_t markers[FDCAN_TX_MARKER_NUM];
    uint32_t abort_mask = 0;
    uint8_t n = 0;
    uint8_t i;
    uint32_t primask = __get_PRIMASK();
    uint32_t pending;

    if (can_idx >= CAN_NUM_MAX || instance == NULL || hfdcan == NULL)
        return;

    __disable_irq();
    pending = hfdcan->Instance->TXBRP; /* 当前仍 pending 的元素位图（只在关中断段里采样） */
    for (i = 0; i < FDCAN_TX_MARKER_NUM; i++)
    {
        uint8_t elem;

        if (s_fdcan_tx_owner[can_idx][i] != instance)
            continue;

        markers[n++] = FDCAN_MarkerEncode(can_idx, i);
        s_fdcan_status[can_idx].tx_abort++;
        elem = s_fdcan_tx_elem[can_idx][i];
        if (elem < FDCAN_TX_MARKER_NUM && (pending & (1U << elem)) != 0U)
            abort_mask |= (1U << elem);

        s_fdcan_tx_owner[can_idx][i] = NULL;
        s_fdcan_tx_gen[can_idx][i] = (uint8_t)((s_fdcan_tx_gen[can_idx][i] + 1u) & FDCAN_TX_MARKER_GEN_MASK);
    }
    if (abort_mask != 0U)
        (void)HAL_FDCAN_AbortTxRequest(hfdcan, abort_mask);
    if (primask == 0U)
        __enable_irq();

    for (i = 0; i < n; i++)
    {
        if (instance->tx_complete_callback != NULL)
            instance->tx_complete_callback(instance, markers[i], BSP_HW_ERR);
    }
    if (n > 0U)
        s_fdcan_status[can_idx].tx_owner_busy = FDCAN_OwnerBusyCount(can_idx);
}

/**
 * @brief 原子地摘取一个"在途已超时"的 marker 槽（代际 +1）
 * @param now         当前 DWT 时刻（us）
 * @param max_age_us  槽被占用超过该时长视为泄漏
 * @return 摘到的 owner；槽为空或不超时返回 NULL
 * @note 判"超时"与摘槽必须在同一个临界区里做：否则"读到旧时间戳"与"摘槽"之间槽可能已被
 *       别的路径收口并被新帧复用，摘到的就是新帧的槽（会误报一帧失败）。
 */
static CANInstance *FDCAN_TakeStaleMarker(uint8_t can_idx, uint8_t slot, uint64_t now, uint64_t max_age_us, uint32_t *marker_out)
{
    CANInstance *inst;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    inst = s_fdcan_tx_owner[can_idx][slot];
    if (inst != NULL && (now - s_fdcan_tx_stamp[can_idx][slot]) >= max_age_us)
    {
        if (marker_out != NULL)
            *marker_out = FDCAN_MarkerEncode(can_idx, slot);
        s_fdcan_tx_owner[can_idx][slot] = NULL;
        s_fdcan_tx_gen[can_idx][slot] = (uint8_t)((s_fdcan_tx_gen[can_idx][slot] + 1u) & FDCAN_TX_MARKER_GEN_MASK);
    }
    else
    {
        inst = NULL;
    }
    if (primask == 0U)
        __enable_irq();

    return inst;
}

/**
 * @brief 回收"入队太久仍未收到 Tx Event"的 marker 槽并逐帧通知发起者（BSP_HW_ERR）
 * @param can_idx     can_e 索引
 * @param max_age_us  超时阈值（us），见 FDCAN_TX_MARKER_TIMEOUT_US
 * @return 回收的槽数
 *
 * @note 这是 marker 池满时的**兜底**：正常路径的槽由 Tx Event 回收（FDCAN_TxResultHandler），
 *       Tx Event 丢失由 FULL/LOST 分支整体回收（FDCAN_ReclaimMarkers）。但若槽因竞态/异常被
 *       占住而没有事件回来，池就会永久少一个，攒满 32 个后所有发送 BSP_BUSY。这里把"占用超过
 *       阈值"的槽当作溯源丢失放掉；迟到的 Tx Event 会因代际已推进被 FDCAN_TxResultHandler
 *       丢弃，不会算到新占用者头上。最大代价是误报几帧失败（上层重发），换掉永久死锁。
 * @note 只在 CANTransmit 分配失败时调用，正常运行不增加热路径开销。
 */
static uint8_t FDCAN_ReclaimStale(uint8_t can_idx, uint64_t max_age_us)
{
    uint8_t i, n = 0;
    uint64_t now;

    if (can_idx >= CAN_NUM_MAX)
        return 0;

    now = DWT_GetTimeUs();
    for (i = 0; i < FDCAN_TX_MARKER_NUM; i++)
    {
        uint32_t marker = 0;
        CANInstance *owner = FDCAN_TakeStaleMarker(can_idx, i, now, max_age_us, &marker);

        if (owner == NULL)
            continue;

        n++;
        s_fdcan_status[can_idx].marker_reclaim++;
        if (owner->tx_complete_callback != NULL)
            owner->tx_complete_callback(owner, marker, BSP_HW_ERR);
    }
    if (n > 0U)
        s_fdcan_status[can_idx].tx_owner_busy = FDCAN_OwnerBusyCount(can_idx);
    return n;
}

/**
 * @brief 向该 CAN 上所有注册了 err_callback 的实例广播一个错误原因
 * @note 错误是**外设级**的（同一 handle 上可以有多个实例共享同一条总线），无法归给某一个
 *       实例，故广播给该 handle 上的所有注册者。handler 契约要求幂等，重复收到同一原因无害；
 *       没配 err_callback 的实例直接跳过（本仓库的 drv 层都已接上，见各 drv_* 的 ErrHook）。
 */
static void FDCAN_NotifyError(const FDCAN_HandleTypeDef *hfdcan, CAN_ErrReason_e reason)
{
    uint8_t i;

    for (i = 0; i < s_can_idx; i++)
    {
        CANInstance *inst = s_can_instance[i];

        if (inst->map.handle == hfdcan && inst->err_callback != NULL)
            inst->err_callback(inst, reason);
    }
}

/*------------- 外部接口实现 --------------*/

/**
 * @brief 注册CAN实例（仅调用一次，修改 static 管理数组）
 * @note 仅注册，不配置硬件参数（由 CANConfig 负责）
 */
BSP_Status_e CANRegister(CANInstance *instance)
{

    BSP_RETURN_IF_TRUE_LOG(instance == NULL, BSP_PARAM_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Instance is NULL!"));
    // 超实例数 / 重复注册都是**调用方用法错误**（不是硬件问题），与 USARTRegister/USBRegister 保持一致
    BSP_RETURN_IF_TRUE_LOG(s_can_idx >= CAN_INSTANCE_NUM, BSP_PARAM_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Exceeded max instance count!"));

    // 防重复注册检查
    for (uint8_t i = 0; i < s_can_idx; i++)
    {
        if (s_can_instance[i] == instance)
        {
            BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Instance already registered!");
            return BSP_PARAM_ERR;
        }
    }

    s_can_instance[s_can_idx++] = instance;

    BSPLOG(&g_can_log, LOG_LEVEL_INFO, "CAN Instance registered, idx=%d", s_can_idx - 1);
    return BSP_OK;
}

/**
 * @brief 启动一个 FDCAN 外设：硬过滤全通 + 启动 + 使能接收/发送/错误中断
 * @param instance CAN 实例（can_e / map 已由 CANConfig 填充）
 * @retval BSP_OK        已启动（s_fdcan_started 置 1）
 * @retval BSP_PARAM_ERR CubeMX 配置不满足统一发送/接收接口（TxFifo / TxFifoQueueMode / RxFifo0）
 * @retval BSP_HW_ERR    HAL 的 Stop / 过滤 / 中断线 / Start / 通知激活失败
 * @note 首次配置（CANConfig）与 CANRecover 的"外设没在跑"重试共用这一份序列。
 *       进入本函数即把 s_fdcan_started 清 0，成功才在末尾置 1，任一步失败保持 0：
 *       这样"曾经启动过、中途失败停在 READY"不会再被误判成已启动。旧实现里 CANRecover
 *       的 Stop/Start 失败后标志仍为 1，而再没有别的入口会重配外设，该 CAN 就永久不可用。
 * @note 上次中途失败可能停在 BUSY（Start 成功、后续步骤失败）：先 Stop 回 READY 归一，
 *       否则 ConfigGlobalFilter/Start 等 READY 门控的 HAL 调用会再次失败，重试永远不成功。
 */
static BSP_Status_e FDCAN_StartPeripheral(CANInstance *instance)
{
    FDCAN_HandleTypeDef *hfdcan = instance->map.handle;
    FDCAN_InitTypeDef *init = &hfdcan->Init;
    uint32_t active_it = 0;
    uint32_t line0_ints = 0;

    s_fdcan_started[instance->can_e] = 0;

    /* HAL 的 Stop/Start 超时会把手柄置 ERROR，而之后的 Config* 都要求 READY；
     * 只有重新 HAL_FDCAN_Init 能把它收回 READY（State==RESET 才会重跑 MspInit，
     * 这里只是按原 hfdcan->Init 重配寄存器，不重复开时钟/引脚）。 */
    if (hfdcan->State == HAL_FDCAN_STATE_ERROR)
    {
        BSP_RETURN_IF_TRUE_LOG(HAL_FDCAN_Init(hfdcan) != HAL_OK, BSP_HW_ERR,
                               BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "HAL_FDCAN_Init failed on retry (can_e=%d)!", instance->can_e));
    }

    if (hfdcan->State == HAL_FDCAN_STATE_BUSY)
    {
        BSP_RETURN_IF_TRUE_LOG(HAL_FDCAN_Stop(hfdcan) != HAL_OK, BSP_HW_ERR,
                               BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "FDCAN Stop failed, can't retry init (can_e=%d)!", instance->can_e));
    }

    // 发送统一接口走 Tx FIFO（AddMessageToTxFifoQ + GetTxFifoFreeLevel），需 CubeMX 配置
    BSP_RETURN_IF_TRUE_LOG(init->TxFifoQueueElmtsNbr == 0, BSP_PARAM_ERR,
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "TxFifoQueueElmtsNbr=0! 统一接口发送走 Tx FIFO，请用 CubeMX 配置（TxFifoQueueElmtsNbr>0）"));
    BSP_RETURN_IF_TRUE_LOG(init->TxFifoQueueMode != FDCAN_TX_FIFO_OPERATION, BSP_PARAM_ERR,
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "TxFifoQueueMode 需为 FDCAN_TX_FIFO_OPERATION（只要 Tx FIFO，不要 Tx Queue）!"));

    // 硬过滤全通：全部走 FDCAN_ACCEPT_IN_RX_FIFO0（接收只保留 Rx FIFO 路径）
    BSP_RETURN_IF_TRUE_LOG(init->RxFifo0ElmtsNbr == 0, BSP_PARAM_ERR,
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "RxFifo0ElmtsNbr=0! 接收走 Rx FIFO0，请用 CubeMX 配置（RxFifo0ElmtsNbr>0）"));
    BSP_RETURN_IF_TRUE_LOG(
        HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK,
        BSP_HW_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "HAL_FDCAN_ConfigGlobalFilter failed!"));

    // 显式配置中断线：接收/发送事件/错误状态中断源全部映射到 IT0（对应 FDCANx_IT0_IRQn）
    // 注意：HAL_FDCAN_ConfigInterruptLines 是覆盖式调用，需将同一中断线的所有中断源合并
    line0_ints |= FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
    // RxFIFO0 满 / 丢报文事件（HAL_FDCAN_RxFifo0Callback 内按 RxFifo0ITs 位统计）
    line0_ints |= FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
    // 错误状态中断：Bus-off / Error Passive / Error Warning（HAL_FDCAN_ErrorStatusCallback 上报 + 恢复）
    line0_ints |= FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE;
    // Message RAM 访问失败（IR.IRA，IRQHandler 只置 ErrorCode 无回调，在 Rx/错误回调里采样统计）
    line0_ints |= FDCAN_IT_RAM_ACCESS_FAILURE;
    // 发送完成溯源：Tx Event FIFO + MessageMarker（需 CubeMX 配置 TxEventsNbr>0；FULL/LOST 用于检测溯源丢失）
    if (init->TxEventsNbr > 0)
        line0_ints |= FDCAN_IT_TX_EVT_FIFO_NEW_DATA | FDCAN_IT_TX_EVT_FIFO_FULL | FDCAN_IT_TX_EVT_FIFO_ELT_LOST;
    BSP_RETURN_IF_TRUE_LOG(HAL_FDCAN_ConfigInterruptLines(hfdcan, line0_ints, FDCAN_INTERRUPT_LINE0) != HAL_OK, BSP_HW_ERR,
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "HAL_FDCAN_ConfigInterruptLines failed!"));

    // Rx FIFO0 新报文 + 满/丢失事件（满/丢失用于状态统计）
    active_it |= FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
    // 错误状态中断：Bus-off / Error Passive / Error Warning（HAL_FDCAN_ErrorStatusCallback 上报 + 恢复）
    active_it |= FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE;
    // Message RAM 访问失败（IR.IRA，IRQHandler 只置 ErrorCode 无回调，在 Rx/错误回调里采样统计）
    active_it |= FDCAN_IT_RAM_ACCESS_FAILURE;
    // 发送完成溯源：Tx Event FIFO + MessageMarker（需 CubeMX 配置 TxEventsNbr>0；FULL/LOST 用于检测溯源丢失）
    if (init->TxEventsNbr > 0)
        active_it |= FDCAN_IT_TX_EVT_FIFO_NEW_DATA | FDCAN_IT_TX_EVT_FIFO_FULL | FDCAN_IT_TX_EVT_FIFO_ELT_LOST;

    BSP_RETURN_IF_TRUE_LOG(HAL_FDCAN_Start(hfdcan) != HAL_OK, BSP_HW_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "HAL_FDCAN_Start failed!"));
    BSP_RETURN_IF_TRUE_LOG(HAL_FDCAN_ActivateNotification(hfdcan, active_it, 0) != HAL_OK, BSP_HW_ERR,
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "HAL_FDCAN_ActivateNotification failed!"));

    // 全部初始化步骤成功后才置位：任一步失败返回，标志保持 0，下次可完整重试
    s_fdcan_started[instance->can_e] = 1;
    return BSP_OK;
}

/**
 * @brief 配置CAN实例（填充硬件映射 + 工作模式 + 父指针 + 回调，可重复调用）
 * @note 要求先调用 CANRegister 注册实例。
 *       FDCAN 发送/接收机制跟随 CubeMX 配置：首次配置读 hfdcan->Init 自动使能对应中断，
 *       无需在软件里硬编码 FIFO/Buffer 数量。
 * @note **配置项一律覆盖写入，包括两个回调**：`config->tx_complete_callback`/`err_callback`
 *       传 NULL 的含义是"清空"，不是"保持原样"。所以**同一个实例别配两遍**：第二次若不带
 *       回调，第一次注册的就被静默清掉，异步分包会卡在"永远等不到发送完成"。
 *       多个实例共享同一 handle（见 CANRegister 的说明）则互不影响 —— 两个回调都按实例
 *       存放：发送完成回调只发给**发起那帧的实例**（FDCAN_TxResultHandler 按 marker 查到
 *       谁发的那帧），错误回调才按 handle **广播**给该总线上的每个实例（FDCAN_NotifyError
 *       逐个调各自那份，某个实例没挂就跳过它）。与 bsp_bxcan.c 的 CANConfig 同一条约定。
 */
BSP_Status_e CANConfig(CANInstance *instance, const CAN_Config_s *config)
{
    FDCAN_HandleTypeDef *hfdcan;

    BSP_RETURN_IF_TRUE_LOG(instance == NULL, BSP_PARAM_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Instance is NULL!"));
    BSP_RETURN_IF_TRUE_LOG(config == NULL, BSP_PARAM_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Config is NULL!"));
    BSP_RETURN_IF_TRUE_LOG(config->can_e >= CAN_NUM_MAX, BSP_PARAM_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "can_e out of range!"));

    // 填充枚举和硬件句柄
    instance->can_e = config->can_e;
    instance->map = can_map[instance->can_e];
    hfdcan = instance->map.handle;
    BSP_RETURN_IF_TRUE_LOG(hfdcan == NULL, BSP_HW_ERR, BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "FDCAN handle is NULL, check bsp_map mapping!"));

    // 一个 handle 允许多个实例共享（如不同 ID 分组各占一个实例），无需防重
    BSP_RETURN_IF_TRUE_LOG(config->filter_num > 0 && config->filters == NULL, BSP_PARAM_ERR,
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "filters is NULL but filter_num=%d!", config->filter_num));

    instance->mode = config->mode;
    instance->parent = config->parent;
    instance->filters = config->filters; // 软件过滤器数组（Config 时写入，指向 config 中的数组）
    instance->filter_num = config->filter_num;
    instance->tx_complete_callback = config->tx_complete_callback;
    instance->err_callback = config->err_callback;

#if defined(BSP_CAN_LIST_LUT_USED)
    // 标准 ID + LIST 模式 filter 直接登记查表槽位（增量注册/改 ID 天然支持；同 ID 后写覆盖前写）
    FDCAN_ListLutRegister(instance);
#endif

    // 模式与 CubeMX FrameFormat 兼容性检查：
    //  - 非 CLASSIC 实例需控制器启用 FD（CubeMX FrameFormat != CLASSIC，硬件 FDOE=1），否则 FD 帧发送失败
    //  - FD_BRS 实例还需控制器启用 BRS（CubeMX FrameFormat == FD_BRS，硬件 BRSE=1），否则数据段时序/8 Mbps 不生效
    if (instance->mode != CAN_FRAME_FORMAT_CLASSIC)
    {
        BSP_RETURN_IF_TRUE_LOG(
            hfdcan->Init.FrameFormat == FDCAN_FRAME_CLASSIC, BSP_PARAM_ERR,
            BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "实例模式为 FD(mode=%d) 但 hfdcan FrameFormat=CLASSIC（CubeMX 配置），控制器未启用 FD!", instance->mode));
        BSP_RETURN_IF_TRUE_LOG(instance->mode == CAN_FRAME_FORMAT_FD_BRS && hfdcan->Init.FrameFormat != FDCAN_FRAME_FD_BRS, BSP_PARAM_ERR,
                               BSPLOG(&g_can_log, LOG_LEVEL_ERROR,
                                      "实例模式为 FD_BRS 但 hfdcan FrameFormat != FD_BRS（CubeMX 配置），控制器未启用 BRS，8 Mbps "
                                      "数据段时序不会生效!"));
    }

    // 首次配置：硬过滤全通 + 启动外设 + 使能接收/发送/错误中断（全部成功后才置位 s_fdcan_started）
    // 用独立标志而非 HAL State 判断：任一步失败返回后，重试 CANConfig 会重走完整初始化
    if (!s_fdcan_started[instance->can_e])
    {
        BSP_Status_e start_ret = FDCAN_StartPeripheral(instance);
        if (start_ret != BSP_OK)
            return start_ret;
    }

    return BSP_OK;
}

/**
 * @brief CANTransmit 失败路径统一计数后返回状态码
 * @param instance CAN实例（可为 NULL：仅返回状态码）
 * @param status   要返回的状态码（BSP_BUSY / BSP_TIMEOUT / BSP_PARAM_ERR / BSP_HW_ERR）
 * @note 作为 BSP_RETURN_IF_TRUE_LOG 的 ret 参数注入（宏只在条件成立时求值，
 *       故 NULL 的 instance 不会走到解引用），使所有失败返回点都统计进
 *       s_fdcan_status[].tx_fail 并分因计数，日志行为不变。
 */
static BSP_Status_e CAN_FdcanTxFail(const CANInstance *instance, BSP_Status_e status)
{
    if (instance != NULL && instance->can_e < CAN_NUM_MAX)
    {
        s_fdcan_status[instance->can_e].tx_fail++;
        if (status == BSP_BUSY)
            s_fdcan_status[instance->can_e].tx_busy++;
        else if (status == BSP_TIMEOUT)
            s_fdcan_status[instance->can_e].tx_timeout++;
    }
    return status;
}

/**
 * @brief 发送一帧CAN数据
 * @param instance      CAN实例
 * @param pack          数据包（id / frame_type / len / data）
 * @param timeout_ms    发送资源等待超时（ms）：Tx FIFO 满时最多等待其空闲；传 0 表示不等待，满即失败。
 *                      中断上下文内恒按 0 处理（见 FDCAN_CanWait 判据）
 * @param tx_mailbox    出参：本次发送使用的发送标记（FDCAN=编码后的 MessageMarker，**不透明标记**，
 *                      只应与 tx_complete_callback 回传的值比对；对应 BxCAN 邮箱索引 0~2）；可为 NULL
 * @param tx_free_level 出参：发送后剩余可发送元素数（Tx FIFO 空闲数）；可为 NULL
 * @retval BSP_OK        已加入 Tx FIFO（**不代表已发出**，逐帧结果看 tx_complete_callback）
 * @retval BSP_PARAM_ERR / BSP_BUSY / BSP_TIMEOUT / BSP_HW_ERR 见 bsp_can.h
 */
BSP_Status_e CANTransmit(CANInstance *instance, const CAN_Pack_s *pack, uint32_t timeout_ms, uint32_t *tx_mailbox, uint8_t *tx_free_level)
{
    FDCAN_HandleTypeDef *hfdcan;
    FDCAN_TxHeaderTypeDef tx_header = {0};
    uint32_t marker = 0;
    uint8_t can_idx;
    uint8_t use_tx_event;
    int32_t dlc;

    BSP_RETURN_IF_TRUE_LOG(instance == NULL, CAN_FdcanTxFail(instance, BSP_PARAM_ERR), BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Instance is NULL!"));
    hfdcan = instance->map.handle;
    // handle 为 NULL = 该实例从未成功 CANConfig（映射由 CANConfig 填充），属调用方用错而非参数问题
    BSP_RETURN_IF_TRUE_LOG(hfdcan == NULL, CAN_FdcanTxFail(instance, BSP_HW_ERR),
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "FDCAN handle is NULL (CANConfig not called or failed)!"));
    BSP_RETURN_IF_TRUE_LOG(pack == NULL, CAN_FdcanTxFail(instance, BSP_PARAM_ERR), BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Pack is NULL!"));

    // 长度校验：经典 CAN 单帧最大 8 字节，FD 最大 64 字节
    BSP_RETURN_IF_TRUE_LOG(pack->len > 64, CAN_FdcanTxFail(instance, BSP_PARAM_ERR),
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Length %d exceeds FD max (64)!", pack->len));
    BSP_RETURN_IF_TRUE_LOG(instance->mode == CAN_FRAME_FORMAT_CLASSIC && pack->len > 8, CAN_FdcanTxFail(instance, BSP_PARAM_ERR),
                           BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Classic mode but len=%d exceeds 8!", pack->len));

    // TxElmtSize 越界硬拒绝：len 超过外设 Tx 元素尺寸时，HAL_FDCAN_AddMessageToTxFifoQ 内部
    // FDCAN_CopyMessageToRAM 会按 len 越界写 Message RAM（内存破坏），必须硬拒绝而非仅警告
    {
        uint8_t elmt_bytes = FDCAN_ElmtSizeToBytes(hfdcan->Init.TxElmtSize);
        BSP_RETURN_IF_TRUE_LOG(pack->len > elmt_bytes, CAN_FdcanTxFail(instance, BSP_PARAM_ERR),
                               BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "len=%d exceeds FDCAN TxElmtSize=%d bytes!", pack->len, elmt_bytes));
    }

    // 帧类型与工作模式兼容性检查（FD 帧格式无 RTR 位：非经典模式拒绝远程帧）
    if (FDCAN_CheckFrameTypeCompatible(instance->mode, pack->frame_type) != 0)
        return CAN_FdcanTxFail(instance, BSP_PARAM_ERR);

    // 由帧类型填充发送头（ID 类型 / 帧类型 / ID）
    switch (pack->frame_type)
    {
    case CAN_STANDARD_DATA_FRAME:
        tx_header.IdType = FDCAN_STANDARD_ID;
        tx_header.TxFrameType = FDCAN_DATA_FRAME;
        tx_header.Identifier = pack->id;
        break;
    case CAN_EXTENDED_DATA_FRAME:
        tx_header.IdType = FDCAN_EXTENDED_ID;
        tx_header.TxFrameType = FDCAN_DATA_FRAME;
        tx_header.Identifier = pack->id;
        break;
    case CAN_STANDARD_REMOTE_FRAME:
        tx_header.IdType = FDCAN_STANDARD_ID;
        tx_header.TxFrameType = FDCAN_REMOTE_FRAME;
        tx_header.Identifier = pack->id;
        break;
    case CAN_EXTENDED_REMOTE_FRAME:
        tx_header.IdType = FDCAN_EXTENDED_ID;
        tx_header.TxFrameType = FDCAN_REMOTE_FRAME;
        tx_header.Identifier = pack->id;
        break;
    default:
        BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Invalid frame_type=%d!", pack->frame_type);
        return CAN_FdcanTxFail(instance, BSP_PARAM_ERR);
    }

    /* ID 范围校验（按声明的帧类型）：HAL 只在 USE_FULL_ASSERT 下才查 ID（本工程各板都没开
     * USE_FULL_ASSERT，见 stm32h7xx_hal_conf.h），而硬件写 T0 时对 SID 只取 11 位
     * （FDCAN_TIR_SID_MASK）—— 超范围的标准帧 ID 被**静默截断**，发出去的是另一个 ID 的帧。
     * 现场表现最坑：发送路径一路成功（`tx_ok` 照涨、没有错误位），接收端却因过滤器不匹配
     * 一帧都收不到。宁可在这里硬拒成参数错。 */
    if (tx_header.IdType == FDCAN_STANDARD_ID)
    {
        BSP_RETURN_IF_TRUE_LOG(pack->id > 0x7FFu, CAN_FdcanTxFail(instance, BSP_PARAM_ERR),
                               BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Standard frame id=0x%lX exceeds 0x7FF!", (unsigned long)pack->id));
    }
    else
    {
        BSP_RETURN_IF_TRUE_LOG(pack->id > 0x1FFFFFFFu, CAN_FdcanTxFail(instance, BSP_PARAM_ERR),
                               BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Extended frame id=0x%lX exceeds 0x1FFFFFFF!", (unsigned long)pack->id));
    }

    // 帧格式/BRS 由实例工作模式决定
    if (instance->mode == CAN_FRAME_FORMAT_FD_BRS)
    {
        tx_header.FDFormat = FDCAN_FRAME_FD_BRS;
        tx_header.BitRateSwitch = FDCAN_BRS_ON;
    }
    else if (instance->mode == CAN_FRAME_FORMAT_FD)
    {
        tx_header.FDFormat = FDCAN_FRAME_FD_NO_BRS;
        tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    }
    else
    {
        tx_header.FDFormat = FDCAN_FRAME_CLASSIC;
        tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    }
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    // len>64 兜底（正常流程入口已校验，此处防御非法 DLC 写入）
    dlc = FDCAN_BytesToDlc(pack->len);
    if (dlc < 0)
    {
        BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Length %d exceeds FD max (64)!", pack->len);
        return CAN_FdcanTxFail(instance, BSP_PARAM_ERR);
    }
    tx_header.DataLength = (uint32_t)dlc;

    can_idx = instance->can_e;
    use_tx_event = (hfdcan->Init.TxEventsNbr > 0) ? 1 : 0; // Tx Event FIFO 使能才可溯源
    tx_header.TxEventFifoControl = use_tx_event ? FDCAN_STORE_TX_EVENTS : FDCAN_NO_TX_EVENTS;

    // 中断上下文里不允许等待：钳成"只试一次"。这不是防死锁（等待用 DWT 计时），
    // 而是防在 ISR 里空转——总线上其他实例的续发钩子就是在 CAN 中断里调本函数的。
    if (!FDCAN_CanWait())
    {
        if (timeout_ms != 0)
            s_fdcan_status[can_idx].tx_isr_clamp++;
        timeout_ms = 0;
    }

    // Tx FIFO 空闲等待 + 入队：**判空与入队必须原子**。
    // HAL_FDCAN_AddMessageToTxFifoQ 内部是"读 TXFQS.PutIndex → 写 Message RAM → 写 TXBAR"，
    // 不是可重入函数。同一条总线上可能有多个发送上下文：本工程 CAN_2 上既有任务上下文发的
    // yaw 控制帧，也有底盘 comm 在 Tx Event 中断里续发的包（bsp_can.h 明确规定回调里不得再调
    // CANTransmit，但那属于调用方违规，bsp 必须自己兜住）。两边若在这三步之间互相插入，会读到
    // 同一个 PutIndex：后写者覆盖前者的元素，硬件只发一帧、只回一个 Tx Event，先写者的 marker
    // 永不回收。攒满 32 个槽后所有发送都是 BSP_BUSY（"All 32 TX markers in flight"）。
    // 故用关中断把"判空 → 分配 marker → 入队"包成原子段；等待循环不放进临界区
    // （最长 timeout_ms，不能长时间挡中断）。临界区只有几 us（拷贝一帧）。
    {
        uint64_t start_time = DWT_GetTimeUs();
        uint64_t timeout_us = (uint64_t)timeout_ms * 1000;
        uint8_t pool_retry = 0;
        uint32_t primask;
        HAL_StatusTypeDef hal_ret;

        for (;;)
        {
            /* 1) 等 Tx FIFO 有空间（允许中断；满则轮询到 timeout_ms） */
            if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
            {
                if (timeout_ms == 0)
                {
                    BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "TX FIFO full!");
                    return CAN_FdcanTxFail(instance, BSP_BUSY);
                }
                if ((DWT_GetTimeUs() - start_time) > timeout_us)
                {
                    // 超时说明 FIFO 被"发不出去"的帧长期占着（无 ACK 时硬件会一直在重传），
                    // 那些帧既不会完成也不会报错。这里**只取消本实例自己的在途帧**并通知各自的
                    // 发起者（含回收 marker 槽）：Tx FIFO 是整条总线共享的，整掩码取消会把同总线
                    // 其他实例正在发的帧一起打掉（如 CAN_2 上的底盘 comm），而超时只是实例级事实。
                    // 总线级恢复（全部取消 + 必要时重启外设）由 CANRecover 按 bus-off/TEC 判据做。
                    BSPLOG(&g_can_log, LOG_LEVEL_WARNING, "FDCAN Tx FIFO timeout (can_e=%d, id=0x%lX), abort own queued frames!", instance->can_e,
                           (unsigned long)pack->id);
                    if (use_tx_event)
                        FDCAN_AbortInstanceTx(can_idx, instance, hfdcan);
                    return CAN_FdcanTxFail(instance, BSP_TIMEOUT);
                }
                continue;
            }

            /* 2) 临界区：再判一次空间 → 分配 marker → 入队（同总线的其他上下文无法插入） */
            primask = __get_PRIMASK();
            __disable_irq();

            if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
            {
                if (primask == 0U)
                    __enable_irq();
                continue; /* 最后一个元素刚被同总线的另一个上下文抢走 */
            }

            if (use_tx_event && FDCAN_AllocMarker(can_idx, instance, &marker) != 0)
            {
                if (primask == 0U)
                    __enable_irq();

                /* marker 池满：先回收"入队太久仍未收到 Tx Event"的槽再重试一次。
                 * 正常一帧在总线上几百 us 内必完成，这个阈值远大于合法在途时间；
                 * 走到这里说明确实有槽泄漏（竞态 / 事件丢失），不回收就是永久 BSP_BUSY。 */
                if (!pool_retry)
                {
                    pool_retry = 1;
                    if (FDCAN_ReclaimStale(can_idx, FDCAN_TX_MARKER_TIMEOUT_US) > 0U)
                        continue;
                }
                BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "All %d TX markers in flight (Tx Event FIFO busy)!", FDCAN_TX_MARKER_NUM);
                return CAN_FdcanTxFail(instance, BSP_BUSY);
            }
            tx_header.MessageMarker = marker;

            hal_ret = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, pack->data);
            if (hal_ret != HAL_OK)
            {
                if (use_tx_event)
                    FDCAN_FreeMarker(can_idx, marker); /* 加入失败，释放 marker 槽（该帧没进硬件，不会有事件回来） */
            }
            else if (use_tx_event)
            {
                /* 记录本帧落在哪个 FIFO 元素上：超时分支只取消自己的帧时按元素号写 TXBCR。
                 * 关中断段内没有别的入队，LatestTxFifoQRequest 就是本次请求的那个元素。 */
                s_fdcan_tx_elem[can_idx][FDCAN_MarkerSlot(marker)] = FDCAN_SingleBitIndex(HAL_FDCAN_GetLatestTxFifoQRequestBuffer(hfdcan));
            }
            if (primask == 0U)
                __enable_irq();

            if (hal_ret == HAL_OK)
                break; /* 已入队 */

            // HAL 在这里有三种失败：① Tx FIFO 满（TXFQS.TFQF）；② Tx 缓冲/队列区没配（TXBC.TFQS=0）；
            // ③ 外设不在 BUSY（没 Start）。①是"资源满、可重试"，②③是配置/状态异常，语义不同。
            // 入队前刚在临界区里确认过空闲，失败多半是外设状态问题；再读一次空闲量来区分。
            if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
                return CAN_FdcanTxFail(instance, BSP_BUSY);
            BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "HAL_FDCAN_AddMessageToTxFifoQ failed!");
            return CAN_FdcanTxFail(instance, BSP_HW_ERR);
        }
    }

    // 出参：发送标记（BxCAN=邮箱索引 / FDCAN=编码后的 MessageMarker）+ 剩余可发送数（顺带更新状态快照）
    if (tx_mailbox != NULL)
        *tx_mailbox = marker;
    s_fdcan_status[can_idx].tx_free = (uint8_t)HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);
    s_fdcan_status[can_idx].tx_owner_busy = FDCAN_OwnerBusyCount(can_idx);
    if (tx_free_level != NULL)
        *tx_free_level = s_fdcan_status[can_idx].tx_free;

    return BSP_OK;
}

/**
 * @brief 有界等待 Tx FIFO 腾出空间（任务上下文，只给 CANRecover 用）
 * @param hfdcan FDCAN 句柄
 * @return 最后一次读到的空闲元素数（0 = 等到超时仍满，由调用方判失败）
 * @note 取消在途帧（TXBCR）是硬件异步执行的，写完立刻回读 TXFQS 可能还是旧值 → 这里
 *       按 CAN_RECOVER_DRAIN_US 轮询，把这个窗口等掉。等待用 DWT 计时（不依赖 tick，
 *       与 CANTransmit 的等待循环同一套）。
 */
static uint32_t FDCAN_WaitTxFree(FDCAN_HandleTypeDef *hfdcan)
{
    uint64_t start = DWT_GetTimeUs();
    uint32_t free_level = HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);

    while (free_level == 0U && (DWT_GetTimeUs() - start) < (uint64_t)CAN_RECOVER_DRAIN_US)
        free_level = HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);

    return free_level;
}

/**
 * @brief 读发送错误计数器（TEC），只给 CANRecover 的入口判据用
 * @return TxErrorCnt（0~255）。总线条件不满足时它随每次失败的发送增长、发送成功时回落，
 *         ≥128 即进入 error passive —— 也就是"发送侧真的推不动"的直接观测量。
 * @note 为什么不用 ProtocolStatus.ErrorPassive：后者是"TEC ≥128 **或** REC ≥128"，
 *       一个只是收帧受干扰（REC 高）而发送完全正常的总线也会被算进去，据此取消在途帧就是误伤。
 * @note 读失败时返回 0（当作"发送侧推得动"）：判据宁可不成立——本入口的动作是破坏性的，
 *       宁可少恢复一次，也不要因为一次读失败去取消一总线的在途帧。
 */
static uint32_t FDCAN_TxErrorCount(FDCAN_HandleTypeDef *hfdcan)
{
    FDCAN_ErrorCountersTypeDef err_cnt = {0};

    if (HAL_FDCAN_GetErrorCounters(hfdcan, &err_cnt) != HAL_OK)
        return 0;

    return err_cnt.TxErrorCnt;
}

/**
 * @brief CAN 发送资源自恢复（任务上下文；入口自证 + 五步顺序与理由见 bsp_can.h）
 * @note FDCAN 的 bus-off 恢复：ISR 里已清 CCCR.INIT 让硬件走恢复序列；这里做任务侧兜底 ——
 *       若外设仍停在 bus-off（外部总线条件不满足，如线没接回），停止并按原配置重启外设。
 *       重启时把中断线映射与已激活中断一并重做（幂等加固，理由见函数体里那一段：
 *       HAL_FDCAN_Stop **不会**清 IE/ILS/ILE，所以这不是"必须"，是防将来/防误改）。
 * @note **入口会先自证总线级判据（bus-off / 发送资源占满且 TEC≥128），不满足直接返回
 *       BSP_BUSY 且不碰任何在途帧** —— 判据的理由、为什么不放在调用点、为什么不用
 *       "marker 池占满"，全部写在函数体开头的注释块里，改判据前先读那一段。
 */
BSP_Status_e CANRecover(CANInstance *instance)
{
    FDCAN_HandleTypeDef *hfdcan;
    FDCAN_ProtocolStatusTypeDef protocol_status = {0};
    uint32_t tx_free;
    uint8_t can_idx;

    if (instance == NULL || instance->map.handle == NULL)
        return BSP_PARAM_ERR;
    can_idx = instance->can_e;
    hfdcan = instance->map.handle;
    if (can_idx >= CAN_NUM_MAX)
        return BSP_PARAM_ERR;

    /* 外设不在运行：首次配置没起来，或上次恢复的 Stop/Start 中途失败。s_fdcan_started 只表示
     * "曾经完整启动过"，不代表现在还在跑（FDCAN_StartPeripheral 进入时清 0、成功才置 1）。
     * 不在这里重新拉起的话，再没有别的入口会重配外设（CANConfig 只在初始化调一次），
     * 该 CAN 会永久停在 READY/ERROR，所有发送都是 BSP_HW_ERR。
     * 此时外设本来就不在跑，不涉及"取消别人在途帧"，重启是安全的；成功后直接返回 BSP_OK。 */
    if (!s_fdcan_started[can_idx] || hfdcan->State != HAL_FDCAN_STATE_BUSY)
    {
        BSPLOG(&g_can_log, LOG_LEVEL_WARNING, "CANRecover: can_e=%d not running (state=%u, started=%u), restart peripheral", can_idx,
               (unsigned)hfdcan->State, (unsigned)s_fdcan_started[can_idx]);
        if (FDCAN_StartPeripheral(instance) != BSP_OK)
        {
            s_fdcan_status[can_idx].recover_fail++;
            BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "CANRecover failed (can_e=%d): peripheral restart error", can_idx);
            return BSP_HW_ERR;
        }
        s_fdcan_status[can_idx].bus_off = 0;
        s_fdcan_status[can_idx].recover_ok++;
        return BSP_OK;
    }

    // ===== 入口自证：没有"总线级"证据就什么都不做（**必须在任何动作之前**）=====
    // 为什么门槛放在这里而不是调用点：本函数作用于**整条总线**（取消该总线上所有实例的在途
    // 帧、必要时重停外设），而调用方（drv/media）只看得到**自己这一条链路**——"我这条链路没
    // 收到帧"不是总线级证据：对端不发、滤波器不匹配、流量被同总线别的实例挤掉都会造成它，
    // 而这三样本函数一个都治不好，代价却是把别人正在发的帧全丢掉。所以调用点只负责"何时看
    // 一眼"（限频），"值不值得动手"的判据必须在这层——只有 bsp 看得见总线状态。
    // 判据一条都不满足时返回 BSP_BUSY（= "什么都没做"），调用方按现状忽略即可，不刷日志。
    //
    // 判据只有两条，都要求"恢复动作确实对症"：
    //   ① 停在 bus-off：ISR 已清过 CCCR.INIT，此处仍为 1 = 硬件等不到"128×11 位隐性电平"，
    //      恢复序列自己走不出去 → 本函数末尾的 Stop/Start 重启是唯一出路（总线没接回时
    //      重启也没用，会走 recover_fail 返回 BSP_HW_ERR）；
    //   ② 发送资源占满 **且** 发送错误计数 ≥ 128（error passive 区）：Tx Error Counter 越界
    //      说明帧确实一直发不出去（无 ACK 时硬件会一直重传、既不完成也不报错），此时取消
    //      在途帧才能把 Tx FIFO/marker 腾出来。
    // @note 为什么"资源占满"这一条必须再搭 TEC：单纯 Tx FIFO 满在健康总线上是**正常瞬时**
    //       状态（一帧正在发），拿它当判据会在正常忙时误取消一批好帧。
    // @note 为什么不把"marker 池占满（OwnerBusyCount == 32）"当判据：合法突发同样能占满 32 个
    //       （TxEventsNbr/TxFifoQueueElmntsNbr 都是 32），而真泄漏（Tx Event FIFO 满/丢）已经在
    //       FDCAN_TxEventFifoCallback 里就地回收（FDCAN_ReclaimMarkers(…, 1)）——拿它判只会误伤。
    // @note 为什么不在 CANTransmit 超时分支里复用本入口：那里判据是"本次发送等不到 FIFO 空间"
    //       （实例级），而本入口的判据必须是总线级（bus-off / TEC≥128）。超时分支的动作为
    //       "只取消/回收本实例自己的在途帧"（见 FDCAN_AbortInstanceTx），不碰同总线其他实例；
    //       总线级的"全部取消 + 必要时重启外设"只在本入口按自证判据做。
    (void)HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status);
    tx_free = HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);
    s_fdcan_status[can_idx].tx_free = (uint8_t)tx_free;
    if (protocol_status.BusOff == 0U && !(tx_free == 0U && FDCAN_TxErrorCount(hfdcan) >= 128U))
        return BSP_BUSY;

    // ①② 取消全部在途发送（TXBCR 整掩码 = 逐元素取消）并逐帧通知发起者。
    //     被成功取消的帧**不产生 Tx Event**，marker 槽不会被回调回收，故必须显式回收。
    (void)HAL_FDCAN_AbortTxRequest(hfdcan, 0xFFFFFFFFU);
    if (hfdcan->Init.TxEventsNbr > 0)
        (void)FDCAN_ReclaimMarkers(can_idx, 0);

    // ③ FDCAN 没有"清软件错误标志"的对应动作（HAL_FDCAN 的错误位是粘滞的路由标志），
    //    总线恢复靠硬件状态机：ISR 已清 CCCR.INIT，这里只回读状态确认
    (void)HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status);

    // ④ 回读总线状态（tx_free 不在这里采 —— 它必须等重启分支走完，见 ⑤）
    s_fdcan_status[can_idx].bus_off = (uint8_t)protocol_status.BusOff;
    s_fdcan_status[can_idx].error_passive = (uint8_t)protocol_status.ErrorPassive;
    s_fdcan_status[can_idx].error_warning = (uint8_t)protocol_status.Warning;
    s_fdcan_status[can_idx].lec = (uint8_t)protocol_status.LastErrorCode;

    // 仍在 bus-off：总线物理层没恢复（线没接回 / 终端电阻 / 对端没上电）。
    // 兜底动作：停止并按原配置重启外设，让状态机从头走一遍。
    // 中断配置照旧一并重做，但**理由不是"Stop 会清掉它"**（旧注释这么写，与 HAL 实况不符）：
    // 本仓库两版 H7 HAL 的 HAL_FDCAN_Stop 只置 CCCR.INIT/CCE、清 CSR 位、复位
    // LatestTxFifoQRequest 与 State，**不碰 IE/ILS/ILE**；HAL_FDCAN_Start 也只清 INIT 与
    // ErrorCode（逐行核对过）。即 ILS/IE 本就能原样跨过 Stop/Start。
    // 保留重做是因为它幂等且廉价 —— ConfigInterruptLines 写的就是 ILS、ActivateNotification
    // 写的就是 IE/ILE，重做一遍的结果与"已经正确"完全相同，却能把"将来换个会清 IE 的 HAL
    // 版本"或"有人在 Stop 与 Start 之间动过中断配置"这两种情况一并盖住；反过来若漏做，
    // 那样的环境下恢复后会一个中断都收不到，且现场毫无线索。
    if (s_fdcan_status[can_idx].bus_off != 0U)
    {
        BSPLOG(&g_can_log, LOG_LEVEL_WARNING, "FDCAN still bus-off (can_e=%d), restart peripheral", can_idx);
        /* 与 CANConfig 共用同一份启动序列（Stop → 过滤/中断线 → Start → 通知激活都由它做）。
         * 失败时 s_fdcan_started 保持 0，本次返回后下一次 CANRecover 会走上面的
         * "not running" 分支重试；不会再出现旧实现里"标志=1 但外设停在 READY"的永久不可用。 */
        if (FDCAN_StartPeripheral(instance) != BSP_OK)
        {
            s_fdcan_status[can_idx].recover_fail++;
            BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "CANRecover failed (can_e=%d): peripheral restart error", can_idx);
            return BSP_HW_ERR;
        }

        // 重启后总线仍未同步（BO 位是硬件在总线空闲足够久后才清），仍算本次未恢复
        (void)HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status);
        if (protocol_status.BusOff != 0U)
        {
            s_fdcan_status[can_idx].recover_fail++;
            s_fdcan_status[can_idx].bus_off = 1;
            return BSP_HW_ERR;
        }
        s_fdcan_status[can_idx].bus_off = 0;
    }

    // ⑤ Tx FIFO 是否真的腾出来了。采样点必须在上面重启分支**之后**：
    //    HAL_FDCAN_Stop/Start 会把 TX FIFO 整个清掉，拿重启前的值判"仍满"会把一次成功的
    //    恢复误报成 recover_fail。取消请求本身是硬件异步执行的 → 由 FDCAN_WaitTxFree
    //    做一次有界轮询，等它落地再判。
    tx_free = FDCAN_WaitTxFree(hfdcan);
    s_fdcan_status[can_idx].tx_free = (uint8_t)tx_free;
    if (tx_free == 0U)
    {
        s_fdcan_status[can_idx].recover_fail++;
        BSPLOG(&g_can_log, LOG_LEVEL_WARNING, "CANRecover failed (can_e=%d): Tx FIFO still full", can_idx);
        return BSP_HW_ERR;
    }

    s_fdcan_status[can_idx].recover_ok++;
    BSPLOG(&g_can_log, LOG_LEVEL_INFO, "CANRecover ok (can_e=%d)", can_idx);
    return BSP_OK;
}

/*------------- 私有函数：接收过滤 --------------*/

/**
 * @brief 软件过滤器匹配（硬过滤全通，实际过滤在此进行）
 * @note 三种模式对 id0/id1 的语义：
 *       MASK : (id & id0) == (id1 & id0) 命中
 *       LIST : id == id0 || id == id1（id1 = CAN_ID_UNUSED = 0xFFFFFFFF 表示未用，仅匹配 id0）
 *       RANGE: id0 <= id <= id1 命中
 */
static uint8_t CAN_FilterMatch(const CAN_Filter_s *filter, const CAN_Pack_s *pack)
{
    if (filter->frame_type != pack->frame_type)
        return 0;

    switch (filter->mode)
    {
    case CAN_FILTER_MODE_MASK:
        return (pack->id & filter->id0) == (filter->id1 & filter->id0);
    case CAN_FILTER_MODE_LIST:
        if (pack->id == filter->id0)
            return 1;
        return (filter->id1 != CAN_ID_UNUSED) && (pack->id == filter->id1);
    case CAN_FILTER_MODE_RANGE:
        return (pack->id >= filter->id0) && (pack->id <= filter->id1);
    default:
        return 0;
    }
}

/**
 * @brief HAL 接收头 + 数据 → CAN_Pack_s
 */
static void FDCAN_BuildPack(const FDCAN_RxHeaderTypeDef *rx_header, const uint8_t *rx_data, CAN_Pack_s *pack)
{
    uint8_t i;

    pack->id = rx_header->Identifier;
    pack->len = s_fdcan_dlc_bytes[rx_header->DataLength & 0x0F];
    for (i = 0; i < pack->len; i++)
        pack->data[i] = rx_data[i];
    if (rx_header->RxFrameType == FDCAN_REMOTE_FRAME)
        pack->frame_type = (rx_header->IdType == FDCAN_EXTENDED_ID) ? CAN_EXTENDED_REMOTE_FRAME : CAN_STANDARD_REMOTE_FRAME;
    else
        pack->frame_type = (rx_header->IdType == FDCAN_EXTENDED_ID) ? CAN_EXTENDED_DATA_FRAME : CAN_STANDARD_DATA_FRAME;
}

#if defined(BSP_CAN_LIST_LUT_USED)
/**
 * @brief 分发（LUT 启用时的唯一入口）：先按标准 ID 查表回调 LIST 标准帧，再循环兜底其余模式
 * @note 查表命中直接回调（O(该实例 filter 数)，无全 CAN 线性扫描）；循环内跳过 LIST 标准帧
 *       （已由查表处理），兜底 MASK/RANGE/扩展/未登记，与未启用 LUT 的完整循环等价。
 *       frame_type 二次校验防同 ID 下 STD_DATA / STD_REMOTE 串。
 */
static void FDCAN_ListLutDispatch(uint8_t ci, const FDCAN_HandleTypeDef *hfdcan, const CAN_Pack_s *pack)
{
    uint16_t id;
    CANInstance *inst;
    uint8_t i;

    if (ci >= CAN_NUM_MAX)
        return;
    id = (uint16_t)(pack->id & 0x7FF); /* 必须 uint16_t：0~2047 */
    inst = s_fdcan_list_lut[ci][id];
    if (inst != NULL)
    {
        uint8_t j;

        for (j = 0; j < inst->filter_num; j++)
        {
            CAN_Filter_s *f = &inst->filters[j];

            if (f->callback != NULL && FDCAN_ListLutCoverable(f) && f->frame_type == pack->frame_type &&
                (f->id0 == pack->id || (f->id1 != CAN_ID_UNUSED && f->id1 == pack->id)))
                f->callback(inst, pack);
        }
    }

    /* 循环兜底：LIST 标准帧已由查表分发（跳过），其余 MASK/RANGE/扩展/未登记在此匹配 */
    for (i = 0; i < s_can_idx; i++)
    {
        uint8_t j;

        inst = s_can_instance[i];
        if (inst->map.handle != hfdcan)
            continue;
        for (j = 0; j < inst->filter_num; j++)
        {
            CAN_Filter_s *f = &inst->filters[j];

            if (f->callback == NULL)
                continue;
            if (f->mode == CAN_FILTER_MODE_LIST && (f->frame_type == CAN_STANDARD_DATA_FRAME || f->frame_type == CAN_STANDARD_REMOTE_FRAME))
                continue; /* LIST 标准帧已由查表分发，避免重复 */
            if (CAN_FilterMatch(f, pack))
                f->callback(inst, pack);
        }
    }
}
#else
/**
 * @brief 软件过滤循环分发（未启用 LUT 时的唯一入口）：遍历本 CAN 上已注册实例，逐个匹配过滤器数组
 */
static void FDCAN_LoopDispatch(const FDCAN_HandleTypeDef *hfdcan, const CAN_Pack_s *pack)
{
    uint8_t i;

    for (i = 0; i < s_can_idx; i++)
    {
        CANInstance *inst = s_can_instance[i];
        uint8_t j;

        if (inst->map.handle != hfdcan)
            continue;
        for (j = 0; j < inst->filter_num; j++)
        {
            CAN_Filter_s *f = &inst->filters[j];

            if (f->callback == NULL)
                continue;
            if (CAN_FilterMatch(f, pack))
                f->callback(inst, pack);
        }
    }
}
#endif

/**
 * @brief 排空一个接收 FIFO：逐个读报文并分发（中断内一次性取空，避免 IRQ 风暴）
 */
static void FDCAN_ReceiveFifo(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo)
{
    uint8_t can_idx = FDCAN_HcanToIndex(hfdcan);
    uint32_t fill = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo);

    // 状态快照：入口填充数（反映突发深度）+ 硬件错误事件数（ECR.CEL 差值累加，CEL 饱和 255 取增量不受影响）
    if (can_idx < CAN_NUM_MAX)
    {
        FDCAN_ErrorCountersTypeDef ecr = {0};
        uint8_t cel;

        s_fdcan_status[can_idx].rx_fifo0_fill = (uint8_t)fill;
        (void)HAL_FDCAN_GetErrorCounters(hfdcan, &ecr);
        cel = (uint8_t)ecr.ErrorLogging;
        s_fdcan_status[can_idx].err_event += (uint8_t)(cel - s_fdcan_hw_err_log[can_idx]);
        s_fdcan_hw_err_log[can_idx] = cel;
    }

    while (fill > 0)
    {
        FDCAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[64];
        CAN_Pack_s pack = {0};

        if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &rx_header, rx_data) != HAL_OK)
            break;
        if (can_idx < CAN_NUM_MAX)
            s_fdcan_status[can_idx].rx_ok++;
        FDCAN_BuildPack(&rx_header, rx_data, &pack);
        // 软件过滤分发：LUT 启用时单入口（查表 + 循环兜底），未启用时纯循环
#if defined(BSP_CAN_LIST_LUT_USED)
        FDCAN_ListLutDispatch(can_idx, hfdcan, &pack); /* 查表命中直接回调 LIST 标准帧，其余循环兜底 */
#else
        FDCAN_LoopDispatch(hfdcan, &pack); /* 完整循环，全模式分发 */
#endif
        fill--;
    }
}

/*------------- 接收中断回调 --------------*/

/**
 * @brief Rx FIFO0 新报文中断回调（接收只走 Rx FIFO0）
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    uint8_t can_idx = FDCAN_HcanToIndex(hfdcan);
    uint8_t overflow = 0;
    uint8_t hw_err = 0;

    // RxFIFO0 满 / 丢报文事件（可能丢包）：先计数，FIFO 照常排空
    if (can_idx < CAN_NUM_MAX)
    {
        if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_FULL)
            s_fdcan_status[can_idx].rx_full++;
        if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
        {
            s_fdcan_status[can_idx].rx_lost++;
            overflow = 1;
        }
        hw_err = FDCAN_SampleRamAccessFail(can_idx, hfdcan);
    }

    // 纠正动作在先：先把 FIFO 里能救的帧全部读出来分发掉，再广播（err_callback 契约）
    FDCAN_ReceiveFifo(hfdcan, FDCAN_RX_FIFO0);

    if (overflow)
        FDCAN_NotifyError(hfdcan, CAN_ERR_RX_OVERFLOW);
    if (hw_err)
        FDCAN_NotifyError(hfdcan, CAN_ERR_HW);
}

/*------------- 错误状态中断回调（由 CANConfig 激活 BUS_OFF / ERROR_WARNING / ERROR_PASSIVE） --------------*/

/**
 * @brief FDCAN 错误状态中断回调：Bus-off / Error Passive / Error Warning 上报 + Bus-off 恢复
 * @note Bus-off 时清 CCCR.INIT 触发硬件自动恢复（H7 无软件手动恢复，靠硬件清错重同步）。
 *       三个状态可同时置位（如 Bus-off 同时伴随 Warning/Passive），必须用独立 if 分别记录，else-if 会漏报。
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    FDCAN_ProtocolStatusTypeDef protocol_status = {0};
    FDCAN_ErrorCountersTypeDef error_counters = {0};
    uint8_t can_idx = FDCAN_HcanToIndex(hfdcan);

    (void)HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status);
    (void)HAL_FDCAN_GetErrorCounters(hfdcan, &error_counters);

    // 状态快照 + 错误计数（三个状态独立 if，可同时置位）
    if (can_idx < CAN_NUM_MAX)
    {
        s_fdcan_status[can_idx].bus_off = (uint8_t)protocol_status.BusOff;
        s_fdcan_status[can_idx].error_passive = (uint8_t)protocol_status.ErrorPassive;
        s_fdcan_status[can_idx].error_warning = (uint8_t)protocol_status.Warning;
        s_fdcan_status[can_idx].lec = (uint8_t)protocol_status.LastErrorCode;
        s_fdcan_status[can_idx].tec = (uint8_t)error_counters.TxErrorCnt;
        s_fdcan_status[can_idx].rec = (uint8_t)error_counters.RxErrorCnt;
        s_fdcan_status[can_idx].last_err_us = DWT_GetTimeUs();
        // 错误事件数也在此采样：bus-off 期间无收帧，仅靠 Rx 回调采样会让 err_event 停滞
        s_fdcan_status[can_idx].err_event += (uint8_t)((uint8_t)error_counters.ErrorLogging - s_fdcan_hw_err_log[can_idx]);
        s_fdcan_hw_err_log[can_idx] = (uint8_t)error_counters.ErrorLogging;

        if (ErrorStatusITs & FDCAN_IT_BUS_OFF)
            s_fdcan_status[can_idx].err_bus_off++;
        if (ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE)
            s_fdcan_status[can_idx].err_passive++;
        if (ErrorStatusITs & FDCAN_IT_ERROR_WARNING)
            s_fdcan_status[can_idx].err_warning++;
    }

    // Bus-off 恢复：清 INIT 位请求离开初始化模式，硬件自动执行 Bus-off 恢复序列。
    // 这里**只做这一件寄存器级动作**（ISR 里不丢帧、不重启外设）；若总线条件一直不满足
    // （线没接回），任务侧的 CANRecover 会再兜一层。
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U && protocol_status.BusOff != 0U)
    {
        CLEAR_BIT(hfdcan->Instance->CCCR, FDCAN_CCCR_INIT);
    }

    if (ErrorStatusITs & FDCAN_IT_BUS_OFF)
        BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "FDCAN Bus-off! (can_e=%d)", can_idx);
    if (ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE)
        BSPLOG(&g_can_log, LOG_LEVEL_WARNING, "FDCAN Error Passive! (can_e=%d)", can_idx);
    if (ErrorStatusITs & FDCAN_IT_ERROR_WARNING)
        BSPLOG(&g_can_log, LOG_LEVEL_WARNING, "FDCAN Error Warning! (can_e=%d)", can_idx);

    // 纠正动作做完后再广播给上层（err_callback 契约：分类计数 → 快照 → 纠正 → 通知）。
    // FDCAN 没有 LEC 中断源，协议错误不进 err_callback，靠上面三级表达。
    if (ErrorStatusITs & FDCAN_IT_BUS_OFF)
        FDCAN_NotifyError(hfdcan, CAN_ERR_BUS_OFF);
    if (ErrorStatusITs & FDCAN_IT_ERROR_PASSIVE)
        FDCAN_NotifyError(hfdcan, CAN_ERR_ERROR_PASSIVE);
    if (ErrorStatusITs & FDCAN_IT_ERROR_WARNING)
        FDCAN_NotifyError(hfdcan, CAN_ERR_ERROR_WARNING);
    if (FDCAN_SampleRamAccessFail(can_idx, hfdcan))
        FDCAN_NotifyError(hfdcan, CAN_ERR_HW);
}

/*------------- 发送完成回调（Tx Event FIFO + MessageMarker 溯源，由 CANConfig 激活 IT） --------------*/

/**
 * @brief Tx Event FIFO 中断回调：弹出事件并按 MessageMarker 溯源到实例
 * @note 事件类型（ET）两种取值：
 *       - FDCAN_TX_EVENT              正常发出
 *       - FDCAN_TX_IN_SPITE_OF_ABORT  取消请求迟到、帧仍然发出（等于取消失败）
 *       两者都算"已发出"→ BSP_OK；只把后者单独计数，它是取消动作没抢过硬件的直接证据。
 */
void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t TxEventFifoITs)
{
    uint8_t can_idx = FDCAN_HcanToIndex(hfdcan);
    FDCAN_TxEventFifoTypeDef event;
    uint32_t fill;

    if (can_idx >= CAN_NUM_MAX)
        return;

    // 逐个弹出事件并分发（先把还能溯源的都收口掉，剩下的才需要回收）
    fill = (hfdcan->Instance->TXEFS & FDCAN_TXEFS_EFFL) >> FDCAN_TXEFS_EFFL_Pos;
    while (fill > 0)
    {
        if (HAL_FDCAN_GetTxEvent(hfdcan, &event) != HAL_OK)
            break;
        if (event.EventType == FDCAN_TX_IN_SPITE_OF_ABORT)
            s_fdcan_status[can_idx].tx_abort_late++;
        // Marker 是"代际<<5 | 槽位"，代际不符的（回收后迟到的旧事件）由 FDCAN_TxResultHandler 丢弃。
        // 这里不再无条件 tx_ok++：计数统一在收口函数里（回收路径要以 BSP_HW_ERR 计）
        FDCAN_TxResultHandler(can_idx, event.MessageMarker, BSP_OK);
        fill--;
    }

    // 事件 FIFO 满/丢失：有事件被硬件丢掉，对应的 marker 槽永远不会被弹出的事件回收，
    // 会永久占用 —— 攒够 32 个该实例就再也发不出帧，且没有任何回调通知上层，是永久性死锁。
    // 故把"弹完事件后仍占着的槽"当作溯源丢失、统一按失败上报并放掉（无法分辨具体是哪些帧丢的，
    // 最多 32 帧由上层重发；接收端若按序号去重可自动消掉重复）。
    if (TxEventFifoITs & (FDCAN_IT_TX_EVT_FIFO_FULL | FDCAN_IT_TX_EVT_FIFO_ELT_LOST))
    {
        uint8_t n;
        uint8_t hw_err;

        s_fdcan_status[can_idx].tx_event_lost++;
        BSPLOG(&g_can_log, LOG_LEVEL_ERROR, "Tx Event FIFO full/lost! 发送完成溯源丢失，回收 marker 槽");
        n = FDCAN_ReclaimMarkers(can_idx, 1);
        hw_err = FDCAN_SampleRamAccessFail(can_idx, hfdcan);
        if (n > 0 || hw_err)
            FDCAN_NotifyError(hfdcan, CAN_ERR_HW);
    }
}

#endif /* BSP_CAN_IP == BSP_CAN_IP_FDCAN */

#endif /* BSP_CAN_USED */
