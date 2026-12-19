# lib_arbiter：表驱动的单控制权仲裁

一个实例只回答一个问题：**这一拍谁拥有这项控制权？** 车型在 `app` 里定义源 ID、优先级表和判断函数。库不读取设备、不计时、不发送指令，也不依赖 FreeRTOS 或状态机。固件在自己的 `app_cfg.h` 定义 `LIB_ARBITER_USED` 后启用。

## 规则

按数组顺序从高到低求值，第一条非 `SKIP` 的规则结束仲裁。每拍重新从表头开始，允许高优先级源抢占，不自动保持上一拍的结果。

| 回调结果 | 是否继续 | `status` | `owner` |
| --- | --- | --- | --- |
| `LIB_ARBITER_SKIP` | 是 | 全部跳过时 `LIB_ARBITER_NO_MATCH` | 全部跳过时 `LIB_ARBITER_NONE` |
| `LIB_ARBITER_TAKE` | 否 | `LIB_ARBITER_SELECTED` | 本条源 ID |
| `LIB_ARBITER_BLOCK` | 否 | `LIB_ARBITER_BLOCKED` | `LIB_ARBITER_NONE` |
| 非法返回值（含零） | 否 | `LIB_ARBITER_ERROR` | `LIB_ARBITER_NONE` |

`matched_source` 和 `reason` 标识终止扫描的规则及其业务原因，跳过的原因不累积。`changed` 仅比较 `previous` 和 `owner`；从无人控制变为禁止仍是 `false`，要看 `status` 区分。`owner` 不可用时必须生成安全输出，不能沿用旧指令。

## 示例：选择操作员

```c
#include "lib_arbiter.h"

enum { OP_SBUS, OP_OFFICIAL };
enum { STOP_BY_OPERATOR = 1 };

typedef struct
{
    bool sbus_online;
    bool sbus_enabled;
    bool official_takeover_confirmed;
} OperatorSnapshot_s;

static LibArbiterVote_s CheckSbus(const void *snapshot)
{
    const OperatorSnapshot_s *input = snapshot;
    if (!input->sbus_online)
        return (LibArbiterVote_s){.vote = LIB_ARBITER_SKIP};
    if (!input->sbus_enabled)
        return (LibArbiterVote_s){.vote = LIB_ARBITER_BLOCK, .reason = STOP_BY_OPERATOR};
    return (LibArbiterVote_s){.vote = LIB_ARBITER_TAKE};
}

static LibArbiterVote_s CheckOfficial(const void *snapshot)
{
    const OperatorSnapshot_s *input = snapshot;
    return (LibArbiterVote_s){.vote = input->official_takeover_confirmed ? LIB_ARBITER_TAKE : LIB_ARBITER_SKIP};
}

static const LibArbiterRule_s operator_rules[] = {
    {OP_SBUS, CheckSbus},
    {OP_OFFICIAL, CheckOfficial},
};
static LibArbiterInstance_s operator_arbiter;

bool OperatorInit(void)
{
    return LibArbiterInit(&operator_arbiter, operator_rules, sizeof(operator_rules) / sizeof(operator_rules[0]));
}

LibArbiterResult_s OperatorUpdate(const OperatorSnapshot_s *input)
{
    return LibArbiterUpdate(&operator_arbiter, input);
}
```

`official_takeover_confirmed` 由应用依据链路有效性、使能、回中及本次换源确认产生，不是“在线”的别名。若要求掉线后必须重新解锁，在应用状态机中锁存失能，在解锁前返回 `BLOCK`。主动失能也不能用 `SKIP`，否则备用源会接管。

## 跨车型复用

- 同一辆车可先选操作员，再分别仲裁云台和底盘；每项控制权用独立实例。上游无有效操作员时，下游不得通过其他候选绕过总失能。不同车型只替换表和回调。
- 对于必须一起切换的轴，共用一个仲裁结果。若手动源从 SBUS 切到官方但下游仍叫“手动”，还要检查上游的 `changed`，不能只看下游。
- 规则和回调只读同一份本拍快照，回调无副作用。超时、回中、迟滞和重新使能交给应用，必要时配合 `lib_fsm_table`。最终联锁和本地保护独立于仲裁。
- 规则表由调用方持有，初始化后保持有效且不修改。源 ID `-1` 保留，`0` 可用。初始化失败会清空实例；传入空快照会撤销当前控制权。实例先初始化再使用，不并发更新同一实例。
- 不分配堆内存。每次最多调用 `count` 个回调；实例和结果占用固定空间。

## 验证

在仓库根目录执行 `bash lib/tools/test_control.sh arbiter`。测试使用 `LIB_ARBITER_STANDALONE` 跳过固件配置，覆盖优先级、失能阻断、换源、无匹配、多实例、非法配置和异常输入。
