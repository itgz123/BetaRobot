#ifndef LIB_FAULT_H
#define LIB_FAULT_H

#include "lib_signal.h"

typedef enum
{
    LIB_FAULT_AUTO = 1,
    LIB_FAULT_ACK,
    LIB_FAULT_LATCH
} LibFaultRecovery_e;

typedef struct
{
    uint32_t id;
    uint8_t level;
    LibFaultRecovery_e recovery;
    uint64_t assert_delay_us;
    uint64_t clear_delay_us;
} LibFaultConfig_s;

typedef struct
{
    LibFaultConfig_s cfg;
    LibSignalTimer_s filter;
    uint32_t occurrence_count;
    uint64_t first_time_us;
    uint64_t last_time_us;
    bool latched;
    bool ack_ready;
} LibFaultInstance_s;

typedef struct
{
    bool valid;
    bool active;
    bool latched;
    bool blocked;
    bool entered;
    bool cleared;
} LibFaultResult_s;

#ifdef __cplusplus
extern "C"
{
#endif

    bool LibFaultInit(LibFaultInstance_s *inst, const LibFaultConfig_s *cfg);
    LibFaultResult_s LibFaultUpdate(LibFaultInstance_s *inst, bool asserted, bool acknowledge, uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif
