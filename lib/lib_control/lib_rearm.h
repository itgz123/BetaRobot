#ifndef LIB_REARM_H
#define LIB_REARM_H

#include <stdbool.h>

typedef enum
{
    LIB_REARM_REQUIRE_RELEASE = 1,
    LIB_REARM_REQUIRE_NEUTRAL,
    LIB_REARM_REQUIRE_CONFIRM
} LibRearmPolicy_e;

typedef struct
{
    bool input_valid;
    bool permission;
    bool released;
    bool neutral;
    bool confirm;
    bool reset;
} LibRearmInput_s;

typedef struct
{
    LibRearmPolicy_e policy;
    bool armed;
    bool confirm_ready;
} LibRearmInstance_s;

typedef struct
{
    bool armed;
    bool waiting_release;
    bool waiting_neutral;
    bool waiting_confirm;
} LibRearmOutput_s;

#ifdef __cplusplus
extern "C"
{
#endif

    bool LibRearmInit(LibRearmInstance_s *inst, LibRearmPolicy_e policy);
    void LibRearmReset(LibRearmInstance_s *inst);
    LibRearmOutput_s LibRearmUpdate(LibRearmInstance_s *inst, const LibRearmInput_s *input);

#ifdef __cplusplus
}
#endif
#endif
