#ifndef LIB_INTERLOCK_H
#define LIB_INTERLOCK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct
{
    uint32_t reason;
    bool (*check)(const void *snapshot);
} LibInterlockRule_s;

typedef struct
{
    const LibInterlockRule_s *rules;
    size_t count;
    uint32_t active;
} LibInterlockInstance_s;

typedef struct
{
    bool valid;
    bool allowed;
    uint32_t active;
    uint32_t entered;
    uint32_t cleared;
} LibInterlockResult_s;

#ifdef __cplusplus
extern "C"
{
#endif

    bool LibInterlockInit(LibInterlockInstance_s *inst, const LibInterlockRule_s *rules, size_t count);
    LibInterlockResult_s LibInterlockUpdate(LibInterlockInstance_s *inst, const void *snapshot);

#ifdef __cplusplus
}
#endif
#endif
