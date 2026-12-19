#ifndef LIB_INPUT_MAP_H
#define LIB_INPUT_MAP_H

#include <stdbool.h>
#include <stddef.h>

typedef enum
{
    LIB_INPUT_MAP_AXIS,
    LIB_INPUT_MAP_LEVEL,
    LIB_INPUT_MAP_RISING,
    LIB_INPUT_MAP_FALLING,
    LIB_INPUT_MAP_DELTA
} LibInputMapMode_e;

typedef struct
{
    float axis;
    float delta;
    bool level;
    bool rising;
    bool falling;
} LibInputMapSample_s;

typedef struct
{
    size_t input;
    size_t action;
    LibInputMapMode_e mode;
    float gain;
} LibInputMapRule_s;

typedef struct
{
    const LibInputMapRule_s *rules;
    size_t count;
    size_t input_count;
    size_t action_count;
} LibInputMapInstance_s;

#ifdef __cplusplus
extern "C"
{
#endif

    bool LibInputMapInit(LibInputMapInstance_s *inst, const LibInputMapRule_s *rules, size_t count, size_t input_count, size_t action_count);
    bool LibInputMapUpdate(const LibInputMapInstance_s *inst, const LibInputMapSample_s *inputs, size_t input_count, float *actions, size_t action_count);

#ifdef __cplusplus
}
#endif
#endif
