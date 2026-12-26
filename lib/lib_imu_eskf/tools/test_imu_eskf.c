#include "lib_imu_eskf.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

LIB_IMU_ESKF_INSTANCE_DEF(filter);

int main(void)
{
    const float gyro[3] = {0.0f, 0.0f, -1.1f};
    const float acc[3] = {0.0f, 0.0f, -9.81f};
    const LibImuCalib_s calib = {.gyro.bias = {0.0f, 0.0f, -0.1f}};
    const LibImuEskfConfig_s config = {
        .preproc = {
            .calib = &calib,
            .mount = {.x_axis = {1, 0, 0}, .y_axis = {0, -1, 0}, .z_axis = {0, 0, -1}},
            .dt_max = 0.002f,
        },
        .bias_est_disable = 1u,
    };
    assert(LibImuEskfInit(&filter, &(LibImuEskfConfig_s){.q_att = NAN}) != 0);
    assert(LibImuEskfInit(&filter, &config) == 0);
    LibImuEskfUpdate(&filter, gyro, acc, NAN, 0u);
    assert(!LibImuEskfGetData(&filter).valid);

    const uint64_t start_us = UINT64_C(5000000000);
    LibImuEskfUpdate(&filter, gyro, acc, NAN, start_us);
    LibImuEskfData_s data = LibImuEskfGetData(&filter);
    assert(data.valid && data.seeded && data.dt == 0.0f && isnan(data.temperature));
    assert(data.acc_sensor[2] == acc[2] && data.acc[2] == -acc[2]);
    assert(data.gyro_sensor[2] == -1.0f && data.gyro[2] == 1.0f);

    for (uint64_t frame = 1; frame <= 1000; ++frame)
    {
        LibImuEskfUpdate(&filter, gyro, acc, 25.0f, start_us + frame * 1000u);
    }
    data = LibImuEskfGetData(&filter);
    assert(fabsf(data.euler.yaw - 1.0f) < 1e-4f && fabsf(data.yaw_rate - 1.0f) < 1e-5f);
    LibImuEskfUpdate(&filter, gyro, acc, 25.0f, data.time_stamp_g);
    assert(LibImuEskfGetData(&filter).dt == 0.0f && LibImuEskfGetData(&filter).euler.yaw == data.euler.yaw);

    const float tilted[3] = {0.0f, 2.0f, -9.6f};
    LibImuEskfSetAccelGate(&filter, 1u);
    LibImuEskfUpdate(&filter, gyro, tilted, 25.0f, data.time_stamp_g + 10000u);
    assert(LibImuEskfGetData(&filter).dt == config.preproc.dt_max && LibImuEskfGetData(&filter).euler.roll == 0.0f);
    LibImuEskfUpdate(&filter, gyro, tilted, 25.0f, data.time_stamp_g + 11000u);
    assert(LibImuEskfGetData(&filter).euler.roll < 0.0f);
    LibImuEskfUpdate(&filter, (float[3]){NAN}, acc, 25.0f, data.time_stamp_g + 12000u);
    assert(!LibImuEskfGetData(&filter).valid);
    assert(LibImuEskfInit(&filter, &config) == 0);
    data = LibImuEskfGetData(&filter);
    assert(!data.valid && !data.seeded && data.time_stamp_g == 0u && data.quat.w == 1.0f);
    puts("lib_imu_eskf: PASS");
    return 0;
}
