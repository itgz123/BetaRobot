#ifndef LIB_LQR_H
#define LIB_LQR_H

#include <stddef.h>
#include <stdint.h>

typedef enum
{
    LIB_LQR_OK = 0,
    LIB_LQR_ERR_ARG = -1,
    LIB_LQR_ERR_SIZE = -2,
    LIB_LQR_ERR_NUMERIC = -3,
    LIB_LQR_ERR_WEIGHT = -4,
    LIB_LQR_ERR_CONVERGENCE = -5,
    LIB_LQR_ERR_UNSTABLE = -6,
} LibLqrStatus_e;

/**
 * @brief 离散 LQR/LQI，矩阵均为紧凑行主序，n 个状态、m 个输入、p 个积分通道。
 * e = x - ref，u[k] = ff - K·[e[k]; z[k]]，z[k+1] = z[k] + dt·C·e[k]。
 * p = 0 即 LQR，不使用 dt 和 C。integral_map 是 C[p×n]，每行选择一个积分误差。
 * integral_limit[p]、output_limit[m] 为逐通道对称幅值，NULL 表示不限制。
 */
typedef struct
{
    uint8_t state_dim;
    uint8_t input_dim;
    uint8_t integral_dim;
    float dt;
    const float *integral_map;
    const float *integral_limit;
    const float *output_limit;
} LibLqrConfig_s;

typedef struct
{
    LibLqrConfig_s cfg;
    const float *gain;
    float *storage;
} LibLqrInstance_s;

typedef struct
{
    const float *state_matrix;
    const float *input_matrix;
    const float *state_weight;
    const float *input_weight;
    uint32_t max_iterations;
    double tolerance;
} LibLqrDesign_s;

#define LIB_LQR_RUNTIME_SIZE(inputs, integrals) ((size_t)(inputs) + 2u * (integrals))
#define LIB_LQR_SOLVER_SIZE(dim, inputs) (3u * (size_t)(dim) * (dim) + 3u * (size_t)(dim) * (inputs) + (size_t)(inputs) * (inputs))

/**
 * @brief 绑定预计算 K[m×(n+p)] 和独立的 float 工作区，成功后积分清零。
 * storage_count 按元素计，至少 LIB_LQR_RUNTIME_SIZE(m,p)，前 p 项是当前积分。
 * 配置按值复制，所有数组由调用者持有，运行期间须保持有效且互不重叠。
 */
LibLqrStatus_e LibLqrInit(LibLqrInstance_s *inst, const LibLqrConfig_s *cfg, const float *gain, float *storage, size_t storage_count);

void LibLqrReset(LibLqrInstance_s *inst);

/**
 * @brief 一拍 O(m·(n+p)+p·n)；ref、ff 为 NULL 时按零处理。调用者负责处理角度环绕。
 * 失败不提交积分或输出，调用方必须检查返回值并执行安全策略。
 */
LibLqrStatus_e LibLqrCalculate(LibLqrInstance_s *inst, const float *state, const float *ref, const float *ff, float *output);

/**
 * @brief 迭代求解离散 Riccati 方程，将 A、B、Q、R 转为 K（不是只凭 Q、R）。
 * @warning 求 K 远慢于一次反馈计算！每轮 O((n+p+m)^3)，迭代次数随模型、采样周期、
 * 权重和容差变化，可能达到数千轮；使用 double，无双精度 FPU 时更慢。
 * 例如 tools/test_lqr.c 的 500 Hz 二状态单积分模型，容差 1e-11 时主机测试为 6835 轮。
 * 仅用于 PC 离线或非实时初始化，禁止放入中断或 500 Hz 控制循环。实机耗时需上板计时。
 * @param cfg p>0 时按上述积分时序自动增广 A、B，dt 须与离散模型采样周期一致。
 * @param design 离散 A[n×n]、B[n×m]、对称半正定 Q[d×d]、对称正定 R[m×m]，d=n+p。
 * @param workspace 独立 double 数组，建议静态分配，长度至少 LIB_LQR_SOLVER_SIZE(d,m)。
 * @param workspace_count 工作区元素数，不是字节数。
 * @param gain 输出 K[m×d]，仅成功时写入，勿与工作区重叠。
 * @param iterations 可为 NULL，否则返回实际迭代次数。
 */
LibLqrStatus_e LibLqrSolveGain(const LibLqrConfig_s *cfg, const LibLqrDesign_s *design, double *workspace, size_t workspace_count, float *gain,
                               uint32_t *iterations);

#endif
