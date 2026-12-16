/**
 * @file lib_malloc.c
 * @brief 静态内存池版 malloc（底层 umm_malloc）
 *
 * @note 编译开关（app_cfg.h）：
 *       - 定义 LIB_MALLOC_USED：输出 malloc / calloc / realloc / free 四个符号，
 *         全部落到内部静态池（LIB_MALLOC_POOL_SIZE 字节，默认 4096）；
 *       - 未定义（默认）：只留一个空的 LibMallocInit()，不 include umm_malloc 任何头、
 *         不引用它的任何符号 —— 没拉子模块也能编译。
 *
 * @note 池对齐：_Alignas(8)；池大小必须是 8 的整数倍（umm 的 UMM_BLOCK_BODY_SIZE 默认 8）。
 * @note 并发：umm_malloc_cfgport.h 里 UMM_CRITICAL_* 默认是空宏。本项目只在初始化
 *       阶段分配，够用；若以后运行期多任务并发 malloc，需要在那份 cfgport 里接临界区。
 */

#include "lib_malloc.h"
#include "app_cfg.h"

#ifdef LIB_MALLOC_USED

#include <stdlib.h>

#include "umm_malloc.h"

#ifndef LIB_MALLOC_POOL_SIZE
#define LIB_MALLOC_POOL_SIZE (4096u)
#endif

#if ((LIB_MALLOC_POOL_SIZE) % 8u) != 0u
#error "LIB_MALLOC_POOL_SIZE 必须是 8 的整数倍（UMM_BLOCK_BODY_SIZE 默认 8）"
#endif

#if (LIB_MALLOC_POOL_SIZE) < 64u
#error "LIB_MALLOC_POOL_SIZE 太小（umm 至少需要几十字节初始化堆）"
#endif

/* 静态池：8 字节对齐，供 umm_init_heap() 使用（它会把整块清零再建空闲链表） */
static _Alignas(8) uint8_t s_umm_pool[LIB_MALLOC_POOL_SIZE];
static uint8_t s_umm_inited;

void LibMallocInit(void)
{
    if (s_umm_inited != 0u)
    {
        return;
    }
    umm_init_heap(s_umm_pool, sizeof(s_umm_pool));
    s_umm_inited = 1u;
}

void *malloc(size_t size)
{
    LibMallocInit(); /* 幂等：忘记显式初始化的调用方也不会踩到未初始化的堆 */
    return umm_malloc(size);
}

void *calloc(size_t num, size_t size)
{
    LibMallocInit();
    return umm_calloc(num, size);
}

void *realloc(void *ptr, size_t size)
{
    LibMallocInit();
    return umm_realloc(ptr, size);
}

void free(void *ptr)
{
    /* 未初始化时 free 一个指针本身没有意义（不可能存在合法指针），直接返回 */
    if (s_umm_inited != 0u)
    {
        umm_free(ptr);
    }
}

#else

void LibMallocInit(void)
{
    /* LIB_MALLOC_USED 未启用：没有静态池，什么都不做 */
}

#endif // LIB_MALLOC_USED
