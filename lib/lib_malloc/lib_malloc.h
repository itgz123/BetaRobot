/**
 * @file lib_malloc.h
 * @brief 静态内存池版 malloc（底层 umm_malloc）
 *
 * @note 编译开关（app_cfg.h）：
 *       - 定义 LIB_MALLOC_USED：本模块接管 libc 的 malloc/calloc/realloc/free，
 *         四个符号全部分配在内部静态池里，池大小 = LIB_MALLOC_POOL_SIZE（默认 4096 B，
 *         可在 app_cfg.h 或编译选项里覆盖）；
 *       - 未定义（默认）：本模块退化为空实现，不引用 umm_malloc 任何符号，
 *         因此在没有拉取 Middlewares/Third_Party/umm_malloc 子模块时也能正常编译。
 *       - 启用但子模块缺失时，CMake 配置阶段会直接报错并提示拉取命令
 *         （见 lib/lib_malloc/CMakeLists.txt）。
 *
 * @note 只有启用后才需要 LibMallocInit()；重复调用是幂等的。
 *       为了让忘记初始化的调用也不至于踩空，第一次 malloc 系列调用会做懒初始化，
 *       所以初始化顺序错也不会崩，但推荐在 app 初始化阶段显式调用一次。
 */

#ifndef __LIB_MALLOC_H
#define __LIB_MALLOC_H

#include <stdint.h>
#include <stddef.h>

/**
 * @brief 初始化静态内存池
 * @note 幂等；重复调用直接返回。启用 LIB_MALLOC_USED 时内部是 umm_init_heap()：
 *       把静态池清零并建好 umm 的空闲链表。未启用时是空函数。
 */
void LibMallocInit(void);

#endif // !__LIB_MALLOC_H
