/**
 * @file umm_malloc_cfgport.h
 * @brief umm_malloc 的工程配置入口
 *
 * @note 上游 umm_malloc_cfg.h 固定 #include <umm_malloc_cfgport.h>，并要求本文件
 *       **必须存在**（即使为空）。放在本模块是为了：工程配置留在 lib 层，
 *       不改第三方子模块（Middlewares/Third_Party/umm_malloc）里的文件。
 *
 * @note 默认配置：best-fit 分配；不启用 UMM_INFO / UMM_INTEGRITY_CHECK /
 *       UMM_POISON_CHECK（省 Flash）；UMM_CRITICAL_ENTRY/EXIT 为空宏（无临界区）。
 *       - 只在初始化阶段分配：默认够用；
 *       - 若以后运行期多任务并发 malloc：在这里定义 UMM_CRITICAL_ENTRY/EXIT
 *         （例如接 FreeRTOS 的 taskENTER_CRITICAL / taskEXIT_CRITICAL），
 *         否则会破坏 umm 的空闲链表；
 *       - 需要堆诊断时可在编译选项里加 -DUMM_INFO / -DUMM_INTEGRITY_CHECK。
 */

#ifndef __UMM_MALLOC_CFGPORT_H
#define __UMM_MALLOC_CFGPORT_H

#endif // !__UMM_MALLOC_CFGPORT_H
