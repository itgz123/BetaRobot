# lib_malloc —— 静态内存池接管 malloc（底层 umm_malloc）
#
# 门控：只有 app/<app>/app_cfg.h 里定义了 LIB_MALLOC_USED，才把 umm_malloc 的源码
#       与头文件路径纳入构建。未定义（默认）时本文件立刻 return，**不触碰任何第三方
#       路径** —— 所以没拉 umm_malloc 子模块的人照样能构建。
#
# 本文件由 lib/CMakeLists.txt include()，运行在 import_module() 的作用域里，
# 因此能读到 build_app() 设置的 ${app_dir}（逐 app 判定，各 app 互不影响）。

if(NOT DEFINED app_dir)
    return() # 脱离 app 构建上下文（例如裸 include 本文件）时不做任何事
endif()

check_define(LIB_MALLOC_ON "${app_dir}/app_cfg.h" LIB_MALLOC_USED)
if(NOT LIB_MALLOC_ON)
    return()
endif()

######################################
# 第三方子模块（仅在启用 LIB_MALLOC_USED 时才要求存在）
######################################
set(_umm_dir "${CMAKE_SOURCE_DIR}/Middlewares/Third_Party/umm_malloc")
if(NOT EXISTS "${_umm_dir}/src/umm_malloc.c")
    message(FATAL_ERROR
        "LIB_MALLOC_USED 已启用，但第三方子模块缺失：\n  ${_umm_dir}\n"
        "请先拉取：git submodule update --init Middlewares/Third_Party/umm_malloc\n"
        "或把 app_cfg.h 中的 LIB_MALLOC_USED 注释掉。")
endif()

######################################
# 源文件（相对 lib/，import_module() 会补 lib/ 前缀）
######################################
# 只加 umm_malloc.c：umm_integrity.c / umm_poison.c / umm_info.c 是它内部
# 直接 #include 进去的（见 umm_malloc.c 第 123~125 行），单独编译会重复定义。
list(APPEND MODULE_SOURCES
    ../Middlewares/Third_Party/umm_malloc/src/umm_malloc.c
)

######################################
# 头文件路径（相对 lib/）
######################################
list(APPEND MODULE_INCLUDE_DIRS
    # lib_malloc.h 与 umm_malloc_cfgport.h
    lib_malloc
    # umm_malloc.h
    ../Middlewares/Third_Party/umm_malloc/src
)
