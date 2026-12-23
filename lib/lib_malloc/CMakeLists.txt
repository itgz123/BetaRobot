set(_umm_dir "${BETAROBOT_ROOT}/Middlewares/Third_Party/umm_malloc")
if(NOT EXISTS "${_umm_dir}/src/umm_malloc.c")
    message(FATAL_ERROR
        "LIB_MALLOC_USED 已启用，但第三方子模块缺失：\n  ${_umm_dir}\n"
        "请先拉取：git -C BetaRobot submodule update --init Middlewares/Third_Party/umm_malloc\n"
        "或移除 LIB_MALLOC 模块。")
endif()

######################################
# 源文件（相对 lib/，betarobot_modules() 会补 lib/ 前缀）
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
