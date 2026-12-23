cmake_minimum_required(VERSION 3.25)
cmake_path(GET CMAKE_CURRENT_SOURCE_DIR FILENAME APP_NAME)
project("${APP_NAME}" LANGUAGES C CXX ASM)

add_subdirectory(BetaRobot)
add_executable(${PROJECT_NAME} app/app.c)
target_include_directories(${PROJECT_NAME} PRIVATE app)

set(BETAROBOT_BOARD @BOARD@ CACHE STRING "Board profile")
set(BETAROBOT_HAL_CONFIG "" CACHE STRING "Built-in CubeMX project (defaults to board)")
set(BETAROBOT_HAL_DIR "@HAL_DIR@" CACHE PATH "Application CubeMX directory")
set(BETAROBOT_BSP_MAP_DIR "@MAP_DIR@" CACHE PATH "Application bsp_map.c/.h directory")

betarobot_use(BSP_TIM BSP_USB BSP_FREERTOS_STATUS)
betarobot_firmware(${PROJECT_NAME})
betarobot_jsf_av(${PROJECT_NAME} WARNINGS STACK_USAGE)
