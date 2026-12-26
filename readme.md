# BetaRobot

BetaRobot 是应用仓库中的 Git 子模块。应用创建固件 target，框架为其添加源码、板级配置和构建规则。请打开应用根目录，而不是单独配置框架。

## 新建应用

在空的 Git 应用仓库中运行（Python 3、CMake ≥ 3.25、Ninja、支持 C23 的 `arm-none-eabi-gcc/g++`，本机验证版本为 GCC 15.2）：

```bash
git submodule add git@github.com:itgz123/BetaRobot.git BetaRobot
python3 BetaRobot/scripts/init_app.py --board DM_MC02
cmake --preset default
cmake --build --preset Debug
cmake --build --preset Release
```

交互时输入编号选择模板，回车复制基本工程，输入 `all` 复制全部（含 `cubemx` 和 `bsp_map`）。`--list` 列出每项用途，`--copy .vscode .editorconfig` 仅复制指定项，`--copy all` 非交互全选。已存在的文件和目录一律跳过。脚本在 `CMakeLists.txt` 中填入板型和自定义目录，原样复制 `.vscode`。默认入口 `app/app.c` 为空，不会启动电机。

应用根目录名就是固件目标名和输出文件名，须为合法的 CMake 目标名（例如 `my_robot`）。用 VS Code 打开应用根目录，`launch.json` 通过 `${workspaceFolderBasename}` 定位 ELF，无需手改。若移动或重命名应用目录，请清理旧的 `build/` 后重新配置和编译。

已有应用只需 `git submodule update --init BetaRobot`，无需每次重新复制模板。应用的 gitlink 记录框架提交，不记录未提交的工作区修改。更新时先提交并推送框架，再在应用中 `git add BetaRobot` 并提交。不要对含本地修改的子模块强制更新。

## 板型、CubeMX 和映射

`cubemx/DJI_A`、`cubemx/DJI_C`、`cubemx/DM_MC02` 保留 CubeMX 原工程，不在其中修改框架代码。每块板的入口、启动文件、链接脚本、外设映射和调试配置统一放在 `board_config/<板型>/`。

使用内置工程时，CMake 用板级 `main.c` 替换 CubeMX 清单中的 `Core/Src/main.c`。需要调整初始化顺序或回调时，只改板级副本。初始化脚本新建应用的 `cubemx` 目录时，会将板级 `main.c` 复制到应用的 `cubemx/Core/Src/main.c`，保留 `function_in_main_c()` 调用。启动文件 `startup_*.s` 和链接脚本 `*.ld` 始终使用板级版本，尤其不要用 CubeMX 默认文件覆盖 DM_MC02 的多 RAM 段初始化和链接布局。

| CMake 变量 | 作用 |
|---|---|
| `BETAROBOT_BOARD` | `DM_MC02`、`DJI_A`、`DJI_C`。选择 CPU、FPU、启动文件、链接脚本、`bsp_board.h`、SVD 和 OpenOCD 配置。 |
| `BETAROBOT_HAL_CONFIG` | 框架 `cubemx/` 下的工程名，留空时与板型同名。 |
| `BETAROBOT_HAL_DIR` | 应用自己的 CubeMX 根目录，非空时优先于内置工程。自定义工程使用其导出的 `main.c`，以保留应用的外设初始化。 |
| `BETAROBOT_BSP_MAP_DIR` | 应用的 `bsp_map.h` 和 `bsp_map.c` 所在目录，仅替换 `board_config/<板型>/` 中的这两个文件。 |

```bash
python3 BetaRobot/scripts/init_app.py --board DM_MC02 --copy cubemx bsp_map
cmake --preset default -DBETAROBOT_HAL_DIR:PATH=./cubemx -DBETAROBOT_BSP_MAP_DIR:PATH=./bsp_map
```

要让团队同步选择，在应用 CMake 中设置基于 `${CMAKE_CURRENT_SOURCE_DIR}` 的路径；`-D` 值仅保存在本机构建缓存。切回默认可传 `-DBETAROBOT_HAL_DIR= -DBETAROBOT_BSP_MAP_DIR=`。更换板型不要复用其他 MCU 的 CubeMX 工程。

使用 CubeMX 的 CMake 导出，保留 `cmake/stm32cubemx/CMakeLists.txt` 中的 `MX_Application_Src`、`MX_Include_Dirs`、`MX_Defines_Syms` 和驱动/中间件源码清单。板级固定特性在 `board_config/<板型>/bsp_board.h`；应用映射包含此头，按实际外设修改 HAL 头文件、枚举、句柄、通道和 `BSPInit`。自行生成 HAL 时须保留应用入口 `function_in_main_c()` 及所需的 TIM、USB、RTOS 回调；不要重复定义这些入口。复制框架自带的工程时启用 `BSP_TIM`、`BSP_USB`。

## 依赖和编译策略

```cmake
cmake_minimum_required(VERSION 3.25)
cmake_path(GET CMAKE_CURRENT_SOURCE_DIR FILENAME APP_NAME)
project("${APP_NAME}" LANGUAGES C CXX ASM)
add_subdirectory(BetaRobot)
add_executable(${PROJECT_NAME} app/app.c)
target_include_directories(${PROJECT_NAME} PRIVATE app)
set(BETAROBOT_BOARD DM_MC02)
betarobot_use(DRV_BMI088 LIB_IMU_ESKF DRV_DMMOTOR DRV_SBUS LIB_AXIS_PID_LITE LIB_TRAJ)
betarobot_firmware(${PROJECT_NAME} DISASSEMBLY READELF)
betarobot_jsf_av(${PROJECT_NAME} WARNINGS STACK_USAGE)
```

每个应用目录一个固件。`betarobot_use()` 可多次调用，参数不带 `_USED`；模块在 `bsp`、`hal`、`lib`、`drv` 的 `CMakeLists.txt` 中登记。框架解析传递依赖，选择源文件，通过 `target_compile_definitions` 向同一固件传递开关，不生成配置头，不启用的开关不定义。串口、查表精度等参数由应用调用 `target_compile_definitions` 指定。`DISASSEMBLY` 和 `READELF` 可省略。`betarobot_jsf_av` 可不调用、列出部分规则或传 `ALL`，详见 `MyCMakeLists.md`。

`LIB_MALLOC` 需要 `Middlewares/Third_Party/umm_malloc`；`LIB_TFLM` 需要 `tflite-micro`、`CMSIS-NN` 和 `flatbuffers`。在应用根目录执行 `git -C BetaRobot submodule update --init Middlewares/Third_Party/<名称>`，构建不会主动联网。

## 本机设置

`python3 BetaRobot/scripts/init_app.py --check` 查看应用和框架 Git 配置来源及 hook 文件。`--git-lf` 在复制模板时显式设置应用仓库本地 `core.autocrlf=input`、`core.eol=lf`，不改全局配置或现有文件。Git 不同步 `.git/config`、本地 hooks、工具链、PATH、OpenOCD/udev 权限和 CMake 缓存。旧时间戳 hook 已废弃；旧克隆仅在 `core.hooksPath` 指向 `.githooks` 时才需取消该本地值。

提交到应用的 `.gitattributes` 管理该仓库的文本 LF 和二进制例外，不替子模块配置 Git。`.editorconfig` 和 `.vscode/settings.json` 建议编辑器使用 UTF-8/LF，编译器也显式使用 UTF-8。Git 的 `i18n.*Encoding` 只涉及提交信息，不转换源文件编码。
