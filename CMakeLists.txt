cmake_minimum_required(VERSION 3.25)

include(cmake/extract-cubemx-vars.cmake)
include(cmake/modules.cmake)
include(cmake/board.cmake)
include(cmake/jsf-av.cmake)
include(cmake/artifacts.cmake)

function(betarobot_firmware target)
    cmake_parse_arguments(FW "DISASSEMBLY;READELF" "" "" ${ARGN})
    if(FW_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR "Unknown firmware options: ${FW_UNPARSED_ARGUMENTS}")
    endif()
    set(BETAROBOT_ROOT "${CMAKE_CURRENT_FUNCTION_LIST_DIR}")
    get_target_property(app_sources ${target} SOURCES)
    betarobot_board(${target})
    betarobot_modules(${target})
    set_property(TARGET ${target} PROPERTY BETAROBOT_FIRST_PARTY
        ${app_sources} ${framework_sources} "${map_dir}/bsp_map.c")
    set_target_properties(${target} PROPERTIES
        SUFFIX .elf C_STANDARD 23 C_STANDARD_REQUIRED ON C_EXTENSIONS OFF
        CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF
        EXPORT_COMPILE_COMMANDS ON LINK_DEPENDS "${linker_script}"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>")
    target_compile_options(${target} PRIVATE ${mcu_flags} -Wall -fdata-sections -ffunction-sections
        "$<$<COMPILE_LANGUAGE:C,CXX>:-finput-charset=UTF-8;-fexec-charset=UTF-8>"
        "$<$<CONFIG:Debug>:-Og;-g;-gdwarf-2>" $<$<CONFIG:Release>:-Os>
        "$<$<COMPILE_LANGUAGE:CXX>:-fno-threadsafe-statics;-fno-unwind-tables;-fno-asynchronous-unwind-tables;-fno-use-cxa-atexit>"
        "$<$<COMPILE_LANGUAGE:ASM>:SHELL:-x assembler-with-cpp>")
    set_property(SOURCE "${BETAROBOT_ROOT}/lib/lib_ipm/lib_ipm.c" APPEND PROPERTY
        COMPILE_OPTIONS "$<$<CONFIG:Release>:-O2;-fno-math-errno>")
    target_link_options(${target} PRIVATE ${mcu_flags} -specs=nano.specs "-T${linker_script}"
        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/$<CONFIG>/${target}.map,--cref"
        -Wl,--gc-sections -Wl,--print-memory-usage)
    target_link_libraries(${target} PRIVATE c m nosys)
    betarobot_artifacts(${target})
endfunction()
