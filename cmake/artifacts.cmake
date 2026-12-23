function(betarobot_artifacts target)
    set(out "$<TARGET_FILE_DIR:${target}>")
    add_custom_command(TARGET ${target} POST_BUILD
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${target}>
        COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${target}> "${out}/${target}.hex"
        COMMAND ${CMAKE_OBJCOPY} -O binary -S $<TARGET_FILE:${target}> "${out}/${target}.bin"
        VERBATIM)
    if(FW_DISASSEMBLY)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_OBJDUMP} -d -S $<TARGET_FILE:${target}> > "${out}/${target}.lst" VERBATIM)
    endif()
    if(FW_READELF)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} "-DREADELF=${CMAKE_READELF}" "-DELF=$<TARGET_FILE:${target}>"
                "-DOUTPUT_DIR=${CMAKE_CURRENT_BINARY_DIR}/readelf/${target}/$<CONFIG>"
                -P "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/readelf.cmake" VERBATIM)
    endif()
    configure_file("${board_dir}/${BETAROBOT_BOARD}.svd" debug/device.svd COPYONLY)
    foreach(config IN ITEMS openocd_daplink.cfg openocd_rtt.cfg)
        configure_file("${board_dir}/${config}" "debug/${config}" COPYONLY)
    endforeach()
    find_program(OPENOCD_PROGRAM openocd)
    if(OPENOCD_PROGRAM)
        add_custom_target(download_dap COMMAND "${OPENOCD_PROGRAM}" -f "${board_dir}/openocd_daplink.cfg"
            -c "program {$<TARGET_FILE:${target}>} verify reset exit" DEPENDS ${target} VERBATIM)
    else()
        add_custom_target(download_dap COMMAND ${CMAKE_COMMAND} -E echo "OpenOCD not found in PATH"
            COMMAND ${CMAKE_COMMAND} -E false)
    endif()
endfunction()
