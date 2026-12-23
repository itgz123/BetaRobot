file(MAKE_DIRECTORY "${OUTPUT_DIR}")
cmake_path(GET ELF FILENAME filename)
cmake_path(REMOVE_EXTENSION ELF LAST_ONLY OUTPUT_VARIABLE stem)
file(WRITE "${stem}_readelf_err.txt" "")
foreach(dump IN ITEMS all abbrev addr aranges cu_index decodedline frames frames-interp
        gdb_index info loc macro pubnames pubtypes Ranges rawline str str-offsets
        trace_abbrev trace_aranges trace_info)
    set(option "--debug-dump=${dump}")
    if(dump STREQUAL "all")
        set(option -aW)
    endif()
    execute_process(COMMAND "${READELF}" "${option}" "${ELF}"
        OUTPUT_FILE "${OUTPUT_DIR}/${filename}_${dump}.txt" ERROR_VARIABLE diagnostics
        RESULT_VARIABLE result)
    file(APPEND "${stem}_readelf_err.txt" "${diagnostics}")
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "readelf ${option} failed: ${diagnostics}")
    endif()
endforeach()
