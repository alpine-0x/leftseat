if(EMSCRIPTEN)
    add_executable(leftseat_wasm wasm/main.cpp)
    leftseat_apply_cpp20_flags(leftseat_wasm)
    target_include_directories(leftseat_wasm PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(leftseat_wasm PRIVATE
        leftseat_sim
        leftseat_pilot
        leftseat_fcc_dal_a
        leftseat_chart
        leftseat_bus
    )
    set_target_properties(leftseat_wasm PROPERTIES
        OUTPUT_NAME "leftseat_wasm"
        SUFFIX ".js"
    )

    set(_wasm_embed_flags "")
    list(APPEND _wasm_embed_flags
        "SHELL:--embed-file ${CMAKE_SOURCE_DIR}/data/aircraft/c172p/c172p.xml@/data/aircraft/c172p/c172p.xml"
        "SHELL:--embed-file ${CMAKE_SOURCE_DIR}/data/aircraft/engine/eng_io320.xml@/data/aircraft/engine/eng_io320.xml"
        "SHELL:--embed-file ${CMAKE_SOURCE_DIR}/data/aircraft/engine/prop_75in2f.xml@/data/aircraft/engine/prop_75in2f.xml"
        "SHELL:--embed-file ${CMAKE_SOURCE_DIR}/data/terrain/norcal_srtm.bin@/data/terrain/norcal_srtm.bin"
        "SHELL:--embed-file ${CMAKE_SOURCE_DIR}/data/terrain/emergency_fields.json@/data/terrain/emergency_fields.json"
    )

    file(GLOB _leftseat_airport_files CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/data/airports/*.json")
    list(SORT _leftseat_airport_files)
    foreach(_ap_file IN LISTS _leftseat_airport_files)
        get_filename_component(_ap_name "${_ap_file}" NAME)
        list(APPEND _wasm_embed_flags "SHELL:--embed-file ${_ap_file}@/data/airports/${_ap_name}")
    endforeach()

    target_link_options(leftseat_wasm PRIVATE
        ${_wasm_embed_flags}
        "-sUSE_ZLIB=1"
        "-sFORCE_FILESYSTEM=1"
        "-sMODULARIZE=1"
        "-sEXPORT_ES6=1"
        "-sEXPORT_NAME=LeftSeatWasm"
        "-sENVIRONMENT=worker"
        "-sALLOW_MEMORY_GROWTH=1"
        "-sINITIAL_MEMORY=134217728"
        "-sEXPORTED_FUNCTIONS=_leftseat_wasm_init,_leftseat_wasm_step,_leftseat_wasm_apply_lscb,_leftseat_wasm_get_lsfb_ptr,_leftseat_wasm_get_lsfb_len,_leftseat_wasm_get_lswb_ptr,_leftseat_wasm_get_lswb_len,_leftseat_wasm_get_world_seq,_malloc,_free"
        "-sEXPORTED_RUNTIME_METHODS=HEAPU8,UTF8ToString,stringToUTF8,ccall,lengthBytesUTF8"
    )

    add_custom_command(TARGET leftseat_wasm POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/web/public/wasm"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE_DIR:leftseat_wasm>/leftseat_wasm.js"
            "${CMAKE_SOURCE_DIR}/web/public/wasm/leftseat_wasm.js"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE_DIR:leftseat_wasm>/leftseat_wasm.wasm"
            "${CMAKE_SOURCE_DIR}/web/public/wasm/leftseat_wasm.wasm"
        COMMENT "Publishing leftseat_wasm.{js,wasm} to web/public/wasm/"
    )
else()
    find_package(ZLIB REQUIRED)
    find_package(Threads REQUIRED)

    add_executable(leftseat_server server/main.cpp)
    leftseat_apply_cpp20_flags(leftseat_server)
    target_include_directories(leftseat_server PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(leftseat_server PRIVATE
        leftseat_sim
        leftseat_pilot
        leftseat_fcc_dal_a
        leftseat_chart
        leftseat_bus
        Threads::Threads
    )

    add_executable(leftseat_export export/main.cpp)
    leftseat_apply_cpp20_flags(leftseat_export)
    target_include_directories(leftseat_export PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    target_link_libraries(leftseat_export PRIVATE
        leftseat_sim
        leftseat_pilot
        leftseat_fcc_dal_a
        leftseat_chart
        leftseat_bus
        ZLIB::ZLIB
        Threads::Threads
    )

    add_executable(leftseat_import_apt import_apt/main.cpp)
    leftseat_apply_cpp20_flags(leftseat_import_apt)
    target_link_libraries(leftseat_import_apt PRIVATE
        leftseat_bus
        leftseat_chart
        nlohmann_json::nlohmann_json
    )
endif()
