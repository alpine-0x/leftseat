include_guard(GLOBAL)

option(LEFTSEAT_ENABLE_COVERAGE_MCDC "Enable Clang 19 MC/DC instrumentation" OFF)

function(_leftseat_collect_first_party_targets dir out_var)
    get_property(_sub_dirs DIRECTORY "${dir}" PROPERTY SUBDIRECTORIES)
    foreach(_sub IN LISTS _sub_dirs)
        if(_sub MATCHES "/_deps(/|$)")
            continue()
        endif()
        _leftseat_collect_first_party_targets("${_sub}" "${out_var}")
    endforeach()

    get_property(_src_dir DIRECTORY "${dir}" PROPERTY SOURCE_DIR)
    set(_acc "${${out_var}}")
    if(_src_dir MATCHES "^${CMAKE_SOURCE_DIR}/cpp(/|$)")
        get_property(_tgts DIRECTORY "${dir}" PROPERTY BUILDSYSTEM_TARGETS)
        foreach(_t IN LISTS _tgts)
            get_target_property(_imported "${_t}" IMPORTED)
            if(_imported)
                continue()
            endif()
            get_target_property(_type "${_t}" TYPE)
            if(_type MATCHES "^(STATIC_LIBRARY|SHARED_LIBRARY|MODULE_LIBRARY|OBJECT_LIBRARY|EXECUTABLE)$")
                list(APPEND _acc "${_t}")
            endif()
        endforeach()
    endif()
    set(${out_var} "${_acc}" PARENT_SCOPE)
endfunction()

function(_leftseat_apply_mcdc_deferred)
    if(NOT LEFTSEAT_ENABLE_COVERAGE_MCDC)
        return()
    endif()

    set(_targets "")
    _leftseat_collect_first_party_targets("${CMAKE_SOURCE_DIR}" _targets)
    list(REMOVE_DUPLICATES _targets)

    foreach(_t IN LISTS _targets)
        target_compile_options(${_t} PRIVATE
            -O0
            -g
            -fprofile-instr-generate
            -fcoverage-mapping
            -fcoverage-mcdc
        )
        get_target_property(_type "${_t}" TYPE)
        if(_type STREQUAL "STATIC_LIBRARY")
            target_link_options(${_t} INTERFACE -fprofile-instr-generate)
        elseif(_type MATCHES "^(EXECUTABLE|SHARED_LIBRARY|MODULE_LIBRARY)$")
            target_link_options(${_t} PRIVATE -fprofile-instr-generate)
        endif()
    endforeach()
endfunction()

if(LEFTSEAT_ENABLE_COVERAGE_MCDC)
    if(NOT CMAKE_C_COMPILER_ID MATCHES "Clang" OR NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        message(FATAL_ERROR "LEFTSEAT_ENABLE_COVERAGE_MCDC requires Clang >= 19 (found C=${CMAKE_C_COMPILER_ID}, CXX=${CMAKE_CXX_COMPILER_ID})")
    endif()
    if(CMAKE_C_COMPILER_VERSION VERSION_LESS 19.0 OR CMAKE_CXX_COMPILER_VERSION VERSION_LESS 19.0)
        message(FATAL_ERROR "LEFTSEAT_ENABLE_COVERAGE_MCDC requires Clang >= 19 (found C=${CMAKE_C_COMPILER_VERSION}, CXX=${CMAKE_CXX_COMPILER_VERSION})")
    endif()

    cmake_language(DEFER DIRECTORY "${CMAKE_SOURCE_DIR}" CALL _leftseat_apply_mcdc_deferred)
endif()
