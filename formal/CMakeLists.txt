# Formal Verification Suite: CBMC 6.6.0 (7 Harnesses + 7 Vacuity Checks) + Z3 4.13.3 (9 Theorems)

find_package(Python3 REQUIRED COMPONENTS Interpreter)

# 1. Z3 4.13.3 Unbounded SMT & Differential Theorems
find_path(Z3_INCLUDE_DIR NAMES z3++.h)
find_library(Z3_LIBRARY NAMES z3)

if(Z3_INCLUDE_DIR AND Z3_LIBRARY)
    add_executable(verify_z3_theorems
        z3/verify_z3_theorems.cpp
    )
    target_include_directories(verify_z3_theorems
        PRIVATE
            "${CMAKE_SOURCE_DIR}/cpp/include"
    )
    target_include_directories(verify_z3_theorems
        SYSTEM PRIVATE
            "${Z3_INCLUDE_DIR}"
    )
    target_link_libraries(verify_z3_theorems
        PRIVATE
            leftseat_fcc_dal_a
            leftseat_pilot
            leftseat_chart
            leftseat_bus
            "${Z3_LIBRARY}"
    )
    leftseat_apply_cpp20_flags(verify_z3_theorems)
    target_compile_options(verify_z3_theorems PRIVATE -Werror)

    add_test(NAME verify_z3_theorems COMMAND verify_z3_theorems)
else()
    message(FATAL_ERROR "libz3-dev (z3++.h / libz3) is required when LEFTSEAT_ENABLE_FORMAL=ON")
endif()

# 2. CBMC 6.6.0 Bounded Model Checking Harnesses over Production DAL-A C11 Sources
find_program(LEFTSEAT_CBMC_EXECUTABLE NAMES cbmc)
if(LEFTSEAT_CBMC_EXECUTABLE)
    set(LEFTSEAT_CBMC_PREPROC_FLAGS
        -I "${CMAKE_SOURCE_DIR}/cpp/include"
        "-D__builtin_isfinite(x)=_Generic((x), float: __CPROVER_isfinitef(x), default: __CPROVER_isfinited(x))"
        "-D__builtin_nanf(s)=(*(const float *)(const unsigned int[]){0x7fc00000u})"
    )

    execute_process(
        COMMAND "${LEFTSEAT_CBMC_EXECUTABLE}" --help
        OUTPUT_VARIABLE LEFTSEAT_CBMC_HELP_OUT
        ERROR_VARIABLE LEFTSEAT_CBMC_HELP_ERR
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    set(LEFTSEAT_CBMC_HELP_TEXT "${LEFTSEAT_CBMC_HELP_OUT}\n${LEFTSEAT_CBMC_HELP_ERR}")

    set(LEFTSEAT_CBMC_CHECK_FLAGS
        --bounds-check
        --pointer-check
        --div-by-zero-check
        --signed-overflow-check
        --unsigned-overflow-check
        --conversion-check
        --undefined-shift-check
        --float-overflow-check
        --nan-check
        --slice-formula
    )
    foreach(_opt_cbmc_flag IN ITEMS
        --pointer-primitive-check
        --pointer-overflow-check
        --float-div-by-zero-check
        --enum-range-check
    )
        string(FIND "${LEFTSEAT_CBMC_HELP_TEXT}" "${_opt_cbmc_flag}" _cbmc_flag_pos)
        if(NOT _cbmc_flag_pos EQUAL -1)
            list(APPEND LEFTSEAT_CBMC_CHECK_FLAGS "${_opt_cbmc_flag}")
        else()
            message(STATUS "CBMC does not support ${_opt_cbmc_flag}; omitting")
        endif()
    endforeach()
    message(STATUS "CBMC check flags: ${LEFTSEAT_CBMC_CHECK_FLAGS}")

    function(leftseat_add_cbmc_proof)
        cmake_parse_arguments(ARG "" "NAME;UNWIND;OBJECT_BITS;SCENARIOS" "SOURCES" ${ARGN})
        if(NOT ARG_NAME OR NOT ARG_UNWIND OR NOT ARG_SOURCES)
            message(FATAL_ERROR "leftseat_add_cbmc_proof requires NAME, UNWIND, and SOURCES")
        endif()

        set(_obj_bits_flags)
        if(DEFINED ARG_OBJECT_BITS AND NOT "${ARG_OBJECT_BITS}" STREQUAL "")
            set(_obj_bits_flags --object-bits "${ARG_OBJECT_BITS}")
        endif()

        if(DEFINED ARG_SCENARIOS AND ARG_SCENARIOS GREATER 1)
            add_test(
                NAME "proof_${ARG_NAME}"
                COMMAND "${Python3_EXECUTABLE}"
                    "${CMAKE_SOURCE_DIR}/formal/cbmc/check_cbmc_cover.py"
                    --mode proof
                    --scenarios "${ARG_SCENARIOS}"
                    --cbmc "${LEFTSEAT_CBMC_EXECUTABLE}"
                    --
                    ${LEFTSEAT_CBMC_PREPROC_FLAGS}
                    ${LEFTSEAT_CBMC_CHECK_FLAGS}
                    --unwind "${ARG_UNWIND}"
                    --unwinding-assertions
                    ${_obj_bits_flags}
                    ${ARG_SOURCES}
                WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            )
            add_test(
                NAME "vacuity_${ARG_NAME}"
                COMMAND "${Python3_EXECUTABLE}"
                    "${CMAKE_SOURCE_DIR}/formal/cbmc/check_cbmc_cover.py"
                    --mode cover
                    --scenarios "${ARG_SCENARIOS}"
                    --cbmc "${LEFTSEAT_CBMC_EXECUTABLE}"
                    --
                    ${LEFTSEAT_CBMC_PREPROC_FLAGS}
                    -DLEFTSEAT_CBMC_COVER
                    --cover cover
                    --unwind "${ARG_UNWIND}"
                    ${_obj_bits_flags}
                    --slice-formula
                    ${ARG_SOURCES}
                WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            )
        else()
            add_test(
                NAME "proof_${ARG_NAME}"
                COMMAND "${LEFTSEAT_CBMC_EXECUTABLE}"
                    ${LEFTSEAT_CBMC_PREPROC_FLAGS}
                    ${LEFTSEAT_CBMC_CHECK_FLAGS}
                    --unwind "${ARG_UNWIND}"
                    --unwinding-assertions
                    ${_obj_bits_flags}
                    ${ARG_SOURCES}
                WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            )

            add_test(
                NAME "vacuity_${ARG_NAME}"
                COMMAND "${Python3_EXECUTABLE}"
                    "${CMAKE_SOURCE_DIR}/formal/cbmc/check_cbmc_cover.py"
                    --cbmc "${LEFTSEAT_CBMC_EXECUTABLE}"
                    --
                    ${LEFTSEAT_CBMC_PREPROC_FLAGS}
                    -DLEFTSEAT_CBMC_COVER
                    --cover cover
                    --unwind "${ARG_UNWIND}"
                    ${_obj_bits_flags}
                    --slice-formula
                    ${ARG_SOURCES}
                WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            )
        endif()

        set_tests_properties("proof_${ARG_NAME}" "vacuity_${ARG_NAME}" PROPERTIES PROCESSORS 2)
    endfunction()

    leftseat_add_cbmc_proof(
        NAME actuator_interlocks
        UNWIND 4
        SOURCES
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_actuator_interlocks.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_actuators.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
    )

    leftseat_add_cbmc_proof(
        NAME mvs_single_fault
        UNWIND 5
        SOURCES
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_mvs_single_fault.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_mvs_simplex.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_actuators.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
    )

    leftseat_add_cbmc_proof(
        NAME simplex_dual_fault
        UNWIND 5
        SOURCES
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_simplex_dual_fault.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_mvs_simplex.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_actuators.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
    )

    leftseat_add_cbmc_proof(
        NAME adahrs_nan_freedom
        UNWIND 6
        SCENARIOS 6
        SOURCES
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_adahrs_nan_freedom.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/adahrs_voter.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
    )

    leftseat_add_cbmc_proof(
        NAME fcc_lanes_safety
        UNWIND 6
        SCENARIOS 10
        SOURCES
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_fcc_lanes_safety.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_lanes.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
    )

    leftseat_add_cbmc_proof(
        NAME fcc_end_to_end
        UNWIND 6
        OBJECT_BITS 9
        SCENARIOS 4
        SOURCES
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_fcc_end_to_end.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/adahrs_voter.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_lanes.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_mvs_simplex.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_actuators.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
    )

    leftseat_add_cbmc_proof(
        NAME bus_protocol_safety
        UNWIND 6
        OBJECT_BITS 12
        SOURCES
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_bus_protocol_safety.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
    )
else()
    message(WARNING "cbmc executable not found; CBMC proof CTests will not be registered")
endif()
