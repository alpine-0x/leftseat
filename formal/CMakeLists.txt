# Formal Verification Suite: CBMC 6.6.0 (4 Harnesses) + Z3 4.13.3 (4 Theorems)

# 1. Z3 4.13.3 Unbounded SMT Theorems
find_path(Z3_INCLUDE_DIR NAMES z3++.h)
find_library(Z3_LIBRARY NAMES z3)

if(Z3_INCLUDE_DIR AND Z3_LIBRARY)
    add_executable(verify_z3_theorems
        z3/verify_z3_theorems.cpp
    )
    target_include_directories(verify_z3_theorems PRIVATE "${Z3_INCLUDE_DIR}")
    target_link_libraries(verify_z3_theorems PRIVATE "${Z3_LIBRARY}")
    leftseat_apply_cpp20_flags(verify_z3_theorems)
    target_compile_options(verify_z3_theorems PRIVATE -Werror)

    add_test(NAME verify_z3_theorems COMMAND verify_z3_theorems)
else()
    message(FATAL_ERROR "libz3-dev (z3++.h / libz3) is required when LEFTSEAT_ENABLE_FORMAL=ON")
endif()

# 2. CBMC 6.6.0 Bounded Model Checking Harnesses over Production DAL-A C11 Sources
find_program(LEFTSEAT_CBMC_EXECUTABLE NAMES cbmc)
if(LEFTSEAT_CBMC_EXECUTABLE)
    set(LEFTSEAT_CBMC_COMMON_FLAGS
        -I "${CMAKE_SOURCE_DIR}/cpp/include"
        "-D__builtin_isfinite(x)=_Generic((x), float: __CPROVER_isfinitef(x), default: __CPROVER_isfinited(x))"
        --bounds-check
        --pointer-check
        --signed-overflow-check
        --float-overflow-check
        --nan-check
        --unwind 20
        --slice-formula
    )

    add_test(
        NAME proof_actuator_interlocks
        COMMAND "${LEFTSEAT_CBMC_EXECUTABLE}"
            ${LEFTSEAT_CBMC_COMMON_FLAGS}
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_actuator_interlocks.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_actuators.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )

    add_test(
        NAME proof_mvs_single_fault
        COMMAND "${LEFTSEAT_CBMC_EXECUTABLE}"
            ${LEFTSEAT_CBMC_COMMON_FLAGS}
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_mvs_single_fault.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_mvs_simplex.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_actuators.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )

    add_test(
        NAME proof_simplex_dual_fault
        COMMAND "${LEFTSEAT_CBMC_EXECUTABLE}"
            ${LEFTSEAT_CBMC_COMMON_FLAGS}
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_simplex_dual_fault.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_mvs_simplex.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc_actuators.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/fcc.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )

    add_test(
        NAME proof_adahrs_nan_freedom
        COMMAND "${LEFTSEAT_CBMC_EXECUTABLE}"
            ${LEFTSEAT_CBMC_COMMON_FLAGS}
            "${CMAKE_SOURCE_DIR}/formal/cbmc/proof_adahrs_nan_freedom.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/fcc/adahrs_voter.c"
            "${CMAKE_SOURCE_DIR}/cpp/src/bus/bus_helpers.c"
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
else()
    message(WARNING "cbmc executable not found; CBMC proof CTests will not be registered")
endif()
