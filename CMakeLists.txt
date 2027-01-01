cmake_minimum_required(VERSION 3.24)

project(leftseat
    VERSION 4.0.0
    DESCRIPTION "LeftSeat C11 DAL-A Triplex FCC, JSBSim C++20 Simulation, and WASM Cockpit"
    LANGUAGES C CXX
)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(LEFTSEAT_ENABLE_FORMAL "Enable formal verification targets (CBMC / Z3)" ON)
option(LEFTSEAT_BUILD_TESTS "Build native C/C++ unit and safety tests" ON)

enable_testing()

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(CompilerFlags)
include(Dependencies)

leftseat_setup_jsbsim()
leftseat_setup_nlohmann_json()

if(NOT EMSCRIPTEN)
    include(StaticAnalysis OPTIONAL)
    include(CoverageMCDC OPTIONAL)
endif()

# M1 core Pure C11 targets (always built)
add_subdirectory(cpp/src/bus)
add_subdirectory(cpp/src/fcc)

# M3-M5 C++20 & App targets (guarded by CMakeLists.txt existence)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cpp/src/chart/CMakeLists.txt")
    add_subdirectory(cpp/src/chart)
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cpp/src/sim/CMakeLists.txt")
    add_subdirectory(cpp/src/sim)
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cpp/src/pilot/CMakeLists.txt")
    add_subdirectory(cpp/src/pilot)
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cpp/apps/CMakeLists.txt")
    add_subdirectory(cpp/apps)
endif()

# Native-only tests & formal verification (excluded under Emscripten)
if(NOT EMSCRIPTEN)
    if(LEFTSEAT_BUILD_TESTS)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
        add_test(
            NAME verify_requirements_traceability
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/scripts/verify_traceability.py"
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        )

        if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cpp/tests/fcc_safety/CMakeLists.txt")
            add_subdirectory(cpp/tests/fcc_safety)
        endif()

        if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/cpp/tests/CMakeLists.txt")
            add_subdirectory(cpp/tests)
        endif()
    endif()

    if(LEFTSEAT_ENABLE_FORMAL AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/formal/CMakeLists.txt")
        add_subdirectory(formal)
    endif()
endif()
