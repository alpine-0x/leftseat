include_guard(GLOBAL)

option(LEFTSEAT_STATIC_ANALYSIS "Enable clang-tidy static analysis on first-party targets" OFF)

find_program(LEFTSEAT_CLANG_TIDY NAMES clang-tidy-19 clang-tidy)
find_program(LEFTSEAT_CPPCHECK NAMES cppcheck)

if(LEFTSEAT_STATIC_ANALYSIS)
    if(LEFTSEAT_CLANG_TIDY)
        set(CMAKE_C_CLANG_TIDY "${LEFTSEAT_CLANG_TIDY}")
        set(CMAKE_CXX_CLANG_TIDY "${LEFTSEAT_CLANG_TIDY}")
        message(STATUS "StaticAnalysis enabled with clang-tidy: ${LEFTSEAT_CLANG_TIDY}")
    else()
        message(WARNING "LEFTSEAT_STATIC_ANALYSIS=ON, but clang-tidy-19/clang-tidy was not found")
    endif()
endif()
