include_guard(GLOBAL)

include(CheckCCompilerFlag)

function(leftseat_apply_dal_a_c_flags target_name)
    target_compile_features(${target_name} PRIVATE c_std_11)
    target_compile_options(${target_name} PRIVATE
        -std=c11
        -Wall
        -Wextra
        -Werror
        -pedantic-errors
        -Wconversion
        -Wdouble-promotion
        -Wshadow
        -Wstrict-prototypes
        -Wmissing-prototypes
        -Wold-style-definition
        -Wundef
        -Wcast-qual
        -Wcast-align
        -Wwrite-strings
        -Wformat=2
        -Wformat-security
        -Wswitch-enum
        -Wimplicit-fallthrough
        -fno-common
        -fno-fast-math
    )

    check_c_compiler_flag("-Wvla" LEFTSEAT_HAS_WVLA)
    if(LEFTSEAT_HAS_WVLA)
        target_compile_options(${target_name} PRIVATE -Wvla)
    endif()

    check_c_compiler_flag("-fno-math-errno" LEFTSEAT_HAS_FNO_MATH_ERRNO)
    if(LEFTSEAT_HAS_FNO_MATH_ERRNO)
        target_compile_options(${target_name} PRIVATE -fno-math-errno)
    endif()

    if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
        target_compile_options(${target_name} PRIVATE
            -Wstack-usage=4096
            -fstack-usage
        )
    endif()
endfunction()

function(leftseat_apply_cpp20_flags target_name)
    target_compile_features(${target_name} PRIVATE cxx_std_20)
    target_compile_options(${target_name} PRIVATE
        -Wall
        -Wextra
        -Werror
        -Wpedantic
        -Wshadow
        -Wnon-virtual-dtor
        -Wold-style-cast
        -Wcast-align
        -Woverloaded-virtual
        -Wimplicit-fallthrough
        -Wformat=2
        -Wnull-dereference
        -fno-fast-math
    )
endfunction()
