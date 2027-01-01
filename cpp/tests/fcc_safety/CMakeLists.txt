add_executable(test_zero_heap_dal_a
    test_zero_heap_dal_a.c
)

target_link_libraries(test_zero_heap_dal_a PRIVATE
    leftseat_fcc_dal_a
    leftseat_bus
    m
)

leftseat_apply_dal_a_c_flags(test_zero_heap_dal_a)

# ASan/LSan intercepts malloc directly and cannot be combined with -Wl,--wrap=malloc
string(FIND "${CMAKE_C_FLAGS} ${CMAKE_CXX_FLAGS}" "fsanitize=address" _leftseat_has_asan)
if(_leftseat_has_asan EQUAL -1)
    target_compile_definitions(test_zero_heap_dal_a PRIVATE LEFTSEAT_USE_MALLOC_WRAP=1)
    target_link_options(test_zero_heap_dal_a PRIVATE
        -Wl,--wrap=malloc
        -Wl,--wrap=calloc
        -Wl,--wrap=realloc
        -Wl,--wrap=free
    )
endif()

add_test(NAME test_zero_heap_dal_a COMMAND test_zero_heap_dal_a)

add_executable(test_zero_cheat_boundary
    test_zero_cheat_boundary.cpp
)

leftseat_apply_cpp20_flags(test_zero_cheat_boundary)

target_compile_definitions(test_zero_cheat_boundary PRIVATE
    LEFTSEAT_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    LEFTSEAT_CMAKE_BINARY_DIR="${CMAKE_BINARY_DIR}"
    LEFTSEAT_BUS_LIB="$<TARGET_FILE:leftseat_bus>"
    LEFTSEAT_FCC_LIB="$<TARGET_FILE:leftseat_fcc_dal_a>"
    LEFTSEAT_PILOT_LIB="${CMAKE_BINARY_DIR}/cpp/src/pilot/libleftseat_pilot.a"
)

add_dependencies(test_zero_cheat_boundary leftseat_bus leftseat_fcc_dal_a)

add_test(NAME test_zero_cheat_boundary COMMAND test_zero_cheat_boundary)
