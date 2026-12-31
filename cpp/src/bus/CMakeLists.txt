add_library(leftseat_bus STATIC
    bus_helpers.c
)

target_include_directories(leftseat_bus PUBLIC
    "${CMAKE_SOURCE_DIR}/cpp/include"
)

leftseat_apply_dal_a_c_flags(leftseat_bus)
target_link_libraries(leftseat_bus PRIVATE m)
