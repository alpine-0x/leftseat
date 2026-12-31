add_library(leftseat_fcc_dal_a STATIC
    adahrs_voter.c
    fcc_lanes.c
    fcc_mvs_simplex.c
    fcc_actuators.c
    fcc.c
)

target_include_directories(leftseat_fcc_dal_a PUBLIC
    "${CMAKE_SOURCE_DIR}/cpp/include"
)

# Zero-Cheat Hardware Boundary: ONLY leftseat_bus and m
target_link_libraries(leftseat_fcc_dal_a PUBLIC
    leftseat_bus
    m
)

leftseat_apply_dal_a_c_flags(leftseat_fcc_dal_a)
