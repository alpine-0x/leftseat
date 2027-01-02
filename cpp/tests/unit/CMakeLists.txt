find_package(ZLIB REQUIRED)

function(leftseat_add_unit_test target_name source_file)
    add_executable(${target_name} ${source_file})
    leftseat_apply_cpp20_flags(${target_name})
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(${target_name} PRIVATE
        LEFTSEAT_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    )
    target_link_libraries(${target_name} PRIVATE ${ARGN})
    add_test(
        NAME ${target_name}
        COMMAND ${target_name}
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
endfunction()

leftseat_add_unit_test(test_chart_world
    test_chart_world.cpp
    leftseat_chart
    leftseat_bus
)

leftseat_add_unit_test(test_sim_physics
    test_sim_physics.cpp
    leftseat_sim
    leftseat_chart
    leftseat_bus
)

leftseat_add_unit_test(test_triplex_fcc_dal_a
    test_triplex_fcc_dal_a.cpp
    leftseat_fcc_dal_a
    leftseat_bus
    m
)

leftseat_add_unit_test(test_lsrb_binary_protocol
    test_lsrb_binary_protocol.cpp
    leftseat_sim
    leftseat_pilot
    leftseat_chart
    leftseat_fcc_dal_a
    leftseat_bus
    ZLIB::ZLIB
)

leftseat_add_unit_test(test_dal_a_mcdc_complete
    test_dal_a_mcdc_complete.cpp
    leftseat_fcc_dal_a
    leftseat_bus
    m
)

leftseat_add_unit_test(test_pilot_estimator
    test_pilot_estimator.cpp
    leftseat_pilot
    leftseat_chart
    leftseat_fcc_dal_a
    leftseat_bus
)

leftseat_add_unit_test(test_pilot_gnc_controllers
    test_pilot_gnc_controllers.cpp
    leftseat_pilot
    leftseat_chart
    leftseat_fcc_dal_a
    leftseat_bus
)

leftseat_add_unit_test(test_pilot_planner_and_traffic
    test_pilot_planner_and_traffic.cpp
    leftseat_pilot
    leftseat_chart
    leftseat_fcc_dal_a
    leftseat_bus
)

leftseat_add_unit_test(test_protocol_fuzz_robustness
    test_protocol_fuzz_robustness.cpp
    leftseat_sim
    leftseat_pilot
    leftseat_chart
    leftseat_fcc_dal_a
    leftseat_bus
    ZLIB::ZLIB
)

leftseat_add_unit_test(test_type_safety
    test_type_safety.cpp
    leftseat_sim
    leftseat_pilot
    leftseat_chart
    leftseat_fcc_dal_a
    leftseat_bus
)
