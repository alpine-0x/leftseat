function(leftseat_add_checkride_test target_name source_file)
    add_executable(${target_name} ${source_file})
    leftseat_apply_cpp20_flags(${target_name})
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Werror)
    target_compile_definitions(${target_name} PRIVATE
        LEFTSEAT_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    )
    target_link_libraries(${target_name} PRIVATE
        leftseat_sim
        leftseat_pilot
        leftseat_chart
        leftseat_fcc_dal_a
        leftseat_bus
    )
    add_test(
        NAME ${target_name}
        COMMAND ${target_name}
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
endfunction()

leftseat_add_checkride_test(checkride_phase1_to_4 checkride_phase1_to_4.cpp)
leftseat_add_checkride_test(checkride_phase5_to_7 checkride_phase5_to_7.cpp)
leftseat_add_checkride_test(checkride_phase8_to_11 checkride_phase8_to_11.cpp)
leftseat_add_checkride_test(checkride_phase12_triplex_fcc checkride_phase12_triplex_fcc.cpp)
leftseat_add_checkride_test(checkride_phase13_all_weather checkride_phase13_all_weather.cpp)
