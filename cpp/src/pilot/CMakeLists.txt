add_library(leftseat_pilot STATIC
    estimator.cpp
    planner.cpp
    radio.cpp
    control/approach.cpp
    control/glide.cpp
    control/holding.cpp
    control/ifr_procedures.cpp
    control/ils.cpp
    control/lateral.cpp
    control/mixture.cpp
    control/takeoff.cpp
    control/taxi.cpp
    control/tecs.cpp
    control/traffic_avoidance.cpp
    executive/bt.cpp
    executive/checklists.cpp
    executive/emergencies.cpp
    executive/flight_mission.cpp
)

target_include_directories(leftseat_pilot PUBLIC
    "${CMAKE_SOURCE_DIR}/cpp/include"
)

target_link_libraries(leftseat_pilot
    PUBLIC
        leftseat_bus
        leftseat_chart
        leftseat_fcc_dal_a
)

leftseat_apply_cpp20_flags(leftseat_pilot)
target_compile_options(leftseat_pilot PRIVATE -Werror)
