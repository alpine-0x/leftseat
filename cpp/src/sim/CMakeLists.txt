add_library(leftseat_sim STATIC
    truth.cpp
    electrical.cpp
    engine_o320.cpp
    jsbsim_bridge.cpp
    instruments.cpp
    world.cpp
    atc_traffic.cpp
    examiner.cpp
    simulation.cpp
    scenarios.cpp
)

target_include_directories(leftseat_sim
    PUBLIC
        "${CMAKE_SOURCE_DIR}/cpp/include"
)

target_link_libraries(leftseat_sim
    PUBLIC
        leftseat_bus
        leftseat_chart
        libJSBSim
)

if(NOT EMSCRIPTEN)
    find_package(ZLIB REQUIRED)
    target_link_libraries(leftseat_sim PUBLIC ZLIB::ZLIB)

    find_package(Threads REQUIRED)
    target_link_libraries(leftseat_sim PRIVATE Threads::Threads)
endif()

leftseat_apply_cpp20_flags(leftseat_sim)
target_compile_options(leftseat_sim PRIVATE -Wall -Wextra -Werror)
