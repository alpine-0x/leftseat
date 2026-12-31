add_library(leftseat_chart STATIC
    geo.cpp
    nav.cpp
    airport.cpp
    obstacles.cpp
    terrain.cpp
    airspace.cpp
    procedures.cpp
    tracon.cpp
    weight_balance.cpp
    radio.cpp
    chart_world.cpp
    lsrb_codec.cpp
)

target_include_directories(leftseat_chart PUBLIC
    "${CMAKE_SOURCE_DIR}/cpp/include"
)

target_link_libraries(leftseat_chart
    PUBLIC
        leftseat_bus
        nlohmann_json::nlohmann_json
)

leftseat_apply_cpp20_flags(leftseat_chart)
target_compile_options(leftseat_chart PRIVATE -Werror)
