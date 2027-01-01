include_guard(GLOBAL)

include(FetchContent)

function(leftseat_mark_target_system_includes target_name)
    if(NOT TARGET "${target_name}")
        return()
    endif()
    get_target_property(_is_aliased "${target_name}" ALIASED_TARGET)
    if(_is_aliased)
        set(_real_target "${_is_aliased}")
    else()
        set(_real_target "${target_name}")
    endif()
    get_target_property(_inc_dirs "${_real_target}" INTERFACE_INCLUDE_DIRECTORIES)
    if(_inc_dirs)
        set_property(TARGET "${_real_target}" APPEND PROPERTY INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${_inc_dirs}")
    endif()
endfunction()

function(leftseat_setup_jsbsim)
    if(TARGET libJSBSim)
        leftseat_mark_target_system_includes(libJSBSim)
        return()
    endif()

    set(BUILD_PYTHON_MODULE OFF CACHE BOOL "Disable JSBSim Python module" FORCE)
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build static libraries" FORCE)
    set(BUILD_DOCS OFF CACHE BOOL "Disable JSBSim Doxygen docs" FORCE)
    set(SYSTEM_EXPAT OFF CACHE BOOL "Use JSBSim bundled expat" FORCE)
    set(BUILD_JULIA_PACKAGE OFF CACHE BOOL "Disable JSBSim Julia package" FORCE)
    set(BUILD_MATLAB_SFUNCTION OFF CACHE BOOL "Disable JSBSim Matlab S-Function" FORCE)
    set(INSTALL_JSBSIM_PYTHON_MODULE OFF CACHE BOOL "" FORCE)

    set(_jsbsim_local_dir "")
    if(DEFINED LEFTSEAT_JSBSIM_DIR AND EXISTS "${LEFTSEAT_JSBSIM_DIR}/CMakeLists.txt")
        set(_jsbsim_local_dir "${LEFTSEAT_JSBSIM_DIR}")
    elseif(DEFINED ENV{LEFTSEAT_JSBSIM_DIR} AND EXISTS "$ENV{LEFTSEAT_JSBSIM_DIR}/CMakeLists.txt")
        set(_jsbsim_local_dir "$ENV{LEFTSEAT_JSBSIM_DIR}")
    elseif(DEFINED ENV{HOME} AND EXISTS "$ENV{HOME}/.cache/projects/leftseat-4d5ba97d/deps/jsbsim/CMakeLists.txt")
        set(_jsbsim_local_dir "$ENV{HOME}/.cache/projects/leftseat-4d5ba97d/deps/jsbsim")
    endif()

    if(_jsbsim_local_dir)
        message(STATUS "Using local JSBSim v1.3.3 source: ${_jsbsim_local_dir}")
        add_subdirectory("${_jsbsim_local_dir}" "${CMAKE_BINARY_DIR}/_deps/jsbsim-build" EXCLUDE_FROM_ALL)
    else()
        message(STATUS "Fetching JSBSim v1.3.3 (66f7fafc07fe13e7ede9db20873030fed2881713)")
        FetchContent_Declare(
            jsbsim
            GIT_REPOSITORY https://github.com/JSBSim-Team/jsbsim.git
            GIT_TAG        66f7fafc07fe13e7ede9db20873030fed2881713
            GIT_SHALLOW    TRUE
        )
        FetchContent_GetProperties(jsbsim)
        if(NOT jsbsim_POPULATED)
            FetchContent_Populate(jsbsim)
            add_subdirectory("${jsbsim_SOURCE_DIR}" "${jsbsim_BINARY_DIR}" EXCLUDE_FROM_ALL)
        endif()
    endif()

    leftseat_mark_target_system_includes(libJSBSim)
endfunction()

function(leftseat_setup_nlohmann_json)
    if(TARGET nlohmann_json::nlohmann_json)
        leftseat_mark_target_system_includes(nlohmann_json::nlohmann_json)
        return()
    endif()

    find_package(nlohmann_json 3.11 QUIET)
    if(TARGET nlohmann_json::nlohmann_json)
        leftseat_mark_target_system_includes(nlohmann_json::nlohmann_json)
        return()
    endif()

    set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
    set(JSON_Install OFF CACHE BOOL "" FORCE)

    set(_json_local_dir "")
    if(DEFINED LEFTSEAT_NLOHMANN_JSON_DIR AND EXISTS "${LEFTSEAT_NLOHMANN_JSON_DIR}/CMakeLists.txt")
        set(_json_local_dir "${LEFTSEAT_NLOHMANN_JSON_DIR}")
    elseif(DEFINED ENV{LEFTSEAT_NLOHMANN_JSON_DIR} AND EXISTS "$ENV{LEFTSEAT_NLOHMANN_JSON_DIR}/CMakeLists.txt")
        set(_json_local_dir "$ENV{LEFTSEAT_NLOHMANN_JSON_DIR}")
    elseif(DEFINED ENV{HOME} AND EXISTS "$ENV{HOME}/.cache/projects/leftseat-4d5ba97d/deps/nlohmann_json/CMakeLists.txt")
        set(_json_local_dir "$ENV{HOME}/.cache/projects/leftseat-4d5ba97d/deps/nlohmann_json")
    endif()

    if(_json_local_dir)
        message(STATUS "Using local nlohmann_json: ${_json_local_dir}")
        add_subdirectory("${_json_local_dir}" "${CMAKE_BINARY_DIR}/_deps/nlohmann_json-build" EXCLUDE_FROM_ALL)
    else()
        FetchContent_Declare(
            nlohmann_json
            URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
            URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d
            DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        )
        FetchContent_MakeAvailable(nlohmann_json)
    endif()

    leftseat_mark_target_system_includes(nlohmann_json::nlohmann_json)
endfunction()
