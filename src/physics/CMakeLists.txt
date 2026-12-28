find_package(Threads REQUIRED)
add_library(hako-offscreen-renderer STATIC offscreen_renderer.cpp)
set_target_properties(hako-offscreen-renderer PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    CXX_VISIBILITY_PRESET hidden
    VISIBILITY_INLINES_HIDDEN ON)
target_compile_features(hako-offscreen-renderer PUBLIC cxx_std_20)
target_compile_definitions(hako-offscreen-renderer PRIVATE HAKO_MUJOCO_ROBOTS_ENABLE_OFFSCREEN_RENDERER)
get_filename_component(robots_include "${CMAKE_CURRENT_SOURCE_DIR}/../../include" ABSOLUTE)
target_include_directories(hako-offscreen-renderer
    PUBLIC "${robots_include}" "${HAKONIWA_SENSOR_ADAPTER_ROOT}/include"
    PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_link_libraries(hako-offscreen-renderer PRIVATE mujoco::mujoco Threads::Threads)
if(APPLE)
    target_link_libraries(hako-offscreen-renderer PRIVATE "-framework OpenGL")
elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(OpenGL REQUIRED COMPONENTS EGL)
    target_link_libraries(hako-offscreen-renderer PRIVATE OpenGL::EGL)
else()
    message(FATAL_ERROR "Offscreen rendering requires macOS or Linux")
endif()
