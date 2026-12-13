cmake_minimum_required(VERSION 3.20)

set(TB3_SIM_SOURCES
    main.cpp
    ${PROJECT_ROOT_DIR}/src/config/asset_manifest.cpp
    ${PROJECT_ROOT_DIR}/src/runtime/hakoniwa_asset_lifecycle.cpp
    ${PROJECT_ROOT_DIR}/src/robots/tb3/tb3_drive.cpp
    ${PROJECT_ROOT_DIR}/src/robots/tb3/tb3_hakoniwa_adapter.cpp
    ${PROJECT_ROOT_DIR}/src/robots/tb3/tb3_robot.cpp
    ${PROJECT_ROOT_DIR}/src/robots/tb3/tb3_runtime_config_loader.cpp
)

function(add_tb3_sim_target target_name)
    add_executable(${target_name} ${TB3_SIM_SOURCES})
    target_compile_features(${target_name} PRIVATE cxx_std_20)
    hako_configure_target_warnings(${target_name})

    target_include_directories(${target_name}
        PRIVATE ${PROJECT_ROOT_DIR}/src/mujoco-common
        PRIVATE ${PROJECT_ROOT_DIR}/src
        PRIVATE ${PROJECT_ROOT_DIR}/include
        PRIVATE ${GLFW_DIR}
        PRIVATE ${HAKO_CORE_INCLUDE_BASE}
        PRIVATE ${HAKO_CORE_INCLUDE_ROOT}
        PRIVATE ${HAKO_PDU_TYPES_INCLUDE_DIR}
    )
    target_include_directories(${target_name} SYSTEM PRIVATE
        ${MUJOCO_SOURCE_DIR}
        ${PROJECT_ROOT_DIR}/thirdparty/nolman/single_include
    )
    if(NOT HAKO_RECIPE_TB3)
        target_include_directories(${target_name} SYSTEM PRIVATE
            ${PROJECT_ROOT_DIR}/thirdparty/hakoniwa-core-pro/hakoniwa-pdu-registry/pdu/types
        )
    endif()

    target_link_libraries(${target_name}
        msensors
        ${LIBMUJOCO}
        mujoco-common
        ${HAKO_ASSETS_LINK_TARGET}
        ${HAKO_CONDUCTOR_LINK_TARGET}
        ${HAKO_PDU_ENDPOINT_LINK_TARGET}
    )
    target_compile_definitions(${target_name} PRIVATE USE_VIEWER=$<BOOL:${USE_VIEWER}>)
    hako_configure_windows_runtime(${target_name})
endfunction()

add_tb3_sim_target(tb3_sim)

if(HAKO_RECIPE_TB3)
    set(_tb3_share "share/hakoniwa-mujoco-robots")
    target_compile_definitions(tb3_sim PRIVATE
        HAKO_TB3_INSTALL_ROOT="${CMAKE_INSTALL_PREFIX}/${_tb3_share}"
    )
    if(APPLE)
        set(_loader_dir "@loader_path")
    else()
        set(_loader_dir "$ORIGIN")
    endif()
    set_target_properties(tb3_sim PROPERTIES
        INSTALL_RPATH "${_loader_dir}/../lib;${_loader_dir}/../lib/hakoniwa-mujoco-robots"
        INSTALL_RPATH_USE_LINK_PATH OFF
    )
    install(TARGETS tb3_sim RUNTIME DESTINATION bin)
    get_filename_component(_mujoco_real_file "${LIBMUJOCO}" REALPATH)
    get_filename_component(_mujoco_name "${LIBMUJOCO}" NAME)
    install(FILES "${_mujoco_real_file}" DESTINATION "${HAKO_RECIPE_MUJOCO_DESTINATION}" RENAME "${_mujoco_name}")

    # Preserve the manifest, Endpoint, and compact PDU definition's relative paths.
    set(_tb3_runtime_files
        models/tb3/turtlebot3_burger_world.xml
        config/assets/tb3-hakoniwa-asset.json
        config/tb3-pdudef-compact.json
        config/tb3-pdutypes.json
        config/tb3-camera-pdutypes.json
        config/endpoint/tb3_sim_endpoint.json
        config/endpoint/cache/buffer.json
        config/endpoint/comm/shm_sim_comm.json
        config/actuator/joint/tb3_left_wheel.json
        config/actuator/joint/tb3_right_wheel.json
        config/sensors/lidar/lds-02.json
        config/sensors/imu/tb3-imu.json
        config/sensors/joint_state/tb3-wheel-joint-states.json
        config/sensors/odometry/tb3-ground-truth-odom.json
        config/sensors/tf/tb3-basic-tf.json
        config/sensors/color_camera/tb3-color-camera-320x240.json
    )
    foreach(_file IN LISTS _tb3_runtime_files)
        get_filename_component(_directory "${_file}" DIRECTORY)
        install(FILES "${PROJECT_ROOT_DIR}/${_file}" DESTINATION "${_tb3_share}/${_directory}")
    endforeach()
    return()
endif()

add_tb3_sim_target(tb3_sim_burger)
target_compile_definitions(tb3_sim_burger PRIVATE
    HAKO_TB3_DEFAULT_MANIFEST_PATH="config/assets/tb3-mbody-burger-asset.json"
    HAKO_TB3_VIEWER_DISABLED_BY_DEFAULT=1
)

add_tb3_sim_target(tb3_sim_waffle)
target_compile_definitions(tb3_sim_waffle PRIVATE
    HAKO_TB3_DEFAULT_MANIFEST_PATH="config/assets/tb3-mbody-waffle-asset.json"
    HAKO_TB3_DEFAULT_WHEEL_SEPARATION=0.288
    HAKO_TB3_VIEWER_DISABLED_BY_DEFAULT=1
)

add_tb3_sim_target(tb3_sim_waffle_pi)
target_compile_definitions(tb3_sim_waffle_pi PRIVATE
    HAKO_TB3_DEFAULT_MANIFEST_PATH="config/assets/tb3-mbody-waffle-pi-asset.json"
    HAKO_TB3_DEFAULT_WHEEL_SEPARATION=0.288
    HAKO_TB3_VIEWER_DISABLED_BY_DEFAULT=1
)
