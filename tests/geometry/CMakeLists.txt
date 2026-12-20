
cmake_minimum_required(VERSION 3.20)

# Support standalone testing and root-project integration.
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(F1GeometryTests LANGUAGES CXX)
    include(CTest)
endif()

if(NOT BUILD_TESTING)
    return()
endif()

get_filename_component(
    F1_PROJECT_ROOT
    "${CMAKE_CURRENT_LIST_DIR}/../.."
    ABSOLUTE
)

add_library(f1_geometry INTERFACE)

target_include_directories(
    f1_geometry
    INTERFACE
        "${F1_PROJECT_ROOT}/src"
)

target_compile_features(
    f1_geometry
    INTERFACE
        cxx_std_20
)

function(add_f1_geometry_test name)

    add_executable(
        ${name}
        "${CMAKE_CURRENT_SOURCE_DIR}/${name}.cpp"
    )

    target_link_libraries(
        ${name}
        PRIVATE
            f1_geometry
    )

    set_target_properties(
        ${name}
        PROPERTIES
            CXX_EXTENSIONS OFF
    )

    # Existing tests use assert().
    # Keep assertions enabled in Release builds.
    if(MSVC)
        target_compile_options(${name} PRIVATE
            /W4
            /UNDEBUG
        )
    else()
        target_compile_options(${name} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
            -UNDEBUG
        )
    endif()

    add_test(
        NAME geometry.${name}
        COMMAND ${name}
    )

    set_tests_properties(
        geometry.${name}
        PROPERTIES
            LABELS "geometry;regression"
            TIMEOUT 120
    )

endfunction()

add_f1_geometry_test(collision_time_test)
add_f1_geometry_test(corridor_adapter_test)
add_f1_geometry_test(corridor_containment_test)
add_f1_geometry_test(distance_test)
add_f1_geometry_test(predictive_clearance_test)
add_f1_geometry_test(predictive_corridor_test)
add_f1_geometry_test(risk_test)

add_f1_geometry_test(phase67_test)

add_f1_geometry_test(phase68_test)
add_f1_geometry_test(phase69_test)
add_f1_geometry_test(track_forward_test)
add_f1_geometry_test(adaptive_cruise_test)
