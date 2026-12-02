cmake_minimum_required(VERSION 3.14)
project(uav_embedded_linux_pipeline LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_TESTING "Build unit tests" ON)

find_package(Threads REQUIRED)

add_library(uav_pipeline_ref STATIC
    src/can_multiplexer.cpp
    src/binary_protocol.cpp
    src/graceful_udp_gateway.cpp
    src/rotating_logger.cpp
    src/vision_buffer_utils.cpp
)

target_include_directories(uav_pipeline_ref PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(uav_pipeline_ref PUBLIC Threads::Threads)

target_compile_options(uav_pipeline_ref PRIVATE
    -Wall -Wextra -Wpedantic -Werror
)

if(BUILD_TESTING)
    enable_testing()

    foreach(test_name
        test_can_multiplexer
        test_protocol_and_udp
        test_queue_and_logger
        test_vision_utils
    )
        add_executable(${test_name} tests/${test_name}.cpp)
        target_link_libraries(${test_name} PRIVATE uav_pipeline_ref)
        target_compile_options(${test_name} PRIVATE -Wall -Wextra -Wpedantic -Werror)
        add_test(NAME ${test_name} COMMAND ${test_name})
    endforeach()
endif()
