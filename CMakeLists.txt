cmake_minimum_required(VERSION 3.16)
project(camera_calibration LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/bin)

find_package(OpenCV REQUIRED)

add_executable(camera_calibration main.cpp)
target_link_libraries(camera_calibration PRIVATE ${OpenCV_LIBS})
