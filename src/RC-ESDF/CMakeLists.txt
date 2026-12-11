cmake_minimum_required(VERSION 3.10)
project(rc_esdf_test LANGUAGES CXX)

find_package(Eigen3 REQUIRED)
option(RC_ESDF_VISUALIZE "Enable RC-ESDF visualization (requires OpenCV)" OFF)

add_library(rc_esdf src/rc_esdf.cpp)
target_compile_features(rc_esdf PUBLIC cxx_std_17)
target_include_directories(rc_esdf PUBLIC include)
target_link_libraries(rc_esdf PUBLIC Eigen3::Eigen)

if(RC_ESDF_VISUALIZE)
    find_package(OpenCV REQUIRED COMPONENTS imgproc highgui)
    target_compile_definitions(rc_esdf PRIVATE RC_ESDF_VISUALIZE)
    target_include_directories(rc_esdf PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(rc_esdf PRIVATE ${OpenCV_LIBS})
endif()

add_executable(test_rc_esdf main.cpp)
target_link_libraries(test_rc_esdf PRIVATE rc_esdf)
