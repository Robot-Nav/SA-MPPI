cmake_minimum_required(VERSION 3.10)
project(mppi_laser_example)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
    roscpp
    rospy
    nav_msgs
    geometry_msgs
    std_msgs
    sensor_msgs
    tf
)

catkin_package(
    INCLUDE_DIRS include
    CATKIN_DEPENDS roscpp nav_msgs geometry_msgs std_msgs sensor_msgs tf
)

# 内嵌 xtensor 第三方库路径
set(XTENSOR_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/xtensor/include
    ${CMAKE_CURRENT_SOURCE_DIR}/xsimd/include
    ${CMAKE_CURRENT_SOURCE_DIR}/xtl/include
)

set(RC_ESDF_DIR "$ENV{RC_ESDF_DIR}" CACHE PATH "Path to RC-ESDF library")
if(NOT RC_ESDF_DIR)
    set(RC_ESDF_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../RC-ESDF")
endif()
if(NOT EXISTS "${RC_ESDF_DIR}/include/rc_esdf.h" OR
   NOT EXISTS "${RC_ESDF_DIR}/src/rc_esdf.cpp")
    message(FATAL_ERROR "RC-ESDF was not found at ${RC_ESDF_DIR}")
endif()

find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
option(RC_ESDF_VISUALIZE "Enable RC-ESDF visualization (requires OpenCV)" OFF)

add_library(mppi_rc_esdf STATIC "${RC_ESDF_DIR}/src/rc_esdf.cpp")
target_include_directories(mppi_rc_esdf PUBLIC "${RC_ESDF_DIR}/include")
target_link_libraries(mppi_rc_esdf PUBLIC Eigen3::Eigen)

if(RC_ESDF_VISUALIZE)
    find_package(OpenCV REQUIRED COMPONENTS imgproc highgui)
    target_compile_definitions(mppi_rc_esdf PRIVATE RC_ESDF_VISUALIZE)
    target_include_directories(mppi_rc_esdf PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(mppi_rc_esdf PRIVATE ${OpenCV_LIBS})
endif()

add_executable(${PROJECT_NAME}_node src/mppi_ros1_node.cpp)
target_include_directories(${PROJECT_NAME}_node PRIVATE include ${XTENSOR_INCLUDE_DIRS} ${catkin_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_node PRIVATE mppi_rc_esdf Threads::Threads ${catkin_LIBRARIES})
install(TARGETS ${PROJECT_NAME}_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

# 安装 Python 脚本为可执行
catkin_install_python(PROGRAMS
    scripts/mppi_path_publisher.py
    scripts/mppi_path_publisher_fz.py
    scripts/JZJ_path.py
    DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# 安装配置文件
install(DIRECTORY config/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

# 安装 RViz 配置
install(DIRECTORY scripts/
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/scripts
)

if(CATKIN_ENABLE_TESTING)
    add_executable(test_esdf_mppi test/test_esdf_mppi.cpp)
    target_include_directories(test_esdf_mppi PRIVATE include ${XTENSOR_INCLUDE_DIRS})
    target_link_libraries(test_esdf_mppi PRIVATE mppi_rc_esdf Threads::Threads)
    add_test(NAME sa_mppi_esdf COMMAND test_esdf_mppi)
endif()
