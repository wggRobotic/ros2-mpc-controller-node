cmake_minimum_required(VERSION 3.8)
project(quadruped_mpc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)


find_package(Eigen3 3.3 REQUIRED NO_MODULE)


find_library(QPOASES_LIB NAMES qpOASES
    PATHS 
    /usr/local/lib
    /usr/lib
    /usr/lib/x86_64-linux-gnu
    $ENV{HOME}/local/qpoases/lib
    REQUIRED
    NO_DEFAULT_PATH
)

find_path(QPOASES_INCLUDE_DIR NAMES qpOASES.hpp
    PATHS
    /usr/local/include
    /usr/include
    $ENV{HOME}/local/qpoases/include
    REQUIRED
    NO_DEFAULT_PATH
)

message(STATUS "Found qpOASES:")
message(STATUS "  Library: ${QPOASES_LIB}")
message(STATUS "  Include: ${QPOASES_INCLUDE_DIR}")

file(GLOB_RECURSE src src/*.cpp)
add_executable(mpc ${src})

target_include_directories(mpc PUBLIC
    ${QPOASES_INCLUDE_DIR}          
    ${EIGEN3_INCLUDE_DIR}           
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)


target_link_libraries(mpc
    ${QPOASES_LIB}
)


ament_target_dependencies(mpc 
    rclcpp 
    nav_msgs 
    geometry_msgs 
    std_msgs
)

target_compile_features(mpc PUBLIC c_std_99 cxx_std_17)

install(TARGETS mpc
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()