cmake_minimum_required(VERSION 3.16)
project(kilo_map_numeric_examples LANGUAGES CXX)

# Eigen 是头文件库，通过导入目标传递包含目录。
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_executable(inclined_planes_numeric inclined_planes_numeric.cpp)
set_target_properties(inclined_planes_numeric PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)
target_link_libraries(inclined_planes_numeric PRIVATE Eigen3::Eigen)

# 注册程序已有的数值自检，不额外引入测试框架。
include(CTest)
if(BUILD_TESTING)
    add_test(NAME inclined_planes_numeric_self_check COMMAND inclined_planes_numeric)
endif()
