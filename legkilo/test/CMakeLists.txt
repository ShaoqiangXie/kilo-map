cmake_minimum_required(VERSION 3.5)

add_executable(test_tbb test_tbb.cc)

target_link_libraries(test_tbb PRIVATE tbb)

add_executable(test_barometer
  test_barometer.cc
  ../src/core/slam/backend/factor_graph/factor_graph.cc
)
target_link_libraries(test_barometer PRIVATE ceres yaml-cpp ${GLOG_LIBRARIES})
add_test(NAME barometer_fusion COMMAND test_barometer)
