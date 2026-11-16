cmake_minimum_required(VERSION 3.5)

add_executable(test_tbb test_tbb.cc)

target_link_libraries(test_tbb PRIVATE tbb)

add_executable(test_barometer
  test_barometer.cc
  ../src/core/slam/backend/factor_graph/factor_graph.cc
)
target_link_libraries(test_barometer PRIVATE ceres yaml-cpp ${GLOG_LIBRARIES})
add_test(NAME barometer_fusion COMMAND test_barometer)

add_executable(test_pose_graph_solver test_pose_graph_solver.cc)
target_link_libraries(test_pose_graph_solver PRIVATE ${PROJECT_NAME}.lib)
add_test(NAME pose_graph_solver COMMAND test_pose_graph_solver)
