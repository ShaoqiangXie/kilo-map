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

add_executable(test_frontend_registration_output test_frontend_registration_output.cc)
target_link_libraries(test_frontend_registration_output PRIVATE ${PROJECT_NAME}.lib)
add_test(NAME frontend_registration_output COMMAND test_frontend_registration_output)

if(LEGKILO_RESOLVED_ROS_VERSION STREQUAL "2")
  add_executable(test_rosbag_player test_rosbag_player.cc)
  target_link_libraries(test_rosbag_player PRIVATE ${PROJECT_NAME}.lib)
  add_test(NAME rosbag_playback COMMAND test_rosbag_player)
  set_tests_properties(rosbag_playback PROPERTIES ENVIRONMENT
      "ROS_DOMAIN_ID=213;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")
endif()

if(IRIDESCENCE_VIEWER)
  add_executable(test_slam_result_saver test_slam_result_saver.cc)
  target_link_libraries(test_slam_result_saver PRIVATE ${PROJECT_NAME}.lib)
  add_test(NAME slam_result_saver_non_destructive COMMAND test_slam_result_saver)

  add_executable(test_backend_playback_pause test_backend_playback_pause.cc)
  target_link_libraries(test_backend_playback_pause PRIVATE ${PROJECT_NAME}.lib)
  add_test(NAME backend_playback_pause COMMAND test_backend_playback_pause)
  # Requires DISPLAY/OpenGL; run manually rather than breaking headless ctest.
  add_executable(test_viewer_debug test_viewer_debug.cc)
  target_link_libraries(test_viewer_debug PRIVATE ${PROJECT_NAME}.lib)
endif()

add_executable(test_dynamic_detection test_dynamic_detection.cc)
target_link_libraries(test_dynamic_detection PRIVATE legkilo_dynamic_detector)
add_test(NAME dynamic_detection COMMAND test_dynamic_detection)

if(LEGKILO_RESOLVED_ROS_VERSION STREQUAL "2")
  add_executable(test_dynamic_detection_ros test_dynamic_detection_ros.cc)
  target_link_libraries(test_dynamic_detection_ros PRIVATE ${PROJECT_NAME}.lib)
  add_test(NAME dynamic_detection_ros COMMAND test_dynamic_detection_ros)
  set_tests_properties(dynamic_detection_ros PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=214;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_dor_logs" TIMEOUT 25)
endif()
