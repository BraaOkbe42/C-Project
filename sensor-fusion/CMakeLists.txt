add_library(sensor_fusion
  src/kalman_filter.cpp
  src/tracker.cpp
  src/collision_warning.cpp
  src/scenario.cpp
  src/sensor.cpp
  src/fusion_pipeline.cpp)
add_library(sf::sensor_fusion ALIAS sensor_fusion)
target_include_directories(sensor_fusion PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(sensor_fusion PUBLIC cxx_std_20)
target_link_libraries(sensor_fusion PUBLIC Threads::Threads)
set_project_warnings(sensor_fusion)

add_executable(simulate apps/simulate.cpp)
target_link_libraries(simulate PRIVATE sf::sensor_fusion)
set_project_warnings(simulate)

if(CPP_PROJECTS_BUILD_TESTS)
  add_executable(sensor_fusion_tests
    tests/test_matrix_kalman.cpp
    tests/test_tracker.cpp
    tests/test_pipeline.cpp)
  target_link_libraries(sensor_fusion_tests PRIVATE sf::sensor_fusion GTest::gtest_main)
  set_project_warnings(sensor_fusion_tests)
  gtest_discover_tests(sensor_fusion_tests)
endif()
