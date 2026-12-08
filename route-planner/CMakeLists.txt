add_library(route_planner
  src/road_graph.cpp
  src/router.cpp
  src/spatial_index.cpp)
add_library(rp::route_planner ALIAS route_planner)
target_include_directories(route_planner PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(route_planner PUBLIC cxx_std_20)
set_project_warnings(route_planner)

add_executable(route_cli apps/route_cli.cpp)
target_link_libraries(route_cli PRIVATE rp::route_planner)
set_project_warnings(route_cli)

add_executable(route_benchmark apps/benchmark.cpp)
target_link_libraries(route_benchmark PRIVATE rp::route_planner)
set_project_warnings(route_benchmark)

if(CPP_PROJECTS_BUILD_TESTS)
  add_executable(route_planner_tests tests/test_route_planner.cpp)
  target_link_libraries(route_planner_tests PRIVATE rp::route_planner GTest::gtest_main)
  set_project_warnings(route_planner_tests)
  gtest_discover_tests(route_planner_tests)
endif()
