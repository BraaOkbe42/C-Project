add_library(thread_pool
  src/thread_pool.cpp
  src/scheduler.cpp
  src/task_graph.cpp)
add_library(tp::thread_pool ALIAS thread_pool)
target_include_directories(thread_pool PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(thread_pool PUBLIC cxx_std_20)
target_link_libraries(thread_pool PUBLIC Threads::Threads)
set_project_warnings(thread_pool)

add_executable(build_pipeline examples/build_pipeline.cpp)
target_link_libraries(build_pipeline PRIVATE tp::thread_pool)
set_project_warnings(build_pipeline)

if(CPP_PROJECTS_BUILD_TESTS)
  add_executable(thread_pool_tests tests/test_thread_pool.cpp)
  target_link_libraries(thread_pool_tests PRIVATE tp::thread_pool GTest::gtest_main)
  set_project_warnings(thread_pool_tests)
  gtest_discover_tests(thread_pool_tests)
endif()
