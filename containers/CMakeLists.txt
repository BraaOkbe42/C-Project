add_library(containers INTERFACE)
add_library(ds::containers ALIAS containers)
target_include_directories(containers INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(containers INTERFACE cxx_std_20)

add_executable(containers_benchmark benchmark/benchmark.cpp)
target_link_libraries(containers_benchmark PRIVATE ds::containers)
set_project_warnings(containers_benchmark)

if(CPP_PROJECTS_BUILD_TESTS)
  add_executable(containers_tests
    tests/test_vector.cpp
    tests/test_hash_map.cpp
    tests/test_spsc_ring_buffer.cpp)
  target_link_libraries(containers_tests PRIVATE ds::containers GTest::gtest_main Threads::Threads)
  set_project_warnings(containers_tests)
  gtest_discover_tests(containers_tests)
endif()
