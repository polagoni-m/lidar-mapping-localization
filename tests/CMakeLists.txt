find_package(GTest REQUIRED)
include(GoogleTest)

set(LML_FIXTURE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/fixtures)

function(lml_add_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE ${ARGN} GTest::gtest GTest::gtest_main)
  target_compile_definitions(${name} PRIVATE LML_FIXTURE_DIR="${LML_FIXTURE_DIR}")
  target_compile_options(${name} PRIVATE ${LML_WARNINGS})
  gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60)
endfunction()

lml_add_test(test_se3_jacobians lml_core)
lml_add_test(test_voxel_map lml_core)
lml_add_test(test_registration lml_core)
lml_add_test(test_kitti_io lml_core)
lml_add_test(test_trajectory lml_core)
lml_add_test(test_scan_context lml_core)
