add_library(lml_core
  types.cpp
  kitti_io.cpp
  voxel_map.cpp
  registration.cpp
  odometry.cpp
  trajectory.cpp
  scan_context.cpp
)
target_include_directories(lml_core PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(lml_core PUBLIC Eigen3::Eigen Sophus::Sophus OpenMP::OpenMP_CXX)
target_compile_options(lml_core PRIVATE ${LML_WARNINGS})
