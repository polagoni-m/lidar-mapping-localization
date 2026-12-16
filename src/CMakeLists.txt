add_library(lml_core
  types.cpp
  kitti_io.cpp
  voxel_map.cpp
  registration.cpp
  odometry.cpp
  trajectory.cpp
  scan_context.cpp
  calib_check.cpp
  imu.cpp
  imu_calib.cpp
  imu_deskew.cpp
)
target_include_directories(lml_core PUBLIC ${PROJECT_SOURCE_DIR}/include)
target_link_libraries(lml_core PUBLIC Eigen3::Eigen Sophus::Sophus OpenMP::OpenMP_CXX)
target_compile_options(lml_core PRIVATE ${LML_WARNINGS})

# Back end: GTSAM pose graph, loop closure, relocalization and the SLAM pipeline.
# Ubuntu 24.04's libgtsam-dev 4.2 ships a CMake config that references a missing
# libCppUnitLite.a, so the library is located directly instead of with find_package(GTSAM).
find_path(GTSAM_INCLUDE_DIR gtsam/geometry/Pose3.h REQUIRED)
find_library(GTSAM_LIBRARY gtsam REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization system filesystem thread timer chrono)
find_package(TBB REQUIRED)
add_library(lml_gtsam INTERFACE)
target_include_directories(lml_gtsam SYSTEM INTERFACE ${GTSAM_INCLUDE_DIR})
target_link_libraries(lml_gtsam INTERFACE ${GTSAM_LIBRARY} Boost::serialization Boost::system
  Boost::filesystem Boost::thread Boost::timer Boost::chrono TBB::tbb)

add_library(lml_mapping
  pose_graph.cpp
  loop_closure.cpp
  slam.cpp
  map_io.cpp
  relocalization.cpp
  lio.cpp
  tight_lio.cpp
)
target_link_libraries(lml_mapping PUBLIC lml_core PRIVATE lml_gtsam)
target_compile_options(lml_mapping PRIVATE ${LML_WARNINGS})
