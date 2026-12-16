add_executable(lml_slam lml_slam.cpp)
target_link_libraries(lml_slam PRIVATE lml_core lml_mapping)
target_compile_options(lml_slam PRIVATE ${LML_WARNINGS})

add_executable(lml_reloc lml_reloc.cpp)
target_link_libraries(lml_reloc PRIVATE lml_core lml_mapping)
target_compile_options(lml_reloc PRIVATE ${LML_WARNINGS})

find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)
add_executable(lml_calib_check lml_calib_check.cpp)
target_link_libraries(lml_calib_check PRIVATE lml_core ${OpenCV_LIBS})
target_include_directories(lml_calib_check SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_compile_options(lml_calib_check PRIVATE ${LML_WARNINGS})

add_executable(lml_imu lml_imu.cpp)
target_link_libraries(lml_imu PRIVATE lml_core lml_mapping)
target_compile_options(lml_imu PRIVATE ${LML_WARNINGS})

add_executable(lml_tlio lml_tlio.cpp)
target_link_libraries(lml_tlio PRIVATE lml_core lml_mapping)
target_compile_options(lml_tlio PRIVATE ${LML_WARNINGS})
