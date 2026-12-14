add_executable(lml_slam lml_slam.cpp)
target_link_libraries(lml_slam PRIVATE lml_core lml_mapping)
target_compile_options(lml_slam PRIVATE ${LML_WARNINGS})


