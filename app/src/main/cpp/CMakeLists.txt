cmake_minimum_required(VERSION 3.22.1)
project(xrcloud)
add_library(xrcloud SHARED cloud.cpp)
target_compile_features(xrcloud PRIVATE cxx_std_17)
target_compile_options(xrcloud PRIVATE -O3)

find_package(OpenXR REQUIRED CONFIG)
add_library(xrscene_mesh SHARED
  scene_mesh.cpp
  AsyncDatasetWriter.cpp
  PoseHistory.cpp
)
target_compile_features(xrscene_mesh PRIVATE cxx_std_17)
target_compile_options(xrscene_mesh PRIVATE -O2)
target_link_libraries(xrscene_mesh PRIVATE OpenXR::openxr_loader EGL)
