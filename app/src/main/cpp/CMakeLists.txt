cmake_minimum_required(VERSION 3.22.1)
project(xrcloud)
add_library(xrcloud SHARED cloud.cpp)
target_compile_features(xrcloud PRIVATE cxx_std_17)
target_compile_options(xrcloud PRIVATE -O3)

find_package(OpenXR REQUIRED CONFIG)

set(XRPROBE_GIT_COMMIT_SHA "unknown")
find_package(Git QUIET)
if(GIT_FOUND)
  execute_process(
    COMMAND "${GIT_EXECUTABLE}" rev-parse HEAD
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    OUTPUT_VARIABLE XRPROBE_GIT_COMMIT_SHA_OUT
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
    RESULT_VARIABLE XRPROBE_GIT_RESULT
  )
  if(XRPROBE_GIT_RESULT EQUAL 0 AND NOT "${XRPROBE_GIT_COMMIT_SHA_OUT}" STREQUAL "")
    set(XRPROBE_GIT_COMMIT_SHA "${XRPROBE_GIT_COMMIT_SHA_OUT}")
  endif()
endif()

add_library(xrscene_mesh SHARED
  scene_mesh.cpp
  AsyncDatasetWriter.cpp
  PoseHistory.cpp
)
target_compile_features(xrscene_mesh PRIVATE cxx_std_17)
target_compile_options(xrscene_mesh PRIVATE -O2)
target_compile_definitions(xrscene_mesh PRIVATE
  XRPROBE_GIT_COMMIT_SHA="${XRPROBE_GIT_COMMIT_SHA}"
  XRPROBE_BASELINE_COMMIT_SHA="e5ca4905a2f79c5d17cc3b3999011e74ea11535a"
)
target_link_libraries(xrscene_mesh PRIVATE OpenXR::openxr_loader EGL)
