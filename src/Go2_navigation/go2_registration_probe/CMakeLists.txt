cmake_minimum_required(VERSION 3.16)
project(go2_registration_probe VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

set(KISS_MATCHER_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../vendor/kiss_matcher"
    CACHE PATH "Pinned KISS-Matcher source checkout")
set(SMALL_GICP_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../vendor/small_gicp"
    CACHE PATH "Pinned small_gicp source checkout")
if(NOT EXISTS "${KISS_MATCHER_SOURCE_DIR}/cpp/kiss_matcher/CMakeLists.txt")
  message(FATAL_ERROR "KISS_MATCHER_SOURCE_DIR is not a KISS-Matcher checkout")
endif()
if(NOT EXISTS "${SMALL_GICP_SOURCE_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "SMALL_GICP_SOURCE_DIR is not a small_gicp checkout")
endif()

set(USE_SYSTEM_TBB ON CACHE BOOL "" FORCE)
set(USE_SYSTEM_ROBIN OFF CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_HELPER ON CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_BINDINGS OFF CACHE BOOL "" FORCE)
add_subdirectory("${KISS_MATCHER_SOURCE_DIR}/cpp/kiss_matcher"
                 "${CMAKE_CURRENT_BINARY_DIR}/kiss_matcher")
add_subdirectory("${SMALL_GICP_SOURCE_DIR}"
                 "${CMAKE_CURRENT_BINARY_DIR}/small_gicp")

add_library(registration_pipeline STATIC src/registration_pipeline.cpp)
target_include_directories(registration_pipeline PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(registration_pipeline PUBLIC
  Eigen3::Eigen
  kiss_matcher::kiss_matcher_core
  small_gicp
  ${PCL_LIBRARIES})
target_include_directories(registration_pipeline SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_compile_options(registration_pipeline PRIVATE -Wall -Wextra -Wpedantic)

add_executable(registration_probe src/registration_probe.cpp)
target_link_libraries(registration_probe PRIVATE registration_pipeline ${PCL_LIBRARIES})
target_include_directories(registration_probe SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})

install(TARGETS registration_pipeline registration_probe
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_registration_pipeline test/test_registration_pipeline.cpp)
  target_link_libraries(test_registration_pipeline registration_pipeline)

  function(add_invalid_numeric_test TEST_NAME INVALID_FLAG INVALID_VALUE)
    add_test(NAME "cli_rejects_${TEST_NAME}"
      COMMAND "${CMAKE_COMMAND}"
        "-DPROBE=$<TARGET_FILE:registration_probe>"
        "-DINVALID_FLAG=${INVALID_FLAG}"
        "-DINVALID_VALUE=${INVALID_VALUE}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/test/expect_cli_rejection.cmake")
  endfunction()
  add_invalid_numeric_test(voxel_nan --coarse-voxel-size nan)
  add_invalid_numeric_test(resolution_inf --fine-downsampling-resolution inf)
  add_invalid_numeric_test(coarse_ratio_negative_inf --min-coarse-inlier-ratio -inf)
  add_invalid_numeric_test(fine_ratio_nan --min-fine-inlier-ratio nan)
  add_invalid_numeric_test(trailing_garbage --max-correspondence-distance 0.5garbage)
  add_invalid_numeric_test(pose_nan --initial-pose
    1,0,0,nan,0,1,0,0,0,0,1,0,0,0,0,1)
endif()

ament_package()
