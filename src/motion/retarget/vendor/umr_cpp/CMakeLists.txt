cmake_minimum_required(VERSION 3.16)
project(umr_native LANGUAGES CXX)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenSSL REQUIRED)
# The host provides its selected MuJoCo and pinned native Clarabel C library.
if(NOT MUJOCO_INCLUDE_DIR OR NOT MUJOCO_LIBRARY OR NOT CLARABEL_LIBRARY OR NOT CLARABEL_ROOT)
  message(FATAL_ERROR "UMR requires MUJOCO_INCLUDE_DIR, MUJOCO_LIBRARY, CLARABEL_ROOT and CLARABEL_LIBRARY")
endif()
add_library(umr_native src/smplh.cpp src/solver.cpp src/hybrid.cpp)
target_compile_features(umr_native PUBLIC cxx_std_17)
target_include_directories(umr_native PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include> ${MUJOCO_INCLUDE_DIR}
  PRIVATE "${CLARABEL_ROOT}/include")
target_link_libraries(umr_native PUBLIC Eigen3::Eigen nlohmann_json::nlohmann_json
  ${MUJOCO_LIBRARY} OpenSSL::Crypto ${CLARABEL_LIBRARY})
target_compile_options(umr_native PRIVATE -Wall -Wextra)
install(DIRECTORY include/ DESTINATION include)
