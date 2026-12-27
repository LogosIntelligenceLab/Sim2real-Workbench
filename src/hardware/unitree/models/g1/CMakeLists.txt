unitree_proxy(g1_proxy io_proxy.cpp)
add_library(unitree_g1_io STATIC robot_io.cpp)
target_include_directories(unitree_g1_io PUBLIC include "${PROJECT_SOURCE_DIR}/transport/include")
target_link_libraries(unitree_g1_io PRIVATE unitree_sdk2)
target_compile_options(unitree_g1_io PRIVATE -Wall -Wextra -Wpedantic)
unitree_sidecar(g1 legacy_g1 VOICE LIBRARIES unitree_g1_io)

if(BUILD_TESTING)
  add_executable(g1_io_lifecycle_test test/g1_io_lifecycle_test.cpp)
  target_link_libraries(g1_io_lifecycle_test PRIVATE unitree_g1_io unitree_sdk2)
  unitree_loopback_test(g1_io_lifecycle_test 45)
endif()

# Keep the former G1-only public names available for G1 clients.
if(SIM2REAL_UNITREE_VOICE)
  install(FILES voice.hpp DESTINATION include/robot_unitree/g1)
  install(CODE "file(CREATE_LINK unitree_voice \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/lib/robot_unitree/g1_voice\" SYMBOLIC)")
endif()
