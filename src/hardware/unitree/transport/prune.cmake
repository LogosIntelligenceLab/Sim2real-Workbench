# Only remove known files shipped by disabled components. Leave unrelated
# underlay files and the user's configs/local directory untouched.
function(unitree_omit)
  foreach(path IN LISTS ARGN)
    install(CODE "file(REMOVE \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/${path}\")")
  endforeach()
endfunction()

function(unitree_omit_headers component)
  file(GLOB_RECURSE headers RELATIVE "${PROJECT_SOURCE_DIR}/${component}/include"
    "${PROJECT_SOURCE_DIR}/${component}/include/*.hpp")
  foreach(header IN LISTS headers)
    unitree_omit("include/${header}")
  endforeach()
endfunction()

foreach(model IN LISTS available_models)
  if(NOT TARGET ${model}_io_sidecar)
    unitree_omit("lib/${PROJECT_NAME}/${model}_io_sidecar")
    unitree_omit_headers("models/${model}")
  endif()
endforeach()
if(NOT TARGET unitree_g1_proxy)
  unitree_omit("lib/libunitree_g1_proxy.a")
endif()
if(NOT TARGET unitree_hg_proxy)
  unitree_omit("lib/libunitree_hg_proxy.a")
  foreach(header hg_io hg_ipc hg_proxy hg_sidecar hg_types)
    unitree_omit("include/robot_unitree/transport/${header}.hpp")
  endforeach()
endif()
if(NOT TARGET unitree_voice OR NOT TARGET g1_io_sidecar)
  unitree_omit("include/robot_unitree/g1/voice.hpp" "lib/${PROJECT_NAME}/g1_voice")
endif()
if(NOT TARGET unitree_voice)
  unitree_omit("lib/${PROJECT_NAME}/unitree_voice" "share/${PROJECT_NAME}/templates/voice-unitree_voice.yaml.example")
  unitree_omit_headers("services/voice")
endif()
unitree_omit("lib/${PROJECT_NAME}/temperature_node" "share/${PROJECT_NAME}/templates/temperature.yaml.example"
  "include/robot_unitree/g1/temperature/core.hpp" "include/robot_unitree/g1/temperature/source.hpp"
  "include/robot_unitree/g1/temperature/speaker.hpp")
if(NOT TARGET unitree_temperature)
  unitree_omit("lib/librobot_temperature_driver_unitree_hg.so"
    "share/ament_index/resource_index/robot_temperature_drivers/unitree_hg"
    "share/${PROJECT_NAME}/templates/temperature-unitree_hg.yaml.example"
    "share/${PROJECT_NAME}/templates/temperature-g1.yaml.example")
endif()
