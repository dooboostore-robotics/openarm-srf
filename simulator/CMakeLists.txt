# Simulated OpenArm (optional): plugs into srf-simulator and is the same OpenArmBaseHardware as the real arms.
# Built only where the srf-simulator target exists, so add this folder after srf-simulator:
#   add_subdirectory(<openarm-srf>/simulator ${CMAKE_CURRENT_BINARY_DIR}/openarm_srf_simulator)
# Adding it twice is safe.
if(TARGET srf_simulator::srf_simulator AND TARGET openarm_srf::openarm_srf AND NOT TARGET openarm_srf_simulator)
  add_library(openarm_srf_simulator STATIC src/hardware/simulated_openarm_hardware.cpp)
  add_library(openarm_srf::simulator ALIAS openarm_srf_simulator)
  target_include_directories(openarm_srf_simulator PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(openarm_srf_simulator PUBLIC openarm_srf::openarm_srf srf_simulator::srf_simulator)
  target_compile_features(openarm_srf_simulator PUBLIC cxx_std_20)
  target_compile_options(openarm_srf_simulator PRIVATE -Wall -Wextra -Wpedantic)
endif()
