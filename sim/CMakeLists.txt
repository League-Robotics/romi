# Simulated robot (spec 15). CONTRACT for the root CMakeLists: STATIC library
# `romi_sim_lib` (public include dir sim/include, links romi_fw_core) and
# executable `romi_sim`. Sources are globbed, so new files need no edits here.
file(GLOB_RECURSE ROMI_SIM_LIB_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
add_library(romi_sim_lib STATIC ${ROMI_SIM_LIB_SOURCES})
target_include_directories(romi_sim_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(romi_sim_lib PUBLIC romi_fw_core)

file(GLOB_RECURSE ROMI_SIM_APP_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/app/*.cpp)
add_executable(romi_sim ${ROMI_SIM_APP_SOURCES})
target_link_libraries(romi_sim PRIVATE romi_sim_lib)
