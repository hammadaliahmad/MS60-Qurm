# Desktop build: firmware core + simulator + unit tests.
# The ESP32-S3 build uses PlatformIO (platformio.ini).
cmake_minimum_required(VERSION 3.16)
project(ms60_firmware CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_compile_options(-Wall -Wextra)

file(GLOB CORE_SRC src/core/*.cpp)
add_library(ms60_core STATIC ${CORE_SRC})

add_executable(ms60_sim sim/sim_main.cpp sim/sim_world.cpp sim/gateway.cpp)
target_link_libraries(ms60_sim ms60_core)

add_executable(ms60_tests test/test_main.cpp sim/sim_world.cpp)
target_link_libraries(ms60_tests ms60_core)

enable_testing()
add_test(NAME unit COMMAND ms60_tests)
add_test(NAME patrol_sim COMMAND ms60_sim 60)
