cmake_minimum_required(VERSION 3.16)
project(fairino_ft_cpp CXX)

# C++ port of the Python FR5 + AL.Robot FTR-300 hand-guiding tools.
#   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
# Run the programs from the folder that holds ft_axes.json / ft_gravity.json / ft_tune.json
# (the parent folder, like the Python scripts):  cd .. && cpp/build/fr5_ft_drag --dry

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)

# Robot transport.
#   default : src/robot_io.cpp talks to the controller directly, the same way the Python SDK
#             2.2.1 does (XML-RPC commands on 20003, state stream on 20004). Works with the
#             current lab controller firmware, needs no vendor library.
#   -DFR_USE_SDK=ON : official Fairino C++ SDK 2.4.2 (src/robot_io_sdk.cpp); needs firmware
#             with the CNDE state port 20005.
option(FR_USE_SDK "use the official Fairino C++ SDK instead of the built-in transport" OFF)
if(FR_USE_SDK)
  set(FAIRINO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/libfairino CACHE PATH "Fairino C++ SDK")
  add_library(fairino SHARED IMPORTED)
  set_target_properties(fairino PROPERTIES
    IMPORTED_LOCATION ${FAIRINO_DIR}/lib/libfairino.so
    INTERFACE_INCLUDE_DIRECTORIES ${FAIRINO_DIR}/include)
  set(ROBOT_IO_SRC src/robot_io_sdk.cpp)
  set(ROBOT_IO_LIB fairino)
  set(CMAKE_BUILD_RPATH ${FAIRINO_DIR}/lib)
  set(CMAKE_INSTALL_RPATH ${FAIRINO_DIR}/lib)
else()
  set(ROBOT_IO_SRC src/robot_io.cpp)
  set(ROBOT_IO_LIB "")
endif()

# everything that does not need the robot SDK
add_library(ftcore STATIC
  src/ft_sensor.cpp
  src/kinematics.cpp
  src/util.cpp
  src/realtime.cpp
  src/tuner.cpp
  src/ui_link.cpp
  src/fr_state.cpp)
target_include_directories(ftcore PUBLIC src)
target_link_libraries(ftcore PUBLIC Eigen3::Eigen Threads::Threads)

# robot I/O + procedures that move the robot
add_library(ftrobot STATIC
  ${ROBOT_IO_SRC}
  src/robot_helpers.cpp
  src/procedures.cpp)
target_link_libraries(ftrobot PUBLIC ftcore ${ROBOT_IO_LIB})

add_executable(alrobot_ft apps/alrobot_ft.cpp)
target_link_libraries(alrobot_ft PRIVATE ftcore)

add_executable(fr5_ft_drag apps/fr5_ft_drag.cpp)
target_link_libraries(fr5_ft_drag PRIVATE ftrobot)

add_executable(fr5_check apps/fr5_check.cpp)
target_link_libraries(fr5_check PRIVATE ftrobot)

add_executable(fr5_latency apps/fr5_latency.cpp)
target_link_libraries(fr5_latency PRIVATE ftrobot)

add_executable(selftest tests/selftest.cpp)
target_link_libraries(selftest PRIVATE ftcore)

# offline loop test: same programs against a fake robot + scripted sensor (tests/sim_compare.py)
foreach(app fr5_ft_drag fr5_check)
  add_executable(${app}_sim apps/${app}.cpp tests/sim_io.cpp src/util.cpp src/kinematics.cpp
                 src/realtime.cpp src/tuner.cpp src/robot_helpers.cpp src/procedures.cpp
                 src/ui_link.cpp)
  target_include_directories(${app}_sim PRIVATE src)
  target_link_libraries(${app}_sim PRIVATE Eigen3::Eigen Threads::Threads)
endforeach()

# read-only robot connection check (no motion)
add_executable(robot_probe tests/robot_probe.cpp)
target_link_libraries(robot_probe PRIVATE ftrobot)
add_executable(servo_soak tests/servo_soak.cpp)
target_link_libraries(servo_soak PRIVATE ftrobot)

# web UI server (open http://127.0.0.1:8000); static files in web/
add_executable(fr5_web apps/fr5_web.cpp)
target_link_libraries(fr5_web PRIVATE ftcore util)
