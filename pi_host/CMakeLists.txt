cmake_minimum_required(VERSION 3.22)
project(ogma_pi_host LANGUAGES CXX)
# pi_host — the PiCrawler hardware host (Raspberry Pi 5 + SunFounder Robot HAT V4).
# Day-1 scope: the HAT wire protocol, the servo safety envelope, a bench CLI, and
# tests against a fake bus.  ogma_core (the brain) is linked in by ogma_host later;
# it is deliberately NOT a dependency of this layer so the driver builds in seconds.
# Design: docs/plans-and-designs/picrawler_sim2real_port.md  (Phase 2, Phase 4, SPEC).
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
option(PI_HOST_BUILD_TESTS "Build pi_host tests (fetches googletest)" ON)

add_library(ogma_hw
  src/RobotHat.cpp
  src/ServoDriver.cpp
  src/LinuxI2cBus.cpp
  src/McuReset.cpp
  src/Ina219.cpp
  src/Vl53l0x.cpp
  src/TofPair.cpp
  src/Icm20948.cpp
  src/ResourceMonitor.cpp
)
# ⚠ cpp_core/include is added as a HEADER-ONLY include path, NOT a link dependency.
# ogma::body::ImuAttitude and GodotFloat.hpp pull in nothing (no Eigen, no godot-cpp, no
# ogma_core objects), so the rationale at the top of this file still holds: ogma_hw does
# not link the brain and still builds in seconds.  The alternative was a second copy of
# the attitude filter on the robot, which is how sim and host drift apart.
target_include_directories(ogma_hw PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
                                          ${CMAKE_CURRENT_SOURCE_DIR}/../cpp_core/include)
# ⚠ -ffp-contract=off keeps ogma::body bit-identical to the sim on aarch64; see the
# note in cpp_core/CMakeLists.txt for the measurement.  No-op on x86.
target_compile_options(ogma_hw PRIVATE -Wall -Wextra -ffp-contract=off)

# ogma_tof8 — the VL53L5CX 8x8 ToF.  ST's API is compiled unmodified from ST's Arduino
# library (BSD-3-Clause; it carries the firmware image the part needs at every power-up),
# against a two-header stand-in for the Arduino core; src/Vl53l5cx.cpp is the platform
# layer and the only file that sees ST's headers.  A separate library so ogma_hw's build
# stays seconds long.  Pinned by commit (tag 1.2.3).
include(FetchContent)
FetchContent_Declare(st_vl53l5cx
  GIT_REPOSITORY https://github.com/stm32duino/VL53L5CX.git
  GIT_TAG e904f764c1bdd2c35032cb4e9f9bbfdd94329865)
FetchContent_MakeAvailable(st_vl53l5cx)
add_library(ogma_tof8 src/Vl53l5cx.cpp ${st_vl53l5cx_SOURCE_DIR}/src/vl53l5cx_api.cpp)
target_include_directories(ogma_tof8 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
                                     PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/third_party/vl53l5cx_shim
                                             ${st_vl53l5cx_SOURCE_DIR}/src)
# Outputs the frame does not carry are switched off in ST's code: every one is bus time.
target_compile_definitions(ogma_tof8 PRIVATE VL53L5CX_DISABLE_AMBIENT_PER_SPAD VL53L5CX_DISABLE_NB_SPADS_ENABLED
                                             VL53L5CX_DISABLE_REFLECTANCE_PERCENT VL53L5CX_DISABLE_MOTION_INDICATOR)
set_source_files_properties(${st_vl53l5cx_SOURCE_DIR}/src/vl53l5cx_api.cpp PROPERTIES COMPILE_OPTIONS "-w")
target_link_libraries(ogma_tof8 PUBLIC ogma_hw)

add_executable(hat_tool tools/hat_tool.cpp)
target_link_libraries(hat_tool PRIVATE ogma_hw ogma_tof8)

# ogma_benchd — the bench daemon (PROTOCOL.md): ZMQ REP verbs + PUB telemetry over the driver.
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)
include(FetchContent)
FetchContent_Declare(json
  GIT_REPOSITORY https://github.com/nlohmann/json.git
  GIT_TAG v3.11.3)
FetchContent_MakeAvailable(json)
add_executable(ogma_benchd src/benchd.cpp)
target_include_directories(ogma_benchd PRIVATE ${ZMQ_INCLUDE_DIRS})
target_link_libraries(ogma_benchd PRIVATE ogma_hw ogma_tof8 nlohmann_json::nlohmann_json ${ZMQ_LIBRARIES} pthread)
target_compile_options(ogma_benchd PRIVATE -Wall -Wextra -ffp-contract=off)

# ogma_sensors — the three physical input channels.  Kept OUT of ogma_hw so the
# servo/driver layer keeps its seconds-long build and gains no ALSA/gpiod deps, but
# OUTSIDE the brain guard so its pure helpers stay unit-testable without ogma_core.
pkg_check_modules(ALSA alsa)
pkg_check_modules(GPIOD libgpiod)
if(ALSA_FOUND AND GPIOD_FOUND)
  set(PI_HOST_HAVE_SENSORS ON)
  add_library(ogma_sensors
    src/AudioCapture.cpp
    src/CameraCapture.cpp
    src/Ultrasonic.cpp
  )
  target_include_directories(ogma_sensors PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_include_directories(ogma_sensors PRIVATE ${ALSA_INCLUDE_DIRS} ${GPIOD_INCLUDE_DIRS})
  target_link_libraries(ogma_sensors PUBLIC ${ALSA_LIBRARIES} ${GPIOD_LIBRARIES} pthread)
  target_compile_options(ogma_sensors PRIVATE -Wall -Wextra)

  # cam_tool — dumps what the retinal EPM sees, as an image.  A claim about pixels is
  # settled by looking at pixels, not by reading the pipeline again.
  add_executable(cam_tool tools/cam_tool.cpp)
  target_link_libraries(cam_tool PRIVATE ogma_sensors)
  target_compile_options(cam_tool PRIVATE -Wall -Wextra)

  # range_tool — the raw rangefinder, so "is the sensor right" can be settled apart
  # from "is the encoder right".
  add_executable(range_tool tools/range_tool.cpp)
  target_link_libraries(range_tool PRIVATE ogma_sensors)
  target_compile_options(range_tool PRIVATE -Wall -Wextra)
else()
  message(STATUS "pi_host: ALSA/libgpiod not found — ogma_sensors and ogma_host disabled")
endif()

if(PI_HOST_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  enable_testing()
  # test_leg_model runs the stepper's own solver on the packed model: LegSolver is a plain component (no bus, no core
  # library), so its one source is compiled into the test and the seconds-long loop stays.
  add_executable(test_hw tests/test_hw.cpp tests/test_tof_pair.cpp tests/test_brain_inputs.cpp tests/test_actuation.cpp tests/test_leg_model.cpp
                 ${CMAKE_CURRENT_SOURCE_DIR}/../cpp_core/src/ogma/body/LegSolver.cpp)
  target_link_libraries(test_hw PRIVATE ogma_hw gtest_main nlohmann_json::nlohmann_json)
  # The brain-input tests read the REAL calibration files (servo map, exported body), so a
  # re-export or a re-calibration that breaks the contract fails here, not on the robot.
  target_compile_definitions(test_hw PRIVATE PI_HOST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  if(PI_HOST_HAVE_SENSORS)
    target_link_libraries(test_hw PRIVATE ogma_sensors)
    target_compile_definitions(test_hw PRIVATE PI_HOST_HAVE_SENSORS=1)
  endif()
  add_test(NAME test_hw COMMAND test_hw)
endif()

# ---------------------------------------------------------------------------
# ogma_host — the brain on the Pi (port doc SPEC §1).  OFF by default: it pulls in
# ogma_core, which is a ~10 minute build on this board, and the servo/driver work
# above must stay a seconds-long edit-build-test loop.
#   cmake -S pi_host -B pi_host/build -DPI_HOST_BUILD_BRAIN=ON
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# ogma_host — the brain on the Pi (port doc SPEC §1).  OFF by default: it pulls in
# ogma_core, a ~10 minute build on this board, and the servo/driver work above must
# stay a seconds-long edit-build-test loop.
#   cmake -S pi_host -B pi_host/build -DPI_HOST_BUILD_BRAIN=ON
# ---------------------------------------------------------------------------
# What code is actually running.  Captured at CONFIGURE time, so it can go stale if you
# rebuild without reconfiguring -- which is why ogma_host reports the BINARY'S MTIME
# beside it: the mtime is always true, and a hash that disagrees with it is visibly a
# hash from an older configure rather than a silent lie about the running build.
execute_process(COMMAND git -C ${CMAKE_CURRENT_SOURCE_DIR}/.. rev-parse --short HEAD
                OUTPUT_VARIABLE PI_HOST_GIT_SHA OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET RESULT_VARIABLE _git_rc)
if(NOT _git_rc EQUAL 0)
  set(PI_HOST_GIT_SHA "unknown")
endif()

option(PI_HOST_BUILD_BRAIN "Build ogma_host (links ogma_core)" OFF)
if(PI_HOST_BUILD_BRAIN AND PI_HOST_HAVE_SENSORS)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../cpp_core cpp_core_build EXCLUDE_FROM_ALL)
  add_executable(ogma_host src/ogma_host.cpp)
  target_include_directories(ogma_host PRIVATE ${ZMQ_INCLUDE_DIRS})
  target_link_libraries(ogma_host PRIVATE ogma_hw ogma_sensors ogma_core ogma_infra ${ZMQ_LIBRARIES})
  # -ffp-contract=off: ogma_host now includes ogma::body (the belly-clearance
  # normalizer), and that code only earns its name if it produces the same bits here as
  # in the sim.  See the note in cpp_core/CMakeLists.txt.
  target_compile_options(ogma_host PRIVATE -Wall -Wextra -ffp-contract=off)
  target_compile_definitions(ogma_host PRIVATE OGMA_HOST_GIT_SHA="${PI_HOST_GIT_SHA}")
endif()
