# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.20)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# add the component directories that we want to use. MIBConfig needs the rammp-rtps
# submodule's message headers (BatteryState constants).
set(EXTRA_COMPONENT_DIRS
  "../../"
  "../../../external/rammp-rtps/components"
)

set(
  COMPONENTS
  "main esptool_py SeatKinematics MIBConfig"
  CACHE STRING
  "List of components to include"
  )

project(seat_kinematics_example)

set(CMAKE_CXX_STANDARD 20)
