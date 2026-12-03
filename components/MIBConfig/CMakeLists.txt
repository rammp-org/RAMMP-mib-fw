idf_component_register(
  INCLUDE_DIRS "include"
  REQUIRES esp_driver_gpio Arbiter BatteryGauge DifferentialDrive rammp_rtps_messages
)

# Robot selection (see differential_drive in MIBconfig.hpp). Default: the chair.
#   idf.py -DMIB_ROBOT=flatbot build
if(MIB_ROBOT STREQUAL "flatbot")
  target_compile_definitions(${COMPONENT_LIB} INTERFACE MIB_ROBOT_FLATBOT)
elseif(MIB_ROBOT AND NOT MIB_ROBOT STREQUAL "chair")
  message(FATAL_ERROR "Unknown MIB_ROBOT '${MIB_ROBOT}': use chair or flatbot")
endif()

# Arbitration of the Jetson's TwistSetpoints (see arbitration_mode in MIBconfig.hpp).
# Default: disabled, as the arm driver's arbitration_mode parameter defaults.
#   idf.py -DMIB_ARBITRATION=enforced build
if(MIB_ARBITRATION STREQUAL "enforced")
  target_compile_definitions(${COMPONENT_LIB} INTERFACE MIB_ARBITRATION_ENFORCED)
elseif(MIB_ARBITRATION AND NOT MIB_ARBITRATION STREQUAL "disabled")
  message(FATAL_ERROR "Unknown MIB_ARBITRATION '${MIB_ARBITRATION}': use enforced or disabled")
endif()

option(MIB_SEAT_TF "Use measured chassis TF with the paired chair URDF" OFF)
if(MIB_SEAT_TF)
  if(MIB_ROBOT STREQUAL "flatbot")
    message(FATAL_ERROR "MIB_SEAT_TF requires the chair")
  endif()
  target_compile_definitions(${COMPONENT_LIB} INTERFACE MIB_SEAT_TF)
endif()

option(MIB_SNORLAX_RC_BENCH "Enable the snorlax rear caster for guarded bench moves" OFF)
if(MIB_SNORLAX_RC_BENCH)
  if(MIB_ROBOT STREQUAL "flatbot" OR MIB_SEAT_TF)
    message(FATAL_ERROR "The snorlax RC bench build requires the chair with seat TF disabled")
  endif()
  target_compile_definitions(${COMPONENT_LIB} INTERFACE MIB_SNORLAX_RC_BENCH)
endif()
