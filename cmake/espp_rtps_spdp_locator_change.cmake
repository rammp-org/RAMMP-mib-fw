# Optional, off by default: builds espp/rtps's SPDPAgent.cpp with
# cmake/espp_rtps_spdp_locator_change.patch, which makes the MIB follow a peer that changes
# its address without restarting.
#
# espp/rtps 1.4.9 reads a remote participant's locators once, when it first sees the
# participant. A peer that keeps its GUID and announces a new address (a DHCP client that was
# given another one) has its lease refreshed by every announcement, so nothing ever drops it,
# and the MIB goes on sending its discovery and user traffic to the old address: 310 "Dropping
# UDP send ... to 192.168.4.9:7410" lines in 89 s on the chair (2026-12-02). With the patch, a
# known participant whose announcement no longer lists the locator in use, and that has been
# known for 6 s, is removed and added again through the path a same-GUID restart already
# takes, with one warning.
#
# Off by default because it has only run on a host (it fails on 1.4.9 and passes patched, and
# the datagrams to the old address go from 40 to 0), never on a board or against a Cyclone
# peer. It only helps when the peer announces its new address, which an espp peer does not:
# espp builds its announcement's locators once.
#
#   idf.py -DMIB_ESPP_SPDP_LOCATOR_PATCH=ON build
#
# Include after cmake/espp_rtps_on_subnet_only.cmake: the patch is applied to that file's
# output, and the build stops if it no longer applies cleanly. Delete both files once espp/rtps
# has the fix.
option(MIB_ESPP_SPDP_LOCATOR_PATCH
       "Build espp/rtps with the SPDP locator-change patch (see this file)" OFF)
if(MIB_ESPP_SPDP_LOCATOR_PATCH)
  find_program(MIB_PATCH_EXECUTABLE patch REQUIRED)
  idf_component_get_property(rtps_lib espp__rtps COMPONENT_LIB)
  set(spdp_in "${CMAKE_BINARY_DIR}/espp_rtps/SPDPAgent.cpp")
  set(spdp_out "${CMAKE_BINARY_DIR}/espp_rtps/SPDPAgent_locator_change.cpp")
  set(spdp_patch "${CMAKE_CURRENT_LIST_DIR}/espp_rtps_spdp_locator_change.patch")
  if(NOT EXISTS "${spdp_in}")
    message(FATAL_ERROR "include cmake/espp_rtps_on_subnet_only.cmake before "
                        "cmake/espp_rtps_spdp_locator_change.cmake")
  endif()
  # No fuzz: a hunk whose context has changed stops the build instead of landing nearby.
  execute_process(
    COMMAND "${MIB_PATCH_EXECUTABLE}" -s -F 0 -o "${spdp_out}.new" "${spdp_in}" "${spdp_patch}"
    RESULT_VARIABLE patch_result
    OUTPUT_VARIABLE patch_output
    ERROR_VARIABLE patch_output)
  if(NOT patch_result EQUAL 0)
    message(FATAL_ERROR "espp/rtps: cmake/espp_rtps_spdp_locator_change.patch does not apply "
                        "to SPDPAgent.cpp any more:\n${patch_output}")
  endif()
  file(COPY_FILE "${spdp_out}.new" "${spdp_out}" ONLY_IF_DIFFERENT)
  file(REMOVE "${spdp_out}.new" "${spdp_out}.new.rej" "${spdp_out}.new.orig")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${spdp_patch}")

  get_target_property(rtps_sources ${rtps_lib} SOURCES)
  list(TRANSFORM rtps_sources REPLACE ".*/espp_rtps/SPDPAgent\\.cpp$" "${spdp_out}")
  if(NOT "${spdp_out}" IN_LIST rtps_sources)
    message(FATAL_ERROR "espp/rtps: the rewritten SPDPAgent.cpp isn't among the component's sources")
  endif()
  set_target_properties(${rtps_lib} PROPERTIES SOURCES "${rtps_sources}")
  message(STATUS "espp/rtps: SPDPAgent.cpp built with the SPDP locator-change patch")
endif()
