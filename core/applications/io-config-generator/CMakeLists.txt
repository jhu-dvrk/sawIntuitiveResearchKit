# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2023-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawIntuitiveResearchKitConfigGenerator VERSION 2.5.0)

# find cisst and make sure the required libraries have been compiled
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# catkin/ROS paths
cisst_set_output_path ()

set (sawIntuitiveResearchKitConfigGenerator_FILES
  ${sawIntuitiveResearchKitConfigGenerator_SOURCE_DIR}/calParser.py)

set (sawIntuitiveResearchKitConfigGenerator_PROGRAMS
  ${sawIntuitiveResearchKitConfigGenerator_SOURCE_DIR}/dvrk-io-config-generator.py)

add_custom_target (sawIntuitiveResearchKitConfigGenerator ALL)
foreach (_file ${sawIntuitiveResearchKitConfigGenerator_FILES} ${sawIntuitiveResearchKitConfigGenerator_PROGRAMS})
  add_custom_command (TARGET sawIntuitiveResearchKitConfigGenerator PRE_BUILD
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${EXECUTABLE_OUTPUT_PATH}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${_file}" "${EXECUTABLE_OUTPUT_PATH}"
    VERBATIM)
endforeach ()

install (
  FILES ${sawIntuitiveResearchKitConfigGenerator_FILES}
  COMPONENT sawIntuitiveResearchKit-Applications
  DESTINATION bin)

install (
  PROGRAMS ${sawIntuitiveResearchKitConfigGenerator_PROGRAMS}
  COMPONENT sawIntuitiveResearchKit-Applications
  DESTINATION bin)
