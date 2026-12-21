# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2023-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawIntuitiveResearchKitRemoveLogs VERSION 2.5.0)

# find cisst and make sure the required libraries have been compiled
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# catkin/ROS paths
cisst_set_output_path ()

set (sawIntuitiveResearchKitRemoveLogs_FILES
  ${sawIntuitiveResearchKitRemoveLogs_SOURCE_DIR}/dvrk-remove-logs.py)

add_custom_target (sawIntuitiveResearchKitRemoveLogs ALL)
foreach (_file ${sawIntuitiveResearchKitRemoveLogs_FILES})
  add_custom_command (TARGET sawIntuitiveResearchKitRemoveLogs PRE_BUILD
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${EXECUTABLE_OUTPUT_PATH}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${_file}" "${EXECUTABLE_OUTPUT_PATH}"
    VERBATIM)
endforeach ()

install (
  PROGRAMS ${sawIntuitiveResearchKitRemoveLogs_FILES}
  COMPONENT sawIntuitiveResearchKit-Applications
  DESTINATION bin)
