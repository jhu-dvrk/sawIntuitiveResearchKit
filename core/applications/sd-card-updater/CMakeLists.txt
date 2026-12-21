# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2023-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawIntuitiveResearchKitSDCardUpdater VERSION 2.5.0)

# find cisst and make sure the required libraries have been compiled
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# catkin/ROS paths
cisst_set_output_path ()

set (sawIntuitiveResearchKitSDCardUpdater_FILES
  ${sawIntuitiveResearchKitSDCardUpdater_SOURCE_DIR}/dvrk-sd-card-updater.py)

add_custom_target (sawIntuitiveResearchKitSDCardUpdater ALL)
foreach (_file ${sawIntuitiveResearchKitSDCardUpdater_FILES})
  add_custom_command (TARGET sawIntuitiveResearchKitSDCardUpdater PRE_BUILD
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${EXECUTABLE_OUTPUT_PATH}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${_file}" "${EXECUTABLE_OUTPUT_PATH}"
    VERBATIM)
endforeach ()

install (
  PROGRAMS ${sawIntuitiveResearchKitSDCardUpdater_FILES}
  COMPONENT sawIntuitiveResearchKit-Applications
  DESTINATION bin)
