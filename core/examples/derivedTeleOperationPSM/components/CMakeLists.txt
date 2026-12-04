# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2011-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawIntuitiveResearchKitDerivedTeleOperationPSM VERSION 2.5.0)

set (REQUIRED_CISST_LIBRARIES
  cisstCommon
  cisstVector
  cisstOSAbstraction
  cisstMultiTask
  cisstParameterTypes
  cisstRobot
  cisstNumerical)

find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# catkin/ROS paths
cisst_set_output_path ()

# sawIntuitiveResearchKit has been compiled within cisst, we should
# find it automatically
find_package (sawTextToSpeech        1.5.0 REQUIRED)
find_package (sawRobotIO1394         2.5.0 REQUIRED)
find_package (sawControllers         2.3.0 REQUIRED)
find_package(sawIntuitiveResearchKit 2.5.0 REQUIRED)

if (sawIntuitiveResearchKit_FOUND)

  include_directories (
    ${CMAKE_BINARY_DIR}
    ${sawIntuitiveResearchKit_INCLUDE_DIR})

  link_directories (
    ${sawIntuitiveResearchKit_LIBRARY_DIR}
    ${sawTextToSpeech_LIBRARY_DIR}
    ${sawRobotIO1394_LIBRARY_DIR}
    ${sawControllers_LIBRARY_DIR})

  set (sawIntuitiveResearchKitDerivedTeleOperationPSM_INCLUDE_DIR
       "${sawIntuitiveResearchKitDerivedTeleOperationPSM_SOURCE_DIR}/include")

  include_directories (${sawIntuitiveResearchKitDerivedTeleOperationPSM_INCLUDE_DIR})

  add_library (sawIntuitiveResearchKitDerivedTeleOperationPSM
               "include/mtsDerivedTeleOperationPSM.h"
               "code/mtsDerivedTeleOperationPSM.cpp")

  target_link_libraries (sawIntuitiveResearchKitDerivedTeleOperationPSM PUBLIC
                         ${cisst_LIBRARIES}
                         ${sawIntuitiveResearchKit_LIBRARIES})

endif (sawIntuitiveResearchKit_FOUND)
