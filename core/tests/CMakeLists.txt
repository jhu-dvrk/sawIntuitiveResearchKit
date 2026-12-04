# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2019-2026 Johns Hopkins University

# CMakeLists for sawIntuitiveResearchKit tests

cmake_minimum_required(VERSION 3.16)
project (sawIntuitiveResearchKitTests VERSION 2.5.0)

# create a list of required cisst libraries
set (REQUIRED_CISST_LIBRARIES
  cisstCommon
  cisstVector
  cisstNumerical
  cisstOSAbstraction
  cisstMultiTask
  cisstParameterTypes
  cisstRobot
  cisstTestsDriver)

# find cisst and make sure the required libraries have been compiled
find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# catkin/ROS paths
cisst_is_catkin_build (sawIntuitiveResearchKitTests_IS_CATKIN_BUILT)
if (sawIntuitiveResearchKitTests_IS_CATKIN_BUILT)
  set (EXECUTABLE_OUTPUT_PATH "${CATKIN_DEVEL_PREFIX}/bin")
endif ()

# sawIntuitiveResearchKit has been compiled within cisst, we should find it automatically
find_package (sawIntuitiveResearchKit REQUIRED)

if (sawIntuitiveResearchKit_FOUND)

  # sawIntuitiveResearchKit configuration
  include_directories (${sawIntuitiveResearchKit_INCLUDE_DIR})
  link_directories (${sawIntuitiveResearchKit_LIBRARY_DIR})

  add_executable (sawIntuitiveResearchKitTests
    mtsIntuitiveResearchKitPSMTest.cpp
    robManipulatorTest.cpp
    robManipulatorTest.h)

  set_property (TARGET sawIntuitiveResearchKitTests PROPERTY FOLDER "sawIntuitiveResearchKit")

  # link against non cisst libraries and cisst components
  target_link_libraries (sawIntuitiveResearchKitTests PRIVATE
                         ${sawIntuitiveResearchKit_LIBRARIES}
                         ${cisst_LIBRARIES})

endif (sawIntuitiveResearchKit_FOUND)
