// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2023 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2023-01-05

#ifndef _prmConfigurationJointFromManipulator_h
#define _prmConfigurationJointFromManipulator_h

#include <cisstRobot/robManipulator.h>
#include <cisstParameterTypes/prmConfigurationJoint.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

/*! This function extracts some information from cisstRobot
  robManipulator to update a prmConfigurationJoint.  It updates the
  names, types as well as position and effort limits.  The size
  parameter is used to resize the prmConfigurationJoint object.  This
  must be greater or equal to the manipulator's size (e.g. number of
  joints). */
void CISST_EXPORT prmConfigurationJointFromManipulator(const robManipulator & manipulator,
                                                       const size_t configuration_js_size,
                                                       prmConfigurationJoint & result);

#endif // _prmConfigurationJointFromManipulator_h
