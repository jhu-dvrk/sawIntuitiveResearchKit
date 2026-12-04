// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2022 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2022-11-18

#ifndef _prmActuatorJointCouplingCheck_h
#define _prmActuatorJointCouplingCheck_h

#include <cisstParameterTypes/prmActuatorJointCoupling.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

/*! This function assumes the position actuator to joint matrix is
  defined and will check that all other matrices are consistant.
  If the other matrices are empty, this method will compute
  them. */
void CISST_EXPORT prmActuatorJointCouplingCheck(const size_t nbJoints,
                                                const size_t nbActuators,
                                                const prmActuatorJointCoupling & input,
                                                prmActuatorJointCoupling & result);

#endif // _prmActuatorJointCouplingCheck_h
