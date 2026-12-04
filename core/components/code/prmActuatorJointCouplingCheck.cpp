// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2022 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2022-11-18

#include <sawIntuitiveResearchKit/prmActuatorJointCouplingCheck.h>
#include <cisstNumerical/nmrInverse.h>

void prmActuatorJointCouplingCheck(const size_t nbJoints,
                                   const size_t nbActuators,
                                   const prmActuatorJointCoupling & input,
                                   prmActuatorJointCoupling & result)
{
  if ((input.ActuatorToJointPosition().rows() != nbJoints) ||
        (input.ActuatorToJointPosition().cols() != nbActuators)) {
        cmnThrow("prmActuatorJointCouplingCheck: invalid size for ActuatorToJointPosition");
    }
    result.ActuatorToJointPosition()
        .ForceAssign(input.ActuatorToJointPosition());

    // if we get an empty matrix, compute the inverse
    if (input.JointToActuatorPosition().size() == 0) {
        result.JointToActuatorPosition()
            .ForceAssign(input.ActuatorToJointPosition());
        nmrInverse(result.JointToActuatorPosition());
    } else {
        if ((input.JointToActuatorPosition().rows() != nbActuators) ||
            (input.JointToActuatorPosition().cols() != nbJoints)) {
            cmnThrow("prmActuatorJointCouplingCheck: invalid size for JointToActuatorPosition");
        }
        result.JointToActuatorPosition()
            .ForceAssign(input.JointToActuatorPosition());
    }

    // if we get an empty matrix, compute the transpose
    if (input.ActuatorToJointEffort().size() == 0) {
        result.ActuatorToJointEffort()
            .ForceAssign(result.JointToActuatorPosition().Transpose());
    } else {
        if ((input.ActuatorToJointEffort().rows() != nbJoints) ||
            (input.ActuatorToJointEffort().cols() != nbActuators)) {
            cmnThrow("prmActuatorJointCouplingCheck: invalid size for ActuatorToJointEffort");
        }
        result.ActuatorToJointEffort()
            .ForceAssign(input.ActuatorToJointEffort());
    }

    // if we get an empty matrix, compute the transpose
    if (input.JointToActuatorEffort().size() == 0) {
        result.JointToActuatorEffort()
            .ForceAssign(result.ActuatorToJointEffort());
        nmrInverse(result.JointToActuatorEffort());
    } else {
        if ((input.JointToActuatorEffort().rows() != nbActuators) ||
            (input.JointToActuatorEffort().cols() != nbJoints)) {
            cmnThrow("prmActuatorJointCouplingCheck: invalid size for JointToActuatorEffort");
        }
        result.JointToActuatorEffort()
            .ForceAssign(input.JointToActuatorEffort());
    }
}
