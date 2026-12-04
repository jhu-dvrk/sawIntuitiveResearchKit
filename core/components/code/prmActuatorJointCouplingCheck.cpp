// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2022 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2022-11-18

#include <Eigen/QR>
#include <sawIntuitiveResearchKit/prmActuatorJointCouplingCheck.h>

void prmActuatorJointCouplingCheck(const size_t nbJoints,
                                   const size_t nbActuators,
                                   const prmActuatorJointCoupling & input,
                                   prmActuatorJointCoupling & result)
{
    if ((input.ActuatorToJointPosition().rows() != (Eigen::Index)nbJoints) ||
        (input.ActuatorToJointPosition().cols() != (Eigen::Index)nbActuators)) {
        cmnThrow("prmActuatorJointCouplingCheck: invalid size for ActuatorToJointPosition");
    }

    result.ActuatorToJointPosition() = input.ActuatorToJointPosition();

    // if we get an empty matrix, compute the inverse
    if (input.JointToActuatorPosition().size() == 0) {
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(input.ActuatorToJointPosition());
        result.JointToActuatorPosition() = cod.pseudoInverse();
    } else {
        if ((input.JointToActuatorPosition().rows() != (Eigen::Index)nbActuators) ||
            (input.JointToActuatorPosition().cols() != (Eigen::Index)nbJoints)) {
            cmnThrow("prmActuatorJointCouplingCheck: invalid size for JointToActuatorPosition");
        }
        result.JointToActuatorPosition() = input.JointToActuatorPosition();
    }

    // if we get an empty matrix, compute the transpose
    if (input.ActuatorToJointEffort().size() == 0) {
        result.ActuatorToJointEffort() = result.JointToActuatorPosition().transpose();
    } else {
        if ((input.ActuatorToJointEffort().rows() != (Eigen::Index)nbJoints) ||
            (input.ActuatorToJointEffort().cols() != (Eigen::Index)nbActuators)) {
            cmnThrow("prmActuatorJointCouplingCheck: invalid size for ActuatorToJointEffort");
        }
        result.ActuatorToJointEffort() = input.ActuatorToJointEffort();
    }

    // if we get an empty matrix, compute the inverse
    if (input.JointToActuatorEffort().size() == 0) {
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> cod(result.ActuatorToJointEffort());
        result.JointToActuatorEffort() = cod.pseudoInverse();
    } else {
        if ((input.JointToActuatorEffort().rows() != (Eigen::Index)nbActuators) ||
            (input.JointToActuatorEffort().cols() != (Eigen::Index)nbJoints)) {
            cmnThrow("prmActuatorJointCouplingCheck: invalid size for JointToActuatorEffort");
        }
        result.JointToActuatorEffort() = input.JointToActuatorEffort();
    }
}
