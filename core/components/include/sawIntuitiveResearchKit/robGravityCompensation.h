// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-02-03

#ifndef _robGravityCompensation_h
#define _robGravityCompensation_h

#include <Eigen/Core>
#include <cisstParameterTypes/prmStateJoint.h>

class robGravityCompensation {
public:
    virtual ~robGravityCompensation() {}

    virtual void setGravity(const Eigen::Vector3d& gravity) = 0;
    virtual Eigen::VectorXd compute(const prmStateJoint& state) = 0;
};

#endif // _robGravityCompensation_h
