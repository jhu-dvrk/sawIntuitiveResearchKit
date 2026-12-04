// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-02-03

#ifndef _robGravityCompensation_h
#define _robGravityCompensation_h

#include <cisstParameterTypes/prmStateJoint.h>
#include <cisstVector/vctTypes.h>

class robGravityCompensation {
public:
    virtual ~robGravityCompensation() {}
    virtual vctVec compute(const prmStateJoint& state, vct3 gravity) = 0;
};

#endif // _robGravityCompensation_h
