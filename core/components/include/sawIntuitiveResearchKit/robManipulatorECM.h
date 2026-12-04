// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-11-11

#ifndef _robManipulatorECM_h
#define _robManipulatorECM_h

#include <sawIntuitiveResearchKit/robManipulatorGeneric.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>

class robManipulatorECM : public robManipulatorGeneric
{
protected:
    robManipulatorECM* raw_clone() const override;

    bool internalInverseKinematics(
        const Eigen::Isometry3d& goal_pose,
        Eigen::VectorXd& joint_positions,
        std::string& error_message
    ) override;

public:
    robManipulatorECM(
        const prmConfigurationJoint& joint_config, const KDL::Chain& chain
    );

private:
    const double insertion_offset;
};

#endif
