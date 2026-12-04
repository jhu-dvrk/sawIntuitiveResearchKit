// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2017 Johns Hopkins University

// Authors: Simon Leonard, Anton Deguet
// Created on: 2017-03-07

#ifndef _robManipulatorPSMSnake_h
#define _robManipulatorPSMSnake_h

#include <sawIntuitiveResearchKit/robManipulatorGeneric.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

// Six independent coordinates drive eight links. Each wrist bend is shared
// equally by a pair of joints, entirely within the kinematics boundary.
class CISST_EXPORT robManipulatorPSMSnake: public robManipulator
{
public:
    robManipulatorPSMSnake(const prmConfigurationJoint & fullConfig, const KDL::Chain & fullChain);

    static Eigen::VectorXd FullJoints(const Eigen::VectorXd & active);
    static Eigen::VectorXd ActiveJoints(const Eigen::VectorXd & full);
    int numJoints() const override { return 6; }
    void computeJacobians(const Eigen::VectorXd & joints) override;

protected:
    robManipulatorPSMSnake * raw_clone() const override;
    void internalForwardKinematics(const Eigen::VectorXd & joints,
                                    Eigen::Isometry3d & pose, int segments) override;
    bool internalInverseKinematics(const Eigen::Isometry3d & goal,
                                    Eigen::VectorXd & joints, std::string & error) override;

private:
    const prmConfigurationJoint mFullConfig;
    const KDL::Chain mFullChain;
    robManipulatorGeneric mFullManipulator;
};

#endif // _robManipulatorPSMSnake_h
