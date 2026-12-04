// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2018-2025 Johns Hopkins University

// Created on: 2018

#ifndef _robGravityCompensationMTM_h
#define _robGravityCompensationMTM_h

#include <Eigen/Dense>
#include <json/json.h>

#include <sawIntuitiveResearchKit/robGravityCompensation.h>

// always include last
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>
class CISST_EXPORT robGravityCompensationMTM : public robGravityCompensation
{
public:
    struct CreationResult {
        inline CreationResult(robGravityCompensationMTM * ptr, const std::string & msg):
            Pointer(ptr),
            ErrorMessage(msg) {}

        robGravityCompensationMTM * Pointer = nullptr;
        std::string ErrorMessage = "";
    };

    struct Parameters {
        Eigen::VectorXd Pos;
        Eigen::VectorXd Neg;
        Eigen::VectorXd BetaVelAmp;
        Eigen::VectorXd UpperEffortsLimit;
        Eigen::VectorXd LowerEffortsLimit;
        Eigen::VectorXd DBVel;
        Eigen::VectorXd SatVel;
        Eigen::VectorXd FricCompRatio;

        size_t JointCount(void) const {
            return UpperEffortsLimit.size();
        }
        size_t DynamicParameterCount(void) const {
            return Pos.size();
        }
    };

    static CreationResult Create(const Json::Value & jsonConfig);
    robGravityCompensationMTM(const Parameters & parameters,int version);

    // Gravity is ignored by robGravityCompensationMTM
    void setGravity(const Eigen::Vector3d& CMN_UNUSED(gravity)) override;

    Eigen::VectorXd compute(const prmStateJoint& state) override;

private:
    static void AssignRegressor(const Eigen::VectorXd& q, Eigen::MatrixXd& regressor);
    void LimitEfforts(Eigen::VectorXd& efforts) const;
    void ComputeAlphaVel(const Eigen::VectorXd& q_dot);
    void ComputeBetaVel(const Eigen::VectorXd& q_dot);

    const Parameters mParameters;
    Eigen::MatrixXd mRegressor;
    Eigen::VectorXd mOnes;
    Eigen::VectorXd mGravityEfforts;
    Eigen::VectorXd mTauPos;
    Eigen::VectorXd mTauNeg;
    Eigen::VectorXd mBeta;
    Eigen::VectorXd mOneMinusBeta;
    Eigen::VectorXd mAlpha;
    Eigen::VectorXd mOneMinusAlpha;
    const int mVersion = 0;
};

#endif // _robGravityCompensationMTM_h
