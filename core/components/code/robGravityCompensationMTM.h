// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2018-2025 Johns Hopkins University

// Created on: 2018

#ifndef _robGravityCompensationMTM_h
#define _robGravityCompensationMTM_h

#include <cisstVector/vctDynamicMatrixTypes.h>
#include <cisstVector/vctDynamicVectorTypes.h>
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

        vctVec Pos;
        vctVec Neg;
        vctVec BetaVelAmp;
        vctVec UpperEffortsLimit;
        vctVec LowerEffortsLimit;
        vctVec DBVel;
        vctVec SatVel;
        vctVec FricCompRatio;

        size_t JointCount(void) const {
            return UpperEffortsLimit.size();
        }
        size_t DynamicParameterCount(void) const {
            return Pos.size();
        }
    };

    static CreationResult Create(const Json::Value & jsonConfig);
    robGravityCompensationMTM(const Parameters & parameters,int version);
    vctVec compute(const prmStateJoint& state, vct3 CMN_UNUSED(gravity)) override;

private:
    static void AssignRegressor(const vctVec & q, vctMat & regressor);
    void LimitEfforts(vctVec & efforts) const;
    void ComputeAlphaVel(const vctVec & q_dot);
    void ComputeBetaVel(const vctVec & q_dot);

    const Parameters mParameters;
    vctMat mRegressor;
    vctVec mOnes;
    vctVec mGravityEfforts;
    vctVec mTauPos;
    vctVec mTauNeg;
    vctVec mBeta;
    vctVec mOneMinusBeta;
    vctVec mAlpha;
    vctVec mOneMinusAlpha;
    const int mVersion = 0;
};

#endif // _robGravityCompensationMTM_h
