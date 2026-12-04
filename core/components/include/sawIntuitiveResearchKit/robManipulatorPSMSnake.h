// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2017 Johns Hopkins University

// Authors: Simon Leonard, Anton Deguet
// Created on: 2017-03-07

#ifndef _robManipulatorPSMSnake_h
#define _robManipulatorPSMSnake_h

#include <cisstRobot/robManipulator.h>
#include <cisstVector/vctDynamicVectorTypes.h>
#include <cisstVector/vctDynamicMatrixTypes.h>
#include <cisstNumerical/nmrLSEISolver.h>

#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

class robManipulatorPSMSnake: public robManipulator
{

public:
    robManipulatorPSMSnake(const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    robManipulatorPSMSnake(const std::string& robotfilename,
                           const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    robManipulatorPSMSnake(const std::vector<robKinematics *> linkParms,
                           const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    ~robManipulatorPSMSnake() {}

    // Six independent arm coordinates; expansion is local to kinematic calls.
    static vctDoubleVec FullJoints(const vctDoubleVec & active);
    static vctDoubleVec ActiveJoints(const vctDoubleVec & full);
    vctFrm4x4 ForwardKinematics(const vctDoubleVec & q, int N = -1) const override;
    bool JacobianBodyActive(const vctDoubleVec & q, vctDoubleMat & J) const;
    bool JacobianSpatialActive(const vctDoubleVec & q, vctDoubleMat & J) const;


    vctReturnDynamicVector<double>
    ConstrainedRMRC(const vctDynamicVector<double> & q,
                    const vctFixedSizeVector<double, 6> & vw);

    robManipulator::Errno
    InverseKinematics(vctDynamicVector<double> & q,
                      const vctFrame4x4<double> & Rts,
                      double tolerance = 1e-12,
                      size_t Niterations = 1000,
                      double LAMBDA = 0.001);

private:
    void Resize(void);

    struct {
        // Ex = f
        vctDynamicMatrix<double> E;
        vctDynamicMatrix<double> f;

        // || Ax - B ||
        vctDynamicMatrix<double> A;
        vctDynamicMatrix<double> b;

        // storage for LSEI
        vctDynamicMatrix<double> G;
        vctDynamicMatrix<double> h;

        // solver
        nmrLSEISolver lsei;
    } m;
};

#endif // _robManipulatorPSMSnake_h
