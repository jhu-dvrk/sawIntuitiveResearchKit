// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019-2020 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-11-11

#ifndef _robManipulatorMTM_h
#define _robManipulatorMTM_h

#include <cisstRobot/robManipulator.h>
#include <cisstNumerical/nmrLSEISolver.h>

#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

class robManipulatorMTM: public robManipulator
{

public:
    robManipulatorMTM(const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    robManipulatorMTM(const std::string& robotfilename,
                      const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    robManipulatorMTM(const std::vector<robKinematics *> linkParms,
                      const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    ~robManipulatorMTM() {}

    robManipulator::Errno
    InverseKinematics(vctDynamicVector<double> & q,
                      const vctFrame4x4<double> & Rts,
                      double tolerance = 1e-12,
                      size_t Niterations = 1000,
                      double LAMBDA = 0.001);

    double FindOptimalPlatformAngle(const vctDynamicVector<double> & q,
                                    const vctFrame4x4<double> & Rt07) const;
};

#endif // _robManipulatorMTM_h
