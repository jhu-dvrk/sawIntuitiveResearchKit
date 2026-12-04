// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-11-11

#ifndef _robManipulatorECM_h
#define _robManipulatorECM_h

#include <cisstRobot/robManipulator.h>
#include <cisstNumerical/nmrLSEISolver.h>

#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

class robManipulatorECM: public robManipulator
{

public:
    robManipulatorECM(const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    robManipulatorECM(const std::string& robotfilename,
                      const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    robManipulatorECM(const std::vector<robKinematics *> linkParms,
                      const vctFrame4x4<double>& Rtw0 = vctFrame4x4<double>());

    ~robManipulatorECM() {}

    robManipulator::Errno
    InverseKinematics(vctDynamicVector<double> & q,
                      const vctFrame4x4<double> & Rts,
                      double tolerance = 1e-12,
                      size_t Niterations = 1000,
                      double LAMBDA = 0.001);
};

#endif // _robManipulatorECM_h
