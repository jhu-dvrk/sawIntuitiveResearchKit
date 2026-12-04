// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2020 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2020-04-28

#ifndef _mtsIntuitiveResearchKitMTMQtWidget_h
#define _mtsIntuitiveResearchKitMTMQtWidget_h

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitArmQtWidget.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitQtExport.h>

class QLineEdit;

class CISST_EXPORT mtsIntuitiveResearchKitMTMQtWidget: public mtsIntuitiveResearchKitArmQtWidget
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsIntuitiveResearchKitMTMQtWidget(const std::string & componentName, double periodInSeconds = 50.0 * cmn_ms);
    ~mtsIntuitiveResearchKitMTMQtWidget() {}

protected:
    void setupUiDerived(void) override;
    void timerEventDerived(void) override;

    mtsFunctionRead gripper_measured_js;
    QLineEdit * QLEGripperPosition;
    prmStateJoint m_gripper_measured_js;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsIntuitiveResearchKitMTMQtWidget);

#endif // _mtsIntuitiveResearchKitMTMQtWidget_h
