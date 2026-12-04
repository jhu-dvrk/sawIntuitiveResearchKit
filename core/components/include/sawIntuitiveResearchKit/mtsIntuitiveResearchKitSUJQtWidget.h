// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2023 Johns Hopkins University

// Authors: Anton Deguet, Youri Tan
// Created on: 2013-08-24

#ifndef _mtsIntuitiveResearchKitSUJQtWidget_h
#define _mtsIntuitiveResearchKitSUJQtWidget_h

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitArmQtWidget.h>
#include <cisstParameterTypes/prmStateJoint.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitQtExport.h>


class CISST_EXPORT mtsIntuitiveResearchKitSUJQtWidget: public mtsIntuitiveResearchKitArmQtWidget
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsIntuitiveResearchKitSUJQtWidget(const std::string & componentName, double periodInSeconds = 50.0 * cmn_ms);
    ~mtsIntuitiveResearchKitSUJQtWidget() {}

    void Startup(void);

protected:
    void setupUiDerived(void);
    void timerEventDerived(void);

    vctQtWidgetDynamicVectorDoubleRead * QVBrakeCurrentWidget;
    vctQtWidgetDynamicVectorDoubleRead * QVExtraVoltagesWidget;
    vctQtWidgetDynamicVectorDoubleRead * QVPrimaryVoltagesWidget;
    vctQtWidgetDynamicVectorDoubleRead * QVSecondaryVoltagesWidget;

    vctQtWidgetDynamicVectorDoubleWrite * QVPotentiometerRecalibrationStartWidget;
    vctQtWidgetDynamicVectorDoubleWrite * QVPotentiometerRecalibrationFinishWidget;

    bool mShowMore;

    QPushButton * QPBClutch;
    QPushButton * QPBShowMore;
    QWidget * QWMore;
    QPushButton * QPBLiftDown;
    QPushButton * QPBLiftUp;
    QPushButton * QPBManualRecalibration;

    mtsFunctionWrite Clutch;
    mtsFunctionWrite SetLiftVelocity;

    vctDoubleVec JointPositionStart;
    vctDoubleVec JointPositionFinish;
    vctDoubleVec JointVoltageStart;
    vctDoubleVec JointVoltageFinish;
    double BrakeCurrent;

    mtsFunctionRead GetBrakeCurrent;

    mtsFunctionRead GetPrimaryVoltages;
    mtsFunctionRead GetSecondaryVoltages;
    mtsFunctionRead GetExtraVoltages;
    vctDoubleMat mJointsRecalibrationMatrix;
    vctDoubleVec mVoltages[2];
    vctDoubleVec mVoltagesExtra;
    mtsFunctionWrite SetRecalibrationMatrix;

protected slots:
    void SlotShowMore(void);

    void SlotManualRecalibration(void);
    void SlotClutchPressed(void);
    void SlotClutchReleased(void);

    void SlotVelocityDownPressed(void);
    void SlotVelocityUpPressed(void);
    void SlotVelocityReleased(void);

    void SlotRecalibrationStartChanged(void);
    void SlotRecalibrationFinishChanged(void);

};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsIntuitiveResearchKitSUJQtWidget);

#endif // _mtsIntuitiveResearchKitSUJQtWidget_h
