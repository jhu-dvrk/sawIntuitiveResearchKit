// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019-2021 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-08-07

#ifndef _mtsIntuitiveResearchKitPSMQtWidget_h
#define _mtsIntuitiveResearchKitPSMQtWidget_h

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitArmQtWidget.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitQtExport.h>

class QComboBox;

class CISST_EXPORT mtsIntuitiveResearchKitPSMQtWidget: public mtsIntuitiveResearchKitArmQtWidget
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsIntuitiveResearchKitPSMQtWidget(const std::string & componentName, double periodInSeconds = 50.0 * cmn_ms);
    ~mtsIntuitiveResearchKitPSMQtWidget() {}

protected:
    void setupUiDerived(void) override;
    void timerEventDerived(void) override;
    void SetDirectControl(const bool direct) override;

signals:
    void SignalToolType(QString toolType);
    void SignalToolTypeRequest(void);

private slots:
    void SlotToolTypeEventHandler(QString toolType);
    void SlotToolTypeRequestEventHandler(void);
    void SlotToolTypeSelected(QString toolType);

private:
    void ToolTypeEventHandler(const std::string & toolType);
    void ToolTypeRequestEventHandler(void);

    vctPlot2DOpenGLQtWidget * QVP2DJaw;
    QLineEdit * QLEToolType;
    QComboBox * QCBToolOptions;
    mtsFunctionWrite set_tool_type;
    mtsFunctionRead tool_list_size;
    mtsFunctionQualifiedRead tool_name;
    mtsFunctionQualifiedRead tool_full_description;

    QLineEdit * QLEJawPosition;
    QLineEdit * QLEJawVelocity;
    QLineEdit * QLEJawEffort;

    prmPositionJointSetQtWidget * QPJSJaw;

    vctPlot2DBase::Scale * m_scale_jaw;
    vctPlot2DBase::Signal * m_signal_jaw;
    vctPlot2DBase::Signal * m_signal_jaw_zero;

    struct {
        mtsFunctionRead measured_js;
        mtsFunctionRead configuration_js;
        mtsFunctionWrite move_jp;
    } Jaw;

    prmStateJoint m_jaw_measured_js;

};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsIntuitiveResearchKitPSMQtWidget);

#endif // _mtsIntuitiveResearchKitPSMQtWidget_h
