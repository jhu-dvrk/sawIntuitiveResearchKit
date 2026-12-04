// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019-2021 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-10-10

#ifndef _mtsIntuitiveResearchKitECMQtWidget_h
#define _mtsIntuitiveResearchKitECMQtWidget_h

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitArmQtWidget.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitQtExport.h>

class QComboBox;

class CISST_EXPORT mtsIntuitiveResearchKitECMQtWidget: public mtsIntuitiveResearchKitArmQtWidget
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsIntuitiveResearchKitECMQtWidget(const std::string & componentName, double periodInSeconds = 50.0 * cmn_ms);
    ~mtsIntuitiveResearchKitECMQtWidget() {}

protected:
    void setupUiDerived(void) override;

signals:
    void SignalEndoscopeType(QString toolType);

private slots:
    void SlotEndoscopeTypeEventHandler(QString toolType);
    void SlotEndoscopeTypeSelected(QString toolType);

private:
    void EndoscopeTypeEventHandler(const std::string & toolType);

    QLineEdit * QLEEndoscopeType;
    QComboBox * QCBEndoscopeOptions;
    mtsFunctionWrite set_endoscope_type;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsIntuitiveResearchKitECMQtWidget);

#endif // _mtsIntuitiveResearchKitECMQtWidget_h
