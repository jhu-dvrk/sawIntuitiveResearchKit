// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019-2021 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-10-10

// system include
#include <iostream>

// Qt include
#include <QMessageBox>
#include <QComboBox>
#include <QLineEdit>

// cisst
#include <cisstMultiTask/mtsInterfaceRequired.h>

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitECMQtWidget.h>
#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitEndoscopeTypes.h>


CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsIntuitiveResearchKitECMQtWidget, mtsComponent, std::string);

mtsIntuitiveResearchKitECMQtWidget::mtsIntuitiveResearchKitECMQtWidget(const std::string & componentName, double periodInSeconds):
    mtsIntuitiveResearchKitArmQtWidget(componentName, periodInSeconds)
{
    CMN_ASSERT(InterfaceRequired);
    InterfaceRequired->AddEventHandlerWrite(&mtsIntuitiveResearchKitECMQtWidget::EndoscopeTypeEventHandler,
                                            this, "endoscope_type");
    InterfaceRequired->AddFunction("set_endoscope_type", set_endoscope_type);
}

void mtsIntuitiveResearchKitECMQtWidget::setupUiDerived(void)
{
    QHBoxLayout * endoscopeLayout = new QHBoxLayout;
    MainLayout->addLayout(endoscopeLayout);

    // status
    QLabel * label = new QLabel("Endoscope type");
    endoscopeLayout->addWidget(label);
    QLEEndoscopeType = new QLineEdit("");
    QLEEndoscopeType->setReadOnly(true);
    endoscopeLayout->addWidget(QLEEndoscopeType);

    // set endoscope type
    label = new QLabel("Set endoscope type");
    endoscopeLayout->addWidget(label);
    QCBEndoscopeOptions = new QComboBox();
    auto iter = mtsIntuitiveResearchKitEndoscopeTypes::TypeVectorString().begin();
    auto end = mtsIntuitiveResearchKitEndoscopeTypes::TypeVectorString().end();
    for (; iter != end; ++iter) {
        if (*iter != "ERROR") {
            QCBEndoscopeOptions->addItem((*iter).c_str());
        }
    }
    endoscopeLayout->addWidget(QCBEndoscopeOptions);
    endoscopeLayout->addStretch();

    // setup Qt Connection
    connect(this, SIGNAL(SignalEndoscopeType(QString)),
            this, SLOT(SlotEndoscopeTypeEventHandler(QString)));
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    connect(QCBEndoscopeOptions, &QComboBox::textActivated,
            this, &mtsIntuitiveResearchKitECMQtWidget::SlotEndoscopeTypeSelected);
#else
    connect(QCBEndoscopeOptions, SIGNAL(activated(QString)),
            this, SLOT(SlotEndoscopeTypeSelected(QString)));
#endif
}

void mtsIntuitiveResearchKitECMQtWidget::SlotEndoscopeTypeEventHandler(QString endoscopeType)
{
    QLEEndoscopeType->setText(endoscopeType);
}

void mtsIntuitiveResearchKitECMQtWidget::SlotEndoscopeTypeSelected(QString endoscopeType)
{
    std::string message = "Please confirm that the endoscope inserted matches: " + endoscopeType.toStdString();
    int answer = QMessageBox::warning(this, "mtsIntuitiveResearchKitECMQtWidget",
                                      message.c_str(),
                                      QMessageBox::No | QMessageBox::Yes);
    if (answer == QMessageBox::Yes) {
        set_endoscope_type(endoscopeType.toStdString());
    }
}

void mtsIntuitiveResearchKitECMQtWidget::EndoscopeTypeEventHandler(const std::string & endoscopeType)
{
    emit SignalEndoscopeType(QString(endoscopeType.c_str()));
}
