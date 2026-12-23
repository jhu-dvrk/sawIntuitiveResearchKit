// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2021 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-08-24

// system include
#include <iostream>

// Qt include
#include <QString>
#include <QPushButton>
#include <QCheckBox>
#include <QLineEdit>
#include <QMessageBox>
#include <QScrollBar>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QTimerEvent>

// cisst
#include <cisstMultiTask/mtsInterfaceRequired.h>
#include <cisstParameterTypes/prmPositionJointGet.h>

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKit.h>
#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitArmQtWidget.h>


CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsIntuitiveResearchKitArmQtWidget, mtsComponent, std::string);

mtsIntuitiveResearchKitArmQtWidget::mtsIntuitiveResearchKitArmQtWidget(const std::string & componentName, double periodInSeconds):
    mtsComponent(componentName),
    TimerPeriodInMilliseconds(periodInSeconds * 1000),
    DirectControl(false),
    LogEnabled(false)
{
    this->AddTag("UI");
    QMMessage = new mtsMessageQtWidget();
    QPOState = new prmOperatingStateQtWidget();

    // Setup CISST Interface
    InterfaceRequired = AddInterfaceRequired("Manipulator");
    if (InterfaceRequired) {
        InterfaceRequired->AddEventHandlerWrite(&mtsIntuitiveResearchKitArmQtWidget::DesiredStateEventHandler,
                                                this, "desired_state");
        QMMessage->SetInterfaceRequired(InterfaceRequired);
        InterfaceRequired->AddFunction("configuration_js", Arm.configuration_js);
        QPOState->SetInterfaceRequired(InterfaceRequired);
        InterfaceRequired->AddFunction("measured_js", Arm.measured_js);
        InterfaceRequired->AddFunction("measured_cp", Arm.measured_cp);
        InterfaceRequired->AddFunction("body/measured_cf", Arm.measured_cf_body, MTS_OPTIONAL);
        InterfaceRequired->AddFunction("move_jp", Arm.move_jp, MTS_OPTIONAL);
        InterfaceRequired->AddFunction("period_statistics", Arm.period_statistics);
        InterfaceRequired->AddEventReceiver("trajectory_j/ratio", Arm.trajectory_j_ratio, MTS_OPTIONAL);
        InterfaceRequired->AddFunction("trajectory_j/set_ratio", Arm.trajectory_j_set_ratio, MTS_OPTIONAL);

        Arm.trajectory_j_ratio.SetHandler(&mtsIntuitiveResearchKitArmQtWidget::TrajectoryJointRatioEventHandler,
                                          this);
    }
}

void mtsIntuitiveResearchKitArmQtWidget::Configure(const std::string &filename)
{
    this->Logger()->info("Configure: {}", filename);
}

void mtsIntuitiveResearchKitArmQtWidget::Startup(void)
{
    setupUi();
    DisplayTimerId = startTimer(TimerPeriodInMilliseconds); // ms
    PlotTimerId = startTimer(PlotSamplePeriodInMilliseconds, Qt::PreciseTimer);
    if (!LogEnabled) {
        QMMessage->hide();
    }
    if (!parent()) {
        show();
    }
}

void mtsIntuitiveResearchKitArmQtWidget::Cleanup(void)
{
    this->hide();
}

void mtsIntuitiveResearchKitArmQtWidget::closeEvent(QCloseEvent * event)
{
    int answer = QMessageBox::warning(this, tr("mtsIntuitiveResearchKitArmQtWidget"),
                                      tr("Do you really want to quit this application?"),
                                      QMessageBox::No | QMessageBox::Yes);
    if (answer == QMessageBox::Yes) {
        event->accept();
        QCoreApplication::exit();
    } else {
        event->ignore();
    }
}

void mtsIntuitiveResearchKitArmQtWidget::timerEvent(QTimerEvent * event)
{
    // make sure we should update the display
    if (this->isHidden()) {
        return;
    }

    mtsExecutionResult executionResult;

    // plots are sampled faster than the display is refreshed
    if (event->timerId() == PlotTimerId) {
        executionResult = Arm.measured_cf_body(Wrench);
        if (executionResult && Wrench.Valid()) {
            QFTWidget->addPlotSample(Wrench.F(), Wrench.T(), Wrench.Timestamp());
        }
        this->timerPlotDerived();
        return;
    }

    executionResult = Arm.measured_js(StateJoint);
    if (executionResult) {
        if ((ConfigurationJoint.Name().size() != StateJoint.Name().size())
            && (Arm.configuration_js.IsValid())) {
            Arm.configuration_js(ConfigurationJoint);
            QSJWidget->SetConfiguration(ConfigurationJoint);
        }
        QSJWidget->SetValue(StateJoint);
    }

    executionResult = Arm.measured_cp(Position);
    if (executionResult) {
        QCPGWidget->SetValue(Position);
    }

    executionResult = Arm.measured_cf_body(Wrench);
    if (executionResult) {
        if (Wrench.Valid()) {
            QFTWidget->setValue(Wrench.F(), Wrench.T(), Wrench.Timestamp());
        }
    }

    Arm.period_statistics(IntervalStatistics);
    QMIntervalStatistics->SetValue(IntervalStatistics);

    // for derived classes
    this->timerEventDerived();
}

void mtsIntuitiveResearchKitArmQtWidget::DesiredStateEventHandler(const std::string & state)
{
    emit SignalDesiredState(QString(state.c_str()));
}

void mtsIntuitiveResearchKitArmQtWidget::TrajectoryJointRatioEventHandler(const double & ratio)
{
    emit SignalTrajectoryJointRatio(ratio);
}

void mtsIntuitiveResearchKitArmQtWidget::SlotLogEnabled(void)
{
    LogEnabled = QPBLog->isChecked();
    if (LogEnabled) {
        QMMessage->show();
    } else {
        QMMessage->hide();
    }
}

void mtsIntuitiveResearchKitArmQtWidget::SlotEnableDirectControl(bool toggle)
{
    SetDirectControl(toggle); // this is virtual and might be redefined in derived classes
}

void mtsIntuitiveResearchKitArmQtWidget::SetDirectControl(const bool direct)
{
    DirectControl = direct;
    QPOState->setEnabled(direct);
    if (direct) {
        QFJoints->show();
        QPJSWidget->Read();
        // SUJ don't have trajectory ratio
        if (!Arm.trajectory_j_set_ratio.IsValid()) {
            QSBTrajectoryRatio->hide();
        }
    } else {
        QFJoints->hide();
    }
}

void mtsIntuitiveResearchKitArmQtWidget::SlotDesiredStateEventHandler(QString state)
{
    QLEDesiredState->setText(state);
}

void mtsIntuitiveResearchKitArmQtWidget::SlotTrajectoryJointRatio(double ratio)
{
    // convert percentage to [0,1]
    Arm.trajectory_j_set_ratio(ratio / 100.0);
}

void mtsIntuitiveResearchKitArmQtWidget::SlotTrajectoryJointRatioEventHandler(double ratio)
{
    QSBTrajectoryRatio->blockSignals(true); {
        QFont f = QSBTrajectoryRatio->font();
        f.setStrikeOut(ratio == 0.0);
        QSBTrajectoryRatio->setFont(f);
        QSBTrajectoryRatio->setValue(ratio * 100.0);
    } QSBTrajectoryRatio->blockSignals(false);
}

void mtsIntuitiveResearchKitArmQtWidget::setupUi(void)
{
    MainLayout = new QVBoxLayout;
    MainLayout->setContentsMargins(1, 1, 1, 1);

    QGridLayout * topLayout = new QGridLayout;
    topLayout->setContentsMargins(1, 1, 1, 1);
    topLayout->setColumnStretch(1, 1);

    MainLayout->addLayout(topLayout);

    // timing
    QMIntervalStatistics = new mtsIntervalStatisticsQtWidget();
    topLayout->addWidget(QMIntervalStatistics, 0, 0);

    // joint state
    QSJWidget = new prmStateJointQtWidget();
    QSJWidget->setupUi();
    QSJWidget->SetPrismaticRevoluteFactors(1.0 / cmn_mm, cmn180_PI);
    topLayout->addWidget(QSJWidget, 0, 1);

    // 3D position
    QCPGWidget = new prmPositionCartesianGetQtWidget();
    QCPGWidget->SetPrismaticRevoluteFactors(1.0 / cmn_mm, cmn180_PI);
    topLayout->addWidget(QCPGWidget, 1, 0);

    // wrench
    EffortLayout = new QHBoxLayout();
    EffortLayout->setSpacing(2);
    EffortLayout->setContentsMargins(0, 0, 0, 0);
    QFTWidget = new EigenQt::WrenchWidget();
    EffortLayout->addWidget(QFTWidget);
    topLayout->addLayout(EffortLayout, 1, 1);

    // state
    QHBoxLayout * stateLayout = new QHBoxLayout;
    stateLayout->setContentsMargins(1, 1, 1, 1);
    MainLayout->addLayout(stateLayout);

    // messages on/off
    QPBLog = new QPushButton("Messages");
    QPBLog->setCheckable(true);
    stateLayout->addWidget(QPBLog);
    QCBEnableDirectControl = new QCheckBox("Direct control");
    stateLayout->addWidget(QCBEnableDirectControl);

    QLabel * label = new QLabel("Desired");
    stateLayout->addWidget(label);
    QLEDesiredState = new QLineEdit("");
    QLEDesiredState->setReadOnly(true);
    stateLayout->addWidget(QLEDesiredState);

    // operating state
    QPOState->setupUi();
    stateLayout->addWidget(QPOState);

    // set joint goal
    QFJoints = new QFrame();
    QFJoints->setFrameStyle(QFrame::StyledPanel | QFrame::Sunken);
    QHBoxLayout * jointsLayout = new QHBoxLayout;
    jointsLayout->setContentsMargins(1, 1, 1, 1);
    QFJoints->setLayout(jointsLayout);

    QFont font;
    font.setBold(true);
    QLabel * jointsTitle = new QLabel("Joints");
    jointsTitle->setFont(font);
    jointsLayout->addWidget(jointsTitle);

    QPJSWidget = new prmPositionJointSetQtWidget();
    QPJSWidget->setupUi();
    QPJSWidget->measured_js = &(Arm.measured_js);
    QPJSWidget->configuration_js = &(Arm.configuration_js);
    QPJSWidget->move_jp = &(Arm.move_jp);
    QPJSWidget->SetPrismaticRevoluteFactors(1.0 / cmn_mm, cmn180_PI);
    jointsLayout->addWidget(QPJSWidget);

    QSBTrajectoryRatio = new QDoubleSpinBox;
    QSBTrajectoryRatio->setMaximum(100.0);
    QSBTrajectoryRatio->setMinimum(1.0);
    QSBTrajectoryRatio->setSingleStep(1.0);
    QSBTrajectoryRatio->setValue(100.0 * mtsIntuitiveResearchKit::JointTrajectory::ratio);
    QSBTrajectoryRatio->setSuffix("%");
    jointsLayout->addWidget(QSBTrajectoryRatio);

    MainLayout->addWidget(QFJoints);

    // for derived classes
    this->setupUiDerived();

    // messages
    QMMessage->setupUi();
    MainLayout->addWidget(QMMessage);

    setLayout(MainLayout);
    setWindowTitle("Manipulator");
    resize(sizeHint());

    // setup Qt Connection
    connect(this, SIGNAL(SignalDesiredState(QString)),
            this, SLOT(SlotDesiredStateEventHandler(QString)));
    connect(this, SIGNAL(SignalTrajectoryJointRatio(double)),
            this, SLOT(SlotTrajectoryJointRatioEventHandler(double)));
    connect(QSBTrajectoryRatio, SIGNAL(valueChanged(double)),
            this, SLOT(SlotTrajectoryJointRatio(double)));
    connect(QPBLog, SIGNAL(clicked()),
            this, SLOT(SlotLogEnabled()));
    connect(QCBEnableDirectControl, SIGNAL(toggled(bool)),
            this, SLOT(SlotEnableDirectControl(bool)));

    // set initial values
    QCBEnableDirectControl->setChecked(DirectControl);
    SlotEnableDirectControl(DirectControl);
}
