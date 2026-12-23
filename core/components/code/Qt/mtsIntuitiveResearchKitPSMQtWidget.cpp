// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019-2021 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-08-07

// Qt include
#include <QMessageBox>
#include <QComboBox>
#include <QLineEdit>

// cisst
#include <cisstCommon/cmnConstants.h>
#include <cisstMultiTask/mtsInterfaceRequired.h>
#include <EigenQt/Plot2DWidget.h>

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitPSMQtWidget.h>
#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitToolTypes.h>


CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsIntuitiveResearchKitPSMQtWidget, mtsComponent, std::string);

mtsIntuitiveResearchKitPSMQtWidget::mtsIntuitiveResearchKitPSMQtWidget(const std::string & componentName, double periodInSeconds):
    mtsIntuitiveResearchKitArmQtWidget(componentName, periodInSeconds)
{
    CMN_ASSERT(InterfaceRequired);
    InterfaceRequired->AddFunction("jaw/measured_js", Jaw.measured_js);
    InterfaceRequired->AddFunction("jaw/configuration_js", Jaw.configuration_js);
    InterfaceRequired->AddFunction("jaw/move_jp", Jaw.move_jp);
    InterfaceRequired->AddFunction("tool_list_size", tool_list_size);
    InterfaceRequired->AddFunction("tool_name", tool_name);
    InterfaceRequired->AddFunction("tool_full_description", tool_full_description);
    InterfaceRequired->AddEventHandlerWrite(&mtsIntuitiveResearchKitPSMQtWidget::ToolTypeEventHandler,
                                            this, "tool_type");
    InterfaceRequired->AddEventHandlerVoid(&mtsIntuitiveResearchKitPSMQtWidget::ToolTypeRequestEventHandler,
                                           this, "tool_type_request");
    InterfaceRequired->AddFunction("set_tool_type", set_tool_type);
}

void mtsIntuitiveResearchKitPSMQtWidget::setupUiDerived(void)
{
    // jaw effort plot
    const QColor baseColor = palette().color(QPalette::Base);
    const QColor textColor = palette().color(QPalette::Text);

    QVP2DJaw = new EigenQt::Plot2DWidget();
    // One minute of history at 100 Hz, showing the latest ten seconds.
    QVP2DJaw->setHistoryDuration(60.0, 100.0);
    QVP2DJaw->setLiveWindowDuration(10.0);
    QVP2DJaw->setBackgroundColor(Eigen::Vector3d(baseColor.redF(), baseColor.greenF(), baseColor.blueF()));
    QVP2DJaw->resize(QVP2DJaw->sizeHint());
    QVP2DJaw->setSizePolicy(QSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding));
    QVP2DJaw->setContinuousExpandYResetSlot();
    EffortLayout->addWidget(QVP2DJaw);

    m_scale_jaw = QVP2DJaw->addScale("jaw/measured_jf");
    m_signal_jaw = m_scale_jaw->addSignal("jaw/measured_jf");
    m_signal_jaw->setColor(Eigen::Vector3d(textColor.redF(), textColor.greenF(), textColor.blueF()));
    m_signal_jaw_zero = m_scale_jaw->addSignal("zero");
    m_signal_jaw_zero->setColor(Eigen::Vector3d(0.5, 0.5, 0.5));
    // to display range in plot area
    QVP2DJaw->setDisplayYRangeScale(m_scale_jaw);
    QVP2DJaw->setToolTip("Jaw torque");

    QFont font;
    font.setBold(true);

    QFrame * jawFrame = new QFrame();
    jawFrame->setFrameStyle(QFrame::StyledPanel | QFrame::Sunken);
    MainLayout->addWidget(jawFrame);

    QHBoxLayout * jawLayout = new QHBoxLayout;
    jawLayout->setContentsMargins(1, 1, 1, 1);
    jawFrame->setLayout(jawLayout);

    QLabel * jawTitle = new QLabel("Jaw");
    jawTitle->setFont(font);
    jawLayout->addWidget(jawTitle);
    QLEJawPosition = new QLineEdit();
    jawLayout->addWidget(QLEJawPosition);
    QLEJawVelocity = new QLineEdit();
    jawLayout->addWidget(QLEJawVelocity);
    QLEJawEffort = new QLineEdit();
    jawLayout->addWidget(QLEJawEffort);

    jawLayout->addStretch();

    QPJSJaw = new prmPositionJointSetQtWidget();
    QPJSJaw->setupUi();
    QPJSJaw->measured_js = &(Jaw.measured_js);
    QPJSJaw->configuration_js = &(Jaw.configuration_js);
    QPJSJaw->move_jp = &(Jaw.move_jp);
    QPJSJaw->SetPrismaticRevoluteFactors(1.0 / cmn_mm, cmn180_PI);
    jawLayout->addWidget(QPJSJaw);
    QPJSJaw->hide();

    QFrame * toolFrame = new QFrame();
    toolFrame->setFrameStyle(QFrame::StyledPanel | QFrame::Sunken);
    MainLayout->addWidget(toolFrame);

    QHBoxLayout * toolLayout = new QHBoxLayout;
    toolLayout->setContentsMargins(1, 1, 1, 1);
    toolFrame->setLayout(toolLayout);

    // status
    QLabel * titleTool = new QLabel("Tool");
    titleTool->setFont(font);
    toolLayout->addWidget(titleTool);
    QLEToolType = new QLineEdit("");
    QLEToolType->setReadOnly(true);
    toolLayout->addWidget(QLEToolType);

    // set tool type
    QCBToolOptions = new QComboBox();
    QCBToolOptions->setEnabled(false);
    QCBToolOptions->addItem("Select tool type");
    toolLayout->addWidget(QCBToolOptions);

    toolLayout->addStretch();

    // setup Qt Connection
    connect(this, SIGNAL(SignalToolType(QString)),
            this, SLOT(SlotToolTypeEventHandler(QString)));
    connect(this, SIGNAL(SignalToolTypeRequest(void)),
            this, SLOT(SlotToolTypeRequestEventHandler(void)));
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    connect(QCBToolOptions, &QComboBox::textActivated,
            this, &mtsIntuitiveResearchKitPSMQtWidget::SlotToolTypeSelected);
#else
    connect(QCBToolOptions, SIGNAL(activated(QString)),
            this, SLOT(SlotToolTypeSelected(QString)));
#endif
}

void mtsIntuitiveResearchKitPSMQtWidget::timerEventDerived(void)
{
    // refresh list of tools if empty and connected
    if ((QCBToolOptions->count() == 1) && tool_list_size.IsValid()) {
        size_t nb_tools;
        tool_list_size(nb_tools);
        for (size_t index = 0;
             index < nb_tools;
             ++index) {
            std::string description;
            tool_full_description(index, description);
            QCBToolOptions->addItem(description.c_str());
        }
    }

    // get jaw data
    Jaw.measured_js(m_jaw_measured_js);

    QString text;
    if (m_jaw_measured_js.Position().size() > 0) {
        text.setNum(m_jaw_measured_js.Position()[0] * cmn180_PI, 'f', 3);
        QLEJawPosition->setText(text);
    } else {
        QLEJawPosition->setText("");
    }
    if (m_jaw_measured_js.Velocity().size() > 0) {
        text.setNum(m_jaw_measured_js.Velocity()[0] * cmn180_PI, 'f', 3);
        QLEJawVelocity->setText(text);
    } else {
        QLEJawVelocity->setText("");
    }
    if (m_jaw_measured_js.Effort().size() > 0) {
        QVP2DJaw->update();
        text.setNum(m_jaw_measured_js.Effort()[0], 'f', 3);
        QLEJawEffort->setText(text);
    } else {
        QLEJawEffort->setText("");
    }
}

void mtsIntuitiveResearchKitPSMQtWidget::timerPlotDerived(void)
{
    Jaw.measured_js(m_jaw_measured_js);
    if (m_jaw_measured_js.Effort().size() > 0) {
        m_signal_jaw->appendPoint(Eigen::Vector2d(m_jaw_measured_js.Timestamp(),
                                                  -(cmn180_PI) * m_jaw_measured_js.Effort()[0]));
        m_signal_jaw_zero->appendPoint(Eigen::Vector2d(m_jaw_measured_js.Timestamp(), 0.0));
    }
}

void mtsIntuitiveResearchKitPSMQtWidget::SetDirectControl(const bool direct)
{
    mtsIntuitiveResearchKitArmQtWidget::SetDirectControl(direct);
    if (direct) {
        QPJSJaw->show();
        QPJSJaw->setEnabled(direct);
        QPJSJaw->Read();

    } else {
        QPJSJaw->hide();
    }
}

void mtsIntuitiveResearchKitPSMQtWidget::SlotToolTypeEventHandler(QString toolType)
{
    QPalette palette;
    palette.setColor(QPalette::Base, this->palette().color(QPalette::Base));
    QLEToolType->setPalette(palette);
    QLEToolType->setText(toolType);
}

void mtsIntuitiveResearchKitPSMQtWidget::SlotToolTypeRequestEventHandler(void)
{
    QPalette palette;
    palette.setColor(QPalette::Base, QColor(255, 100, 100));
    QLEToolType->setPalette(palette);
    QLEToolType->setText("Please select a tool type");
    QCBToolOptions->setEnabled(true);
}

void mtsIntuitiveResearchKitPSMQtWidget::SlotToolTypeSelected(QString toolDescription)
{
    // first line is just a label
    if (QCBToolOptions->currentIndex() == 0) {
        return;
    }
    // otherwise, find as much info as possible
    std::string toolName;
    tool_name(static_cast<size_t>(QCBToolOptions->currentIndex() - 1), toolName);
    std::string message = "Please confirm that the tool inserted matches:\n"
        + toolName + "\n"
        + toolDescription.toStdString();
    int answer = QMessageBox::warning(this, "mtsIntuitiveResearchKitPSMQtWidget",
                                      message.c_str(),
                                      QMessageBox::No | QMessageBox::Yes);
    if (answer == QMessageBox::Yes) {
        set_tool_type(toolName);
    }
}

void mtsIntuitiveResearchKitPSMQtWidget::ToolTypeEventHandler(const std::string & toolType)
{
    emit SignalToolType(QString(toolType.c_str()));
}

void mtsIntuitiveResearchKitPSMQtWidget::ToolTypeRequestEventHandler(void)
{
    emit SignalToolTypeRequest();
}
