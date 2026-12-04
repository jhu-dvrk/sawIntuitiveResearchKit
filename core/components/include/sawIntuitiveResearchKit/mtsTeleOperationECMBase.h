// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2016-2026 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2016-01-21

#ifndef _mtsTeleOperationECMBase_h
#define _mtsTeleOperationECMBase_h

#include <cisstMultiTask/mtsTaskPeriodic.h>
#include <cisstParameterTypes/prmEventButton.h>
#include <cisstParameterTypes/prmPositionCartesianGet.h>
#include <sawIntuitiveResearchKit/mtsStateMachine.h>
#include <sawIntuitiveResearchKit/teleop_ECM_configuration.h>

// always include last
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>
#include <chrono>

class CISST_EXPORT mtsTeleOperationECMBase: public mtsTaskPeriodic
{
    CMN_DECLARE_SERVICES(CMN_NO_DYNAMIC_CREATION, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsTeleOperationECMBase(const std::string & componentName, const double periodInSeconds);
    mtsTeleOperationECMBase(const mtsTaskPeriodicConstructorArg & arg);
    ~mtsTeleOperationECMBase() override;

    void Configure(const std::string & filename = "") override;
    virtual void Configure(const Json::Value & jsonConfig);
    void Startup(void) override;
    void Run(void) override;
    void Cleanup(void) override;

    virtual void set_scale(const double & scale);

    // Event Handlers
    void arm_error_event_handler(const mtsMessage & message);
    void clutch_event_handler(const prmEventButton & button);

protected:
    virtual void Init(void);
    virtual void Clutch(const bool & clutch);

    dvrk::teleop_ECM_configuration m_config;

    // Functions for events
    struct {
        mtsFunctionWrite desired_state;
        mtsFunctionWrite current_state;
        mtsFunctionWrite following;
    } MessageEvents;
    mtsInterfaceProvided * mInterface = nullptr;

    struct {
        mtsFunctionWrite scale;
    } ConfigurationEvents;

    void SetDesiredState(const std::string & state);
    void state_command(const std::string & command);

    void StateChanged(void);
    virtual void RunAllStates(void);
    virtual void TransitionDisabled(void);
    virtual void EnterSettingArmsState(void);
    virtual void TransitionSettingArmsState(void) {};
    virtual void EnterCheckingData(void);
    virtual void TransitionCheckingData(void) {};
    virtual void EnterEnabled(void) {};
    virtual void RunEnabled(void) {};
    virtual void TransitionEnabled(void);

    struct {
        mtsFunctionRead  measured_cp;
        mtsFunctionRead  operating_state;
        mtsFunctionWrite state_command;

        prmPositionCartesianGet m_measured_cp;
    } mECM;

    mtsStateTable * mConfigurationStateTable = nullptr;

    bool m_clutched = false;
    bool m_data_check_warning_sent = false;

    mtsStateMachine mTeleopState;
    std::chrono::steady_clock::time_point mInStateStartTime = std::chrono::steady_clock::time_point::min();

    bool m_following = false;
    void set_following(const bool following);
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsTeleOperationECMBase);

#endif // _mtsTeleOperationECMBase_h
