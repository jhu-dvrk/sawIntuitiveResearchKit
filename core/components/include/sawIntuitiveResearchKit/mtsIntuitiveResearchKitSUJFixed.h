// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2023-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2023-06-16

#ifndef _mtsIntuitiveResearchKitSUJFixed_h
#define _mtsIntuitiveResearchKitSUJFixed_h

#include <cisstMultiTask/mtsTaskPeriodic.h>
#include <cisstParameterTypes/prmPositionCartesianGet.h>
#include <cisstParameterTypes/prmOperatingState.h>
#include <sawIntuitiveResearchKit/mtsStateMachine.h>
#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitControlTypes.h>

#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

// notes for all SUJ classes
// - snake case: GetRobotData, SetDesiredState
// - mtsStdString -> std::string
// - do we need interface_provided mtsFunction for current_state, desired_state?
// - do we need dispatch_state? or just use operating_state
// - what are the events EventPositionCartesian{,Local} for?
// - renamed main interface Arm -> Cart

// forward declarations
class mtsIntuitiveResearchKitSUJFixedArmData;

class CISST_EXPORT mtsIntuitiveResearchKitSUJFixed: public mtsTaskPeriodic
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

 public:

    mtsIntuitiveResearchKitSUJFixed(const std::string & componentName, const double periodInSeconds);
    mtsIntuitiveResearchKitSUJFixed(const mtsTaskPeriodicConstructorArg & arg);
    ~mtsIntuitiveResearchKitSUJFixed();

    void Configure(const std::string & filename) override;
    void Startup(void) override;
    void Run(void) override;
    void Cleanup(void) override;

    void set_simulated(void);

 protected:

    void init(void);

    /*! Get data from the PID level based on current state.  Does nothing. */
    void get_robot_data(void);

    /*! Update the forward kinematics for all arms.  In this case,
      just preprend inverse of IK for reference arm (ECM). */
    void update_forward_kinematics(void);

    void update_operating_state_and_busy(const prmOperatingState::StateType & state,
                                         const bool isBusy);
    void state_changed(void);
    void run_all_states(void); // this should happen for all states
    virtual void enter_DISABLED(void);
    virtual void enter_ENABLED(void);

    /*! Verify that the state transition is possible, initialize
      global variables for the desired state and finally set the
      state. */
    void set_desired_state(const std::string & state);

    /*! crtk operating state command.  Currently supports "enable" and
      "disable". */
    virtual void state_command(const std::string & command);

    /*! internal method used by state_command. */
    void set_homed(const bool homed);

    /*! Change the reference arm, ECM by default */
    void set_reference_arm(const std::string & arm_name);

    // state machine
    mtsStateMachine m_state_machine;
    prmOperatingState m_operating_state;

    /*! cisst interface to control state */
    struct {
        mtsFunctionWrite operating_state;
    } state_events;
    mtsInterfaceProvided * m_interface;

    std::array<std::unique_ptr<mtsIntuitiveResearchKitSUJFixedArmData>, 4> m_sarms;
    size_t m_reference_arm_index; // arm used to provide base frame to all other SUJ arms, traditionally the ECM

    void error_event_handler(const mtsMessage & message);
    void dispatch_error(const std::string & message);
    void dispatch_warning(const std::string & message);
    void dispatch_status(const std::string & message);
    void dispatch_operating_state(void);
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsIntuitiveResearchKitSUJFixed);

#endif // _mtsIntuitiveResearchKitSUJFixed_h
