// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2016-2023 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2016-02-05

#ifndef _mtsStateMachine_h
#define _mtsStateMachine_h

#include <functional>
#include <map>
#include <string>
#include <vector>
#include <cisstCommon/cmnThrow.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

/*
  \todo
    map<currentState, list<allowedDesired>>, maybe special syntax for all states allowed?
  - Add ErrorCallback(std::string)

  General architecture:
  - add GetAllStates method so users can add their own
 */


class CISST_EXPORT mtsStateMachine
{
public:
    typedef std::string StateType;

    inline mtsStateMachine(const std::string & name, const StateType initialState):
        mName(name),
        mFirstRun(true),
        mDesiredStateIsNotCurrent(false),
        mCurrentState(initialState),
        mDesiredState(initialState),
        mPreviousState(initialState),
        mPreviousDesiredState(initialState)
    {
        AddState(initialState);
    }

    /*! Add a state. */
    void AddState(const StateType state);

    void AddStates(const std::vector<StateType> & states);

    bool StateExists(const StateType state) const;

    /*! Add an allowed desired state.  One can only use
      SetDesiredState with allowed states. */
    void AddAllowedDesiredState(const StateType allowedState);

    typedef std::function<void(void)> CallbackType;

    /*! Set the Run callback for a given state. */
    //@{
    inline void SetRunCallback(const StateType state, const CallbackType & callback) {
        if (!StateExists(state)) {
            cmnThrow("mtsStateMachine::SetRunCallback: "
                     + mName + ", state [" + state + "] doesn't exist.  Use AddState first.");
        }
        mRunCallbacks[state] = callback;
    }
    template <class __classType>
    inline void SetRunCallback(const StateType state,
                               void (__classType::*method)(void),
                               __classType * classInstantiation) {
        this->SetRunCallback(state, [method, classInstantiation](void) { (classInstantiation->*method)(); });
    }
    //@}

    /*! Set the Run callback called for all states, this method is
      called before the state specific Run callback. */
    //@{
    inline void SetRunCallback(const CallbackType & callback) {
        mRunCallback = callback;
    }
    template <class __classType>
    inline void SetRunCallback(void (__classType::*method)(void),
                               __classType * classInstantiation) {
        this->SetRunCallback([method, classInstantiation](void) { (classInstantiation->*method)(); });
    }
    //@}

    /*! Set the Enter callback for a given state.  This method is
      called only once, before the Run callback. */
    //@{
    inline void SetEnterCallback(const StateType state, const CallbackType & callback) {
        if (!StateExists(state)) {
            cmnThrow("mtsStateMachine::SetEnterCallback: "
                     + mName + ", state [" + state + "] doesn't exist.  Use AddState first.");
        }
        mEnterCallbacks[state] = callback;
    }
    template <class __classType>
    inline void SetEnterCallback(const StateType state,
                                 void (__classType::*method)(void),
                                 __classType * classInstantiation) {
        this->SetEnterCallback(state, [method, classInstantiation](void) { (classInstantiation->*method)(); });
    }
    //@}

    /*! Set the Leave callback for a given state.  Called once when
      leaving the current state. */
    //@{
    inline void SetLeaveCallback(const StateType state, const CallbackType & callback) {
        if (!StateExists(state)) {
            cmnThrow("mtsStateMachine::SetLeaveCallback: "
                     + mName + ", state [" + state + "] doesn't exist.  Use AddState first.");
        }
        mLeaveCallbacks[state] = callback;
    }
    template <class __classType>
    inline void SetLeaveCallback(const StateType state,
                                 void (__classType::*method)(void),
                                 __classType * classInstantiation) {
        this->SetLeaveCallback(state, [method, classInstantiation](void) { (classInstantiation->*method)(); });
    }
    //@}

    /*! Set the Transition callback for a given state.  This callback
      is called after the Run callback for the current state. */
    //@{
    inline void SetTransitionCallback(const StateType state, const CallbackType & callback) {
        if (!StateExists(state)) {
            cmnThrow("mtsStateMachine::SetTransitionCallback: "
                     + mName + ", state [" + state + "] doesn't exist.  Use AddState first.");
        }
        mTransitionCallbacks[state] = callback;
    }
    template <class __classType>
    inline void SetTransitionCallback(const StateType state,
                                      void (__classType::*method)(void),
                                      __classType * classInstantiation) {
        this->SetTransitionCallback(state, [method, classInstantiation](void) { (classInstantiation->*method)(); });
    }
    //@}

    /*! Set the state changed callback. */
    //@{
    inline void SetStateChangedCallback(const CallbackType & callback) {
        mStateChangeCallback = callback;
    }
    template <class __classType>
    inline void SetStateChangedCallback(void (__classType::*method)(void),
                                        __classType * classInstantiation) {
        this->SetStateChangedCallback([method, classInstantiation](void) { (classInstantiation->*method)(); });
    }
    //@}

    void Run(void);

    inline const StateType & CurrentState(void) const {
        return mCurrentState;
    }

    inline const StateType & DesiredState(void) const {
        return mDesiredState;
    }

    inline const StateType & PreviousState(void) const {
        return mPreviousState;
    }

    inline const StateType & PreviousDesiredState(void) const {
        return mPreviousDesiredState;
    }

    /*! Set the desired state.  This will check if the state is a
      possible desired state. */
    void SetDesiredState(const StateType & desiredState);

    /*! Set the current state.  This will check if the state is a
      valid state.  Leave and enter callbacks will also be called.
      Finally all callback pointers for the current state (run and
      transition) will be updated to avoid a callback lookup by state
      name in the Run method. */
    void SetCurrentState(const StateType & newState);

    /*! Check if the desired and current states are different.  This
        allows to avoid a string compare to determine if a transition
        is desired. */
    inline bool DesiredStateIsNotCurrent(void) const {
        return mDesiredStateIsNotCurrent;
    }

protected:

    void UpdateCurrentCallbacks(void);

    std::string mName;
    bool mFirstRun;
    bool mDesiredStateIsNotCurrent;

    typedef std::map<StateType, CallbackType> CallbackMap;

    CallbackMap mEnterCallbacks,
                mRunCallbacks,
                mLeaveCallbacks,
                mTransitionCallbacks;

    CallbackType mRunCallback,
                 mCurrentRunCallback,
                 mCurrentTransitionCallback,
                 mStateChangeCallback;

    StateType mCurrentState,
        mDesiredState,
        mPreviousState,
        mPreviousDesiredState;
    
    // if true, can be used set desired state
    typedef std::map<StateType, bool> StateMap;
    StateMap mStates;

private:
    // default constructor disabled
    mtsStateMachine(void);
};

#endif // _mtsStateMachine_h
