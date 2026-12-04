// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2017-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2017-12-18

#ifndef _mtsDaVinciHeadSensor_h
#define _mtsDaVinciHeadSensor_h

#include <cisstVector/vctFixedSizeVectorTypes.h>
#include <cisstMultiTask/mtsTaskFromSignal.h>
#include <cisstParameterTypes/prmEventButton.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

class CISST_EXPORT mtsDaVinciHeadSensor: public mtsTaskFromSignal
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsDaVinciHeadSensor(const std::string & componentName);
    mtsDaVinciHeadSensor(const mtsTaskConstructorArg & arg);
    inline ~mtsDaVinciHeadSensor() {}

    void Configure(const std::string & filename) override;
    void Startup(void) override;
    void Run(void) override;
    void Cleanup(void) override;

protected:

    void Init(void);

    // Required interface
    struct {
        mtsFunctionWrite TurnOff;
    } RobotIO;

    // Functions for events
    struct {
        mtsFunctionWrite OperatorPresent;
    } MessageEvents;
    mtsInterfaceProvided * mInterface;

    // callbacks for each event
    inline void HeadSensor1EventHandler(const prmEventButton & event) {
        HeadSensorEventHandler(0, event);
    }
    inline void HeadSensor2EventHandler(const prmEventButton & event) {
        HeadSensorEventHandler(1, event);
    }
    inline void HeadSensor3EventHandler(const prmEventButton & event) {
        HeadSensorEventHandler(2, event);
    }
    inline void HeadSensor4EventHandler(const prmEventButton & event) {
        HeadSensorEventHandler(3, event);
    }

    void HeadSensorEventHandler(const size_t sensorNumber,
                                const prmEventButton & event);

    vctFixedSizeVector<size_t, 4> mSensors;
    bool mOperatorPresent;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsDaVinciHeadSensor);

#endif // _mtsDaVinciHeadSensor_h
