// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2024-01-25

#ifndef _mtsHIDHeadSensor_h
#define _mtsHIDHeadSensor_h

#include <cisstMultiTask/mtsTaskContinuous.h>
#include <cisstParameterTypes/prmEventButton.h>
#include <sawIntuitiveResearchKit/mtsHIDHeadSensorConfiguration.h>
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

// forward declarations for hidapi
class mtsHIDHeadSensorData;

class CISST_EXPORT mtsHIDHeadSensor: public mtsTaskContinuous
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsHIDHeadSensor(const std::string & componentName);
    mtsHIDHeadSensor(const mtsTaskContinuousConstructorArg & arg);
    inline ~mtsHIDHeadSensor() {}

    void Configure(const std::string & filename) override;
    void Startup(void) override;
    void Run(void) override;
    void Cleanup(void) override;

protected:

    void Init(void);
    void EnumerateDevices(void) const;
    
    // Functions for events
    struct {
        mtsFunctionWrite operator_present;
    } m_events;
    mtsInterfaceProvided * m_interface;
    bool m_operating_present = false;
    mtsHIDHeadSensorData * m_data;
    mtsHIDHeadSensorConfiguration m_configuration;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsHIDHeadSensor);

#endif // _mtsHIDHeadSensor_h
