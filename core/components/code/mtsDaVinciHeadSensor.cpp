// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2017-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2017-12-18

#include <sawIntuitiveResearchKit/mtsDaVinciHeadSensor.h>

#include <cisstMultiTask/mtsInterfaceRequired.h>
#include <cisstMultiTask/mtsInterfaceProvided.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsDaVinciHeadSensor, mtsTaskFromSignal, mtsTaskConstructorArg)

mtsDaVinciHeadSensor::mtsDaVinciHeadSensor(const std::string & componentName):
    mtsTaskFromSignal(componentName)
{
    Init();
}

mtsDaVinciHeadSensor::mtsDaVinciHeadSensor(const mtsTaskConstructorArg & arg):
    mtsTaskFromSignal(arg)
{
    Init();
}

void mtsDaVinciHeadSensor::Init(void)
{
    // default values
    mSensors.SetAll(0);
    mOperatorPresent = false;

    // Robot IO
    mtsInterfaceRequired * interfaceRequired = AddInterfaceRequired("head_sensor_turn_off");
    if (interfaceRequired) {
        interfaceRequired->AddFunction("SetValue", RobotIO.TurnOff);
    }
    interfaceRequired = AddInterfaceRequired("dv_head_sensor_1");
    if (interfaceRequired) {
        interfaceRequired->AddEventHandlerWrite(&mtsDaVinciHeadSensor::HeadSensor1EventHandler,
                                                this, "Button");
    }
    interfaceRequired = AddInterfaceRequired("dv_head_sensor_2");
    if (interfaceRequired) {
        interfaceRequired->AddEventHandlerWrite(&mtsDaVinciHeadSensor::HeadSensor2EventHandler,
                                                this, "Button");
    }
    interfaceRequired = AddInterfaceRequired("dv_head_sensor_3");
    if (interfaceRequired) {
        interfaceRequired->AddEventHandlerWrite(&mtsDaVinciHeadSensor::HeadSensor3EventHandler,
                                                this, "Button");
    }
    interfaceRequired = AddInterfaceRequired("dv_head_sensor_4");
    if (interfaceRequired) {
        interfaceRequired->AddEventHandlerWrite(&mtsDaVinciHeadSensor::HeadSensor4EventHandler,
                                                this, "Button");
    }

    mInterface = AddInterfaceProvided("operator_present");
    if (mInterface) {
        mInterface->AddEventWrite(MessageEvents.OperatorPresent,
                                  "Button", prmEventButton());
    }
}


void mtsDaVinciHeadSensor::Configure(const std::string & CMN_UNUSED(filename))
{
}


void mtsDaVinciHeadSensor::Startup(void)
{
    RobotIO.TurnOff(false);
}


void mtsDaVinciHeadSensor::Run(void)
{
    ProcessQueuedEvents();
    ProcessQueuedCommands();
}


void mtsDaVinciHeadSensor::Cleanup(void)
{
    RobotIO.TurnOff(true);
}


void mtsDaVinciHeadSensor::HeadSensorEventHandler(const size_t sensorNumber,
                                                  const prmEventButton & event)
{
    if (event.Type() == prmEventButton::PRESSED) {
        mSensors.at(sensorNumber) = 1;
    } else {
        mSensors.at(sensorNumber) = 0;
    }
    // for now use a simple test, at least two sensors triggered
    const bool operatorPresent = (mSensors.SumOfElements() >= 3);

    // nothing has changed, don't do anything
    if (mOperatorPresent == operatorPresent) {
        return;
    }

    // changed
    prmEventButton payload;
    payload.SetValid(true);
    payload.SetTimestamp(StateTable.GetTic());
    if (operatorPresent) {
        payload.SetType(prmEventButton::PRESSED);
        MessageEvents.OperatorPresent(payload);
    } else {
        payload.SetType(prmEventButton::RELEASED);
        MessageEvents.OperatorPresent(payload);
    }

    mOperatorPresent = operatorPresent;
}
