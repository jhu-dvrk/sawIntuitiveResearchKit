// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2020-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2020-01-13

#include <cisst_ros_crtk/mtsCISSTToROS.h>
#include <cisst_ros_crtk/mtsROSToCISST.h>

#include <dvrk_arm_from_ros.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(dvrk_arm_from_ros,
                                      mts_ros_crtk_bridge_required,
                                      mtsTaskPeriodicConstructorArg);

dvrk_arm_from_ros::dvrk_arm_from_ros(const std::string & componentName,
                                     cisst_ral::node_ptr_t _node_handle,
                                     const double periodInSeconds)
    : mts_ros_crtk_bridge_required(componentName, _node_handle, periodInSeconds)
{
    Init();
}

dvrk_arm_from_ros::dvrk_arm_from_ros(const mtsTaskPeriodicConstructorArg & arg)
    : mts_ros_crtk_bridge_required(arg)
{
    Init();
}

void dvrk_arm_from_ros::Init(void)
{
    const auto ros_namespace = this->GetName();
    const auto interface_provided = this->GetName();

    typedef std::vector<std::string> Commands;
    populate_interface_provided(interface_provided,
                                ros_namespace,
                                // void commands
                                Commands({"hold", "free"}),
                                // write commands
                                Commands({"state_command", "servo_cp", "servo_jp", "body/servo_cf", "use_gravity_compensation"}),
                                // read commands
                                Commands({"operating_state", "period_statistics",
                                          "setpoint_js", "measured_js", "setpoint_cp", "measured_cp", "measured_cv"}),
                                // write events
                                Commands({"operating_state", "error", "warning", "status"}));
}

// Configure is a virtual method, we can redefine it and have our own
// configuration
void dvrk_arm_from_ros::Configure(const std::string & CMN_UNUSED(filename))
{

}
