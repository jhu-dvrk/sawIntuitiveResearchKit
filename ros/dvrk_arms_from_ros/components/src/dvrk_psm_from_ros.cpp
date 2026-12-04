// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2020-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2020-01-13

#include <cisst_ros_crtk/mtsCISSTToROS.h>
#include <cisst_ros_crtk/mtsROSToCISST.h>

#include <dvrk_psm_from_ros.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(dvrk_psm_from_ros,
                                      dvrk_arm_from_ros,
                                      mtsTaskPeriodicConstructorArg);

dvrk_psm_from_ros::dvrk_psm_from_ros(const std::string & componentName,
                                     cisst_ral::node_ptr_t _node_handle,
                                     const double periodInSeconds)
    : dvrk_arm_from_ros(componentName, _node_handle, periodInSeconds)
{
    InitPSM();
}

dvrk_psm_from_ros::dvrk_psm_from_ros(const mtsTaskPeriodicConstructorArg & arg)
    : dvrk_arm_from_ros(arg)
{
    InitPSM();
}

void dvrk_psm_from_ros::InitPSM(void)
{

    const auto ros_namespace = this->GetName();
    const auto interface_provided = this->GetName();

    typedef std::vector<std::string> Commands;
    populate_interface_provided(interface_provided,
                                ros_namespace,
                                // void commands
                                Commands(),
                                // write commands
                                Commands({"jaw/servo_jp"}),
                                // read commands
                                Commands({"jaw/setpoint_js", "jaw/measured_js"}),
                                // write events
                                Commands());
}
