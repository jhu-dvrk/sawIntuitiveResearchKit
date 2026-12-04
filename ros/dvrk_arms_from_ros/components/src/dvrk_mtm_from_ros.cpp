// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2020-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2020-01-13

#include <cisst_ros_crtk/mtsCISSTToROS.h>
#include <cisst_ros_crtk/mtsROSToCISST.h>

#include <Eigen/Geometry>

#include <dvrk_mtm_from_ros.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(dvrk_mtm_from_ros,
                                      dvrk_arm_from_ros,
                                      mtsTaskPeriodicConstructorArg);

dvrk_mtm_from_ros::dvrk_mtm_from_ros(const std::string & componentName,
                                     cisst_ral::node_ptr_t _node_handle,
                                     const double periodInSeconds)
    : dvrk_arm_from_ros(componentName, _node_handle, periodInSeconds)
{
    InitMTM();
}

dvrk_mtm_from_ros::dvrk_mtm_from_ros(const mtsTaskPeriodicConstructorArg & arg)
    : dvrk_arm_from_ros(arg)
{
    InitMTM();
}

void dvrk_mtm_from_ros::InitMTM(void)
{
    const auto ros_namespace = this->GetName();
    const auto interface_provided = this->GetName();

    typedef std::vector<std::string> Commands;
    populate_interface_provided(interface_provided,
                                ros_namespace,
                                // void commands
                                Commands({"unlock_orientation"}),
                                // write commands
                                Commands(),
                                // read commands
                                Commands({"gripper/measured_js"}),
                                // write events
                                Commands());
    // non CRTK commands
    this->AddPublisherFromCommandWrite<Eigen::Quaterniond, CISST_RAL_MSG(geometry_msgs, Quaternion)>
        (interface_provided, "lock_orientation",
         ros_namespace + "/lock_orientation");
}
