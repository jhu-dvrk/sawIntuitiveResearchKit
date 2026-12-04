// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2020-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2020-01-13

#ifndef _dvrk_mtm_from_ros_h
#define _dvrk_mtm_from_ros_h

#include <dvrk_arm_from_ros.h>

class dvrk_mtm_from_ros: public dvrk_arm_from_ros
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    typedef mtsROSBridge BaseType;

    dvrk_mtm_from_ros(const std::string & componentName,
                      cisst_ral::node_ptr_t _node_handle,
                      const double periodInSeconds);
    dvrk_mtm_from_ros(const mtsTaskPeriodicConstructorArg & arg);
    ~dvrk_mtm_from_ros() {}

    void InitMTM(void);

protected:
};

CMN_DECLARE_SERVICES_INSTANTIATION(dvrk_mtm_from_ros);

#endif // _dvrk_mtm_from_ros_h
