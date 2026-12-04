// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2020-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2020-01-13

#ifndef _dvrk_arm_from_ros_h
#define _dvrk_arm_from_ros_h

#include <cisst_ros_crtk/mts_ros_crtk_bridge_required.h>

class dvrk_arm_from_ros: public mts_ros_crtk_bridge_required
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    typedef mtsROSBridge BaseType;

    dvrk_arm_from_ros(const std::string & componentName,
                      cisst_ral::node_ptr_t _node_handle,
                      const double periodInSeconds);
    dvrk_arm_from_ros(const mtsTaskPeriodicConstructorArg & arg);
    ~dvrk_arm_from_ros(){}

    virtual void Init(void);
    void Configure(const std::string & CMN_UNUSED(filename)) override;

protected:
};

CMN_DECLARE_SERVICES_INSTANTIATION(dvrk_arm_from_ros);

#endif // _dvrk_arm_from_ros_h
