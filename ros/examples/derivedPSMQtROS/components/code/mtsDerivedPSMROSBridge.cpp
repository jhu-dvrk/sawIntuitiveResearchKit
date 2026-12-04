// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2021-2024 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2021-12-03

#include <mtsDerivedPSMROSBridge.h>
#include <cisst_ros_bridge/mtsROSBridge.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsDerivedPSMROSBridge,
                                      mts_ros_crtk_bridge_provided,
                                      mtsTaskPeriodicConstructorArg);

mtsDerivedPSMROSBridge::mtsDerivedPSMROSBridge(const std::string & _component_name,
                                               cisst_ral::node_ptr_t _node_handle,
                                               const double _period_in_seconds):
    mts_ros_crtk_bridge_provided(_component_name, _node_handle, _period_in_seconds)
{
}

mtsDerivedPSMROSBridge::mtsDerivedPSMROSBridge(const mtsTaskPeriodicConstructorArg & arg):
    mts_ros_crtk_bridge_provided(arg)
{
}

void mtsDerivedPSMROSBridge::Configure(const std::string & arm_name)
{
    std::cerr << "--------------------------- >>> " << arm_name << std::endl;
    // namespace is based on name
    std::string _ros_namespace = arm_name;
    cisst_ral::clean_namespace(_ros_namespace);
    _ros_namespace.append("/new_interface/");

    // publishers/subscribers to new interface
    events_bridge().AddPublisherFromEventWrite<bool, CISST_RAL_MSG(std_msgs, Bool)>
        ("NewInterface", "activated",
         _ros_namespace + "activated");
    events_bridge().AddPublisherFromEventWrite<double, CISST_RAL_MSG(std_msgs, Float64)>
        ("NewInterface", "gain",
         _ros_namespace + "gain");
    subscribers_bridge().AddSubscriberToCommandWrite<bool, CISST_RAL_MSG(std_msgs, Bool)>
        ("NewInterface", "activate",
         _ros_namespace + "activate");
    subscribers_bridge().AddSubscriberToCommandWrite<double, CISST_RAL_MSG(std_msgs, Float64)>
        ("NewInterface", "set_gain",
         _ros_namespace + "set_gain");

    mtsManagerLocal * _manager = mtsComponentManager::GetInstance();
    _manager->AddComponent(this);
    _manager->Connect(arm_name, "NewInterface",
                      events_bridge().GetName(), "NewInterface");
    _manager->Connect(arm_name, "NewInterface",
                      subscribers_bridge().GetName(), "NewInterface");

}
