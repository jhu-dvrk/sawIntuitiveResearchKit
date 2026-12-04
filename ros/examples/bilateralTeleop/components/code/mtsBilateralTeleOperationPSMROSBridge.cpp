// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

#include "mtsBilateralTeleOperationPSMROSBridge.h"

#include <cisst_ros_bridge/mtsROSBridge.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsBilateralTeleOperationPSMROSBridge,
                                      mts_ros_crtk_bridge_provided,
                                      mtsTaskPeriodicConstructorArg);

mtsBilateralTeleOperationPSMROSBridge::mtsBilateralTeleOperationPSMROSBridge(
                                               const std::string & component_name,
                                               cisst_ral::node_ptr_t node_handle,
                                               const double period_in_seconds):
    mts_ros_crtk_bridge_provided(component_name, node_handle, period_in_seconds) {}

mtsBilateralTeleOperationPSMROSBridge::mtsBilateralTeleOperationPSMROSBridge(const mtsTaskPeriodicConstructorArg & arg):
    mts_ros_crtk_bridge_provided(arg) {}

void mtsBilateralTeleOperationPSMROSBridge::Configure(const std::string & teleop_name)
{
    std::string ros_namespace = teleop_name;
    cisst_ral::clean_namespace(ros_namespace);

    events_bridge().AddPublisherFromEventWrite<bool, CISST_RAL_MSG(std_msgs, Bool)>
        ("Setting", "bilateral_enabled", ros_namespace + "/bilateral_enabled");

    subscribers_bridge().AddSubscriberToCommandWrite<bool, CISST_RAL_MSG(std_msgs, Bool)>
        ("Setting", "set_bilateral_enabled",
         ros_namespace + "/set_bilateral_enabled");

    mtsManagerLocal * manager = mtsComponentManager::GetInstance();
    manager->AddComponent(this);
    manager->Connect(teleop_name, "Setting", events_bridge().GetName(), "Setting");
    manager->Connect(teleop_name, "Setting", subscribers_bridge().GetName(), "Setting");
}
