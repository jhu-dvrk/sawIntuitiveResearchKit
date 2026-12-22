// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-05-17

#include <sawIntuitiveResearchKit/teleop_PSM_proxy.h>

#include <cisstMultiTask/mtsManagerLocal.h>

#include <sawIntuitiveResearchKit/system.h>
#include <sawIntuitiveResearchKit/arm_proxy.h>
#include <sawIntuitiveResearchKit/console.h>
#include <sawIntuitiveResearchKit/teleop_PSM_proxy_configuration.h>

#include <sawIntuitiveResearchKit/mtsTeleOperationPSM.h>

dvrk::teleop_PSM_proxy::teleop_PSM_proxy(const std::string & name,
                                         dvrk::system * system,
                                         dvrk::console * console,
                                         dvrk::teleop_PSM_proxy_configuration * config):
    teleop_proxy(name, system, console),
    m_config(config)
{
}


void dvrk::teleop_PSM_proxy::post_configure(void)
{
    auto iter = m_system->m_arm_proxies.find(m_config->MTM);
    if (iter == m_system->m_arm_proxies.end()) {
        cmnLog::Logger()->error("teleop_PSM_proxy::post_configure: MTM \"{}\" is not defined in \"arms\"",
                                m_config->MTM);
        exit(EXIT_FAILURE);
    } else {
        auto arm_proxy = iter->second;
        if (!arm_proxy->m_config->MTM()) {
            cmnLog::Logger()->error("teleop_PSM_proxy::post_configure: MTM \"{}\" type must be some type of MTM",
                                    m_config->MTM);
            exit(EXIT_FAILURE);
        }
        m_MTM_component_name = arm_proxy->m_arm_component_name;
        m_MTM_interface_name = arm_proxy->m_arm_interface_name;
    }
    iter = m_system->m_arm_proxies.find(m_config->PSM);
    if (iter == m_system->m_arm_proxies.end()) {
        cmnLog::Logger()->error("teleop_PSM_proxy::post_configure: PSM \"{}\" is not defined in \"arms\"",
                                m_config->PSM);
        exit(EXIT_FAILURE);
    } else {
        auto arm_proxy = iter->second;
        if (!arm_proxy->m_config->PSM()) {
            cmnLog::Logger()->error("teleop_PSM_proxy::post_configure: PSM \"{}\" type must be some type of PSM",
                                    m_config->PSM);
            exit(EXIT_FAILURE);
        }
        m_PSM_component_name = arm_proxy->m_arm_component_name;
        m_PSM_interface_name = arm_proxy->m_arm_interface_name;
    }
    m_arms_used.insert(m_config->MTM);
    m_arms_used.insert(m_config->PSM);
}


void dvrk::teleop_PSM_proxy::create_teleop(void)
{
    mtsManagerLocal * component_manager = mtsManagerLocal::GetInstance();
    switch (m_config->type) {
    case dvrk::teleop_PSM_type::TELEOP_PSM:
        {
            mtsTeleOperationPSM * teleop = new mtsTeleOperationPSM(m_name, m_config->period);
            teleop->Configure(m_config->configure_parameter);
            component_manager->AddComponent(teleop);
        }
        break;
    case dvrk::teleop_PSM_type::TELEOP_PSM_DERIVED:
        {
            mtsComponent * component;
            component = component_manager->GetComponent(m_name);
            if (component) {
                mtsTeleOperationPSM * teleop = dynamic_cast<mtsTeleOperationPSM *>(component);
                if (teleop) {
                    teleop->Configure(m_config->configure_parameter);
                } else {
                    cmnLog::Logger()->error("teleop_PSM_proxy::create_teleop: component \"{}\" doesn't seem to be derived from mtsTeleOperationPSM.",
                                            m_name);
                    exit(EXIT_FAILURE);
                }
            } else {
                cmnLog::Logger()->error("teleop_PSM_proxy::create_teleop: component \"{}\" not found.",
                                        m_name);
                exit(EXIT_FAILURE);
            }
        }
        break;
    default:
        break;
    }

    // schedule connections
    m_system->m_connections.Add(m_name, "MTM",
                                m_MTM_component_name, m_MTM_interface_name);
    m_system->m_connections.Add(m_name, "PSM",
                                m_PSM_component_name, m_PSM_interface_name);
    m_system->m_connections.Add(m_name, "clutch",
                                m_system->GetName(), m_console->m_name + "/clutch/" + m_name);
    m_system->m_connections.Add(m_system->GetName(), m_name,
                                m_name, "Setting");
    if ((m_config->PSM_base_frame.component != "")
        && (m_config->PSM_base_frame.interface != "")) {
        m_system->m_connections.Add(m_name, "PSM_base_frame",
                                    m_config->PSM_base_frame.component,
                                    m_config->PSM_base_frame.interface);
    }
}
