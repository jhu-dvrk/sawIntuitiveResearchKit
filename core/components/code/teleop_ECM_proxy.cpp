// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2026 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-05-17

#include <sawIntuitiveResearchKit/teleop_ECM_proxy.h>

#include <cisstMultiTask/mtsManagerLocal.h>

#include <sawIntuitiveResearchKit/system.h>
#include <sawIntuitiveResearchKit/arm_proxy.h>
#include <sawIntuitiveResearchKit/console.h>
#include <sawIntuitiveResearchKit/teleop_ECM_proxy_configuration.h>

#include <sawIntuitiveResearchKit/mtsTeleOperationECMTwoHands.h>
#include <sawIntuitiveResearchKit/mtsTeleOperationECMOneHand.h>

dvrk::teleop_ECM_proxy::teleop_ECM_proxy(const std::string & name,
                                         dvrk::system * system,
                                         dvrk::console * console,
                                         dvrk::teleop_ECM_proxy_configuration * config):
    teleop_proxy(name, system, console),
    m_config(config)
{
}


void dvrk::teleop_ECM_proxy::post_configure(void)
{
    // check that ECM has been defined and has correct type
    auto iter = m_system->m_arm_proxies.find(m_config->ECM);
    if (iter == m_system->m_arm_proxies.end()) {
        cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: ECM \"{}\" is not defined in \"arms\"",
                                m_config->ECM);
        exit(EXIT_FAILURE);
    } else {
        auto arm_proxy = iter->second;
        if (!arm_proxy->m_config->ECM()) {
            cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: ECM \"{}\" type must be some type of ECM",
                                    m_config->ECM);
            exit(EXIT_FAILURE);
        }
        m_ECM_component_name = arm_proxy->m_arm_component_name;
        m_ECM_interface_name = arm_proxy->m_arm_interface_name;
    }
    m_arms_used.insert(m_config->ECM);

    if (m_config->one_hand()) {
        if (m_config->type == dvrk::teleop_ECM_type::TELEOP_ECM_TWO_HANDS) {
            m_config->type = dvrk::teleop_ECM_type::TELEOP_ECM_ONE_HAND;
        }
        std::string mtm = m_config->MTM;
        if (mtm.empty()) {
            mtm = m_config->MTMR.empty() ? m_config->MTML : m_config->MTMR;
        }
        iter = m_system->m_arm_proxies.find(mtm);
        if (iter == m_system->m_arm_proxies.end()) {
            cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: MTM \"{}\" is not defined in \"arms\"",
                                    mtm);
            exit(EXIT_FAILURE);
        } else {
            auto arm_proxy = iter->second;
            if (!arm_proxy->m_config->MTM()) {
                cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: MTM \"{}\" type must be some type of MTM",
                                        mtm);
                exit(EXIT_FAILURE);
            }
            m_MTM_component_name = arm_proxy->m_arm_component_name;
            m_MTM_interface_name = arm_proxy->m_arm_interface_name;
        }
        m_arms_used.insert(mtm);
    } else {
        // check that both MTMs have been defined and have correct type
        // MTML
        iter = m_system->m_arm_proxies.find(m_config->MTML);
        if (iter == m_system->m_arm_proxies.end()) {
            cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: MTML \"{}\" is not defined in \"arms\"",
                                    m_config->MTML);
            exit(EXIT_FAILURE);
        } else {
            auto arm_proxy = iter->second;
            if (!arm_proxy->m_config->MTM()) {
                cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: MTML \"{}\" type must be some type of MTM",
                                        m_config->MTML);
                exit(EXIT_FAILURE);
            }
            m_MTML_component_name = arm_proxy->m_arm_component_name;
            m_MTML_interface_name = arm_proxy->m_arm_interface_name;
        }
        // MTMR
        iter = m_system->m_arm_proxies.find(m_config->MTMR);
        if (iter == m_system->m_arm_proxies.end()) {
            cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: MTMR \"{}\" is not defined in \"arms\"",
                                    m_config->MTMR);
            exit(EXIT_FAILURE);
        } else {
            auto arm_proxy = iter->second;
            if (!arm_proxy->m_config->MTM()) {
                cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: MTMR \"{}\" type must be some type of MTM",
                                        m_config->MTMR);
                exit(EXIT_FAILURE);
            }
            m_MTMR_component_name = arm_proxy->m_arm_component_name;
            m_MTMR_interface_name = arm_proxy->m_arm_interface_name;
        }

        // make sure both MTMs are different
        if ((m_MTML_component_name == m_MTMR_component_name)
            && (m_MTML_interface_name == m_MTMR_interface_name)) {
            cmnLog::Logger()->error("teleop_ECM_proxy::post_configure: MTMs must be different");
            exit(EXIT_FAILURE);
        }

        m_arms_used.insert(m_config->MTML);
        m_arms_used.insert(m_config->MTMR);
    }
}


void dvrk::teleop_ECM_proxy::create_teleop(void)
{
    mtsManagerLocal * component_manager = mtsManagerLocal::GetInstance();
    auto type = m_config->type;
    if (m_config->one_hand() && type == dvrk::teleop_ECM_type::TELEOP_ECM_TWO_HANDS) {
        type = dvrk::teleop_ECM_type::TELEOP_ECM_ONE_HAND;
    }
    switch (type) {
    case dvrk::teleop_ECM_type::TELEOP_ECM_TWO_HANDS:
        {
            mtsTeleOperationECMTwoHands * teleop = new mtsTeleOperationECMTwoHands(m_name, m_config->period);
            teleop->Configure(m_config->configure_parameter);
            component_manager->AddComponent(teleop);
        }
        break;
    case dvrk::teleop_ECM_type::TELEOP_ECM_ONE_HAND:
        {
            mtsTeleOperationECMOneHand * teleop = new mtsTeleOperationECMOneHand(m_name, m_config->period);
            teleop->Configure(m_config->configure_parameter);
            component_manager->AddComponent(teleop);
        }
        break;
    case dvrk::teleop_ECM_type::TELEOP_ECM_TWO_HANDS_DERIVED:
        {
            mtsComponent * component;
            component = component_manager->GetComponent(m_name);
            if (component) {
                mtsTeleOperationECMTwoHands * teleop = dynamic_cast<mtsTeleOperationECMTwoHands *>(component);
                if (teleop) {
                    teleop->Configure(m_config->configure_parameter);
                } else {
                    cmnLog::Logger()->error("teleop_ECM_proxy_t::create_teleop: component \"{}\" doesn't seem to be derived from mtsTeleOperationECMTwoHands.",
                                            m_name);
                    exit(EXIT_FAILURE);
                }
            } else {
                cmnLog::Logger()->error("teleop_ECM_proxy_t::create_teleop: component \"{}\" not found.",
                                        m_name);
                exit(EXIT_FAILURE);
            }
        }
        break;
    case dvrk::teleop_ECM_type::TELEOP_ECM_ONE_HAND_DERIVED:
        {
            mtsComponent * component;
            component = component_manager->GetComponent(m_name);
            if (component) {
                mtsTeleOperationECMOneHand * teleop = dynamic_cast<mtsTeleOperationECMOneHand *>(component);
                if (teleop) {
                    teleop->Configure(m_config->configure_parameter);
                } else {
                    cmnLog::Logger()->error("teleop_ECM_proxy_t::create_teleop: component \"{}\" doesn't seem to be derived from mtsTeleOperationECMOneHand.",
                                            m_name);
                    exit(EXIT_FAILURE);
                }
            } else {
                cmnLog::Logger()->error("teleop_ECM_proxy_t::create_teleop: component \"{}\" not found.",
                                        m_name);
                exit(EXIT_FAILURE);
            }
        }
        break;
    case dvrk::teleop_ECM_type::TELEOP_ECM_TWO_HANDS_GENERIC:
    case dvrk::teleop_ECM_type::TELEOP_ECM_ONE_HAND_GENERIC:
        break;
    default:
        break;
    }

    // schedule connections
    if (m_config->one_hand()) {
        m_system->m_connections.Add(m_name, "MTM",
                                    m_MTM_component_name, m_MTM_interface_name);
    } else {
        m_system->m_connections.Add(m_name, "MTML",
                                    m_MTML_component_name, m_MTML_interface_name);
        m_system->m_connections.Add(m_name, "MTMR",
                                    m_MTMR_component_name, m_MTMR_interface_name);
    }
    m_system->m_connections.Add(m_name, "ECM",
                                m_ECM_component_name, m_ECM_interface_name);
    m_system->m_connections.Add(m_name, "clutch",
                                 m_system->GetName(), m_console->m_name + "/clutch"); // clutch from console
    m_system->m_connections.Add(m_system->GetName(), m_name,
                                 m_name, "Setting");
}
