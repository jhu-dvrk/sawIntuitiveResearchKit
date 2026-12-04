// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-05-17

#include <sawIntuitiveResearchKit/teleop_proxy.h>

#include <cisstMultiTask/mtsManagerLocal.h>

#include <sawIntuitiveResearchKit/system.h>
#include <sawIntuitiveResearchKit/console.h>

dvrk::teleop_proxy::teleop_proxy(const std::string & name,
                                 dvrk::system * system,
                                 dvrk::console * console):
    m_name(name),
    m_system(system),
    m_console(console)
{
}
