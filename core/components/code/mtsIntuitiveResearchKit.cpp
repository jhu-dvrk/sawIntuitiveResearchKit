// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2023 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2023-10-26

#include <cisstCommon/cmnLogger.h>
#include <cisstOSAbstraction/osaGetTime.h>
#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKit.h>

mtsIntuitiveResearchKit::Logger::Logger(void)
{
    cmnLogger::SetMask(CMN_LOG_ALLOW_ALL);
    cmnLogger::SetMaskDefaultLog(CMN_LOG_ALLOW_ALL);
    cmnLogger::SetMaskFunction(CMN_LOG_ALLOW_ALL);
    // sawRobotIO
    cmnLogger::SetMaskClassMatching("mtsDigital", CMN_LOG_ALLOW_ALL);
    cmnLogger::SetMaskClassMatching("mtsDallasChip", CMN_LOG_ALLOW_ALL);
    cmnLogger::SetMaskClassMatching("mtsRobot", CMN_LOG_ALLOW_ALL);
    // sawControllers
    cmnLogger::SetMaskClassMatching("mtsPID", CMN_LOG_ALLOW_ALL);
    // sawIntuitiveResearchKit
    cmnLogger::SetMaskClassMatching("mtsDaVinci", CMN_LOG_ALLOW_ALL);
    cmnLogger::SetMaskClassMatching("mtsIntuitiveResearchKit", CMN_LOG_ALLOW_ALL);
    cmnLogger::SetMaskClassMatching("mtsTeleOperation", CMN_LOG_ALLOW_ALL);
    cmnLogger::SetMaskClassMatching("dvrk_", CMN_LOG_ALLOW_ALL);
    cmnLogger::AddChannel(std::cerr, CMN_LOG_ALLOW_ERRORS_AND_WARNINGS);
    // add log file with date so logs don't get overwritten
    std::string currentDateTime;
    osaGetDateTimeString(currentDateTime);
    m_log_file_stream = new std::ofstream(std::string("cisstLog-" + currentDateTime + ".txt").c_str());
    cmnLogger::AddChannel(*m_log_file_stream);
    cmnLogger::HaltDefaultLog(); // stop log to default cisstLog.txt
}

void mtsIntuitiveResearchKit::Logger::Stop(void)
{
  cmnLogger::Kill();
}
