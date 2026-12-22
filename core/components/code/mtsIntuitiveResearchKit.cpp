// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2023 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2023-10-26

#include <cisstCommon/cmnLog.h>
#include <cisstOSAbstraction/osaTime.h>
#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKit.h>

mtsIntuitiveResearchKit::Logger::Logger(void)
{
    cmnLog::SetLevel(spdlog::level::trace);
    // sawRobotIO
    cmnLog::SetLoggerLevelMatching("mtsDigital", spdlog::level::trace);
    cmnLog::SetLoggerLevelMatching("mtsDallasChip", spdlog::level::trace);
    cmnLog::SetLoggerLevelMatching("mtsRobot", spdlog::level::trace);
    // sawControllers
    cmnLog::SetLoggerLevelMatching("mtsPID", spdlog::level::trace);
    // sawIntuitiveResearchKit
    cmnLog::SetLoggerLevelMatching("mtsDaVinci", spdlog::level::trace);
    cmnLog::SetLoggerLevelMatching("mtsIntuitiveResearchKit", spdlog::level::trace);
    cmnLog::SetLoggerLevelMatching("mtsTeleOperation", spdlog::level::trace);
    cmnLog::SetLoggerLevelMatching("dvrk_", spdlog::level::trace);
    cmnLog::AddStdErr(spdlog::level::warn);
    // add log file with date so logs don't get overwritten
    std::string currentDateTime;
    osaGetDateTimeString(currentDateTime);
    m_log_file_stream = new std::ofstream(std::string("cisstLog-" + currentDateTime + ".txt").c_str());
    cmnLog::AddStream(*m_log_file_stream);
    cmnLog::HaltDefaultLog(); // stop log to default cisstLog.txt
}

void mtsIntuitiveResearchKit::Logger::Stop(void)
{
  cmnLog::Shutdown();
}
