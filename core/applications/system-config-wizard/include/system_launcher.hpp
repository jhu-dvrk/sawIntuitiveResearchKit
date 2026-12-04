// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-07-28

#ifndef CONFIG_WIZARD_SYSTEM_LAUNCHER
#define CONFIG_WIZARD_SYSTEM_LAUNCHER

#include <QApplication>
#include <QtCore>
#include <optional>

#include "models/config_model.hpp"

namespace config_wizard {

class SystemLauncher : public QObject {
    Q_OBJECT

public:
    SystemLauncher(QCoreApplication& app, bool dark_mode = false);

    std::string launch(const SystemConfigModel& model);

    bool isRunning();

signals:
    void error(std::string message);
    void stateChanged();

private:
    std::optional<QString> findSystem();
    int getROSVersion();

    void onFinished(int exit_code, QProcess::ExitStatus status);
    void onStateChanged(QProcess::ProcessState new_state);
    void onError(QProcess::ProcessError error);

    QCoreApplication* application;
    bool dark_mode;

    QProcess process;
    QTemporaryFile temp_config_file;
};

}

#endif // CONFIG_WIZARD_SYSTEM_LAUNCHER
