// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-06-14

#ifndef CONFIG_WIZARD_CONSOLE_EDITOR
#define CONFIG_WIZARD_CONSOLE_EDITOR

#include <QtWidgets>

#include "config_sources.hpp"
#include "models/config_model.hpp"

#include "console_inputs_editor.hpp"
#include "teleop_editor.hpp"

namespace config_wizard {

class ConsoleEditor : public QWidget {
    Q_OBJECT

public:
    ConsoleEditor(ConsoleConfig& config, SystemConfigModel& model, ConfigSources& config_sources, QWidget* parent = nullptr);

    bool close();

signals:
    void nameChanged(std::string name);

private:
    ConsoleConfig* config;

    ConsoleInputsEditor* inputs_editor;
    TeleopEditor psm_teleop_editor;
    TeleopEditor ecm_teleop_editor;

    QLineEdit* name_input;
};

class ConsolesContainer : public QTabWidget {
    Q_OBJECT

public:
    ConsolesContainer(SystemConfigModel& model, ConfigSources& config_sources, QWidget* parent = nullptr);

private:
    void openConsole(ConsoleConfig& config);
    void addConsole();
    void removeConsole(int index);

    SystemConfigModel* model;
    ConfigSources* config_sources;
};

}

#endif // CONFIG_WIZARD_CONSOLE_EDITOR
