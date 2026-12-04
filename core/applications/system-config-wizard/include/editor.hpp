// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-06-08

#ifndef CONFIG_WIZARD_EDITOR
#define CONFIG_WIZARD_EDITOR

#include <QtWidgets>

#include "config_editor.hpp"
#include "config_sources.hpp"
#include "system_launcher.hpp"

namespace config_wizard {

class Editor : public QStackedWidget {
    Q_OBJECT

public:
    Editor(ConfigSources& config_sources, SystemLauncher& launcher, QWidget* parent = nullptr);

public slots:
    void newConfig();
    void openConfig();
    void openConfigFile(std::filesystem::path config_file);

    void save();
    void saveAs();

    void closeConfig(int index);
    bool closeAllConfigs();

private:
    void createTab(std::unique_ptr<ConfigEditor>);

    QTabWidget* tabs;
    ConfigSources* config_sources;
    SystemLauncher* launcher;

    QShortcut* close_config_shortcut;
};

}

#endif // CONFIG_WIZARD_EDITOR
