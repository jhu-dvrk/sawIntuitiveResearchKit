// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-05-17

#ifndef CONFIG_WIZARD_MAINWINDOW_HPP
#define CONFIG_WIZARD_MAINWINDOW_HPP

#include <QMainWindow>
#include <QMenu>
#include <filesystem>

#include "config_sources.hpp"
#include "editor.hpp"
#include "system_launcher.hpp"

namespace config_wizard {

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    MainWindow(SystemLauncher& launcher);

public:
    void newConfig();
    void openConfigFile(std::filesystem::path config);

private slots:
    void open_folder();
    void folder_chosen();

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    void createActions();
    void createMenus();

    QFileDialog directory_chooser;

    Editor* editor;
    ConfigSources* config_sources;

    QMenu* file_menu;
    QAction* open_source;
    QAction* new_config;
    QAction* open_config;
    QAction* save_config;
    QAction* save_config_as;
    QAction* quit_action;
};

}

#endif // CONFIG_WIZARD_MAINWINDOW_HPP
