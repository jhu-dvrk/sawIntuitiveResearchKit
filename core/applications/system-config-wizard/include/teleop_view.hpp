// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-06-06

#ifndef CONFIG_WIZARD_TELEOP_VIEW
#define CONFIG_WIZARD_TELEOP_VIEW

#include "list_view.hpp"
#include "models/config_model.hpp"

namespace config_wizard {

class PSMTeleopView : public ItemView {
public:
    PSMTeleopView(ConsoleConfig& config, ListView& list_view, int id, QWidget* parent = nullptr);

    void updateData(int idx) override;

private:
    ConsoleConfig* config;
    QLabel* display;
};

class ECMTeleopView : public ItemView {
public:
    ECMTeleopView(ConsoleConfig& config, ListView& list_view, int id, QWidget* parent = nullptr);

    void updateData(int idx) override;

private:
    ConsoleConfig* config;
    QLabel* display;
};

}

#endif // CONFIG_WIZARD_TELEOP_VIEW
