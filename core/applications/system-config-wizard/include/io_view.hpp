// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-05-28

#ifndef CONFIG_WIZARD_IO_VIEW
#define CONFIG_WIZARD_IO_VIEW

#include "list_view.hpp"
#include "models/config_model.hpp"

namespace config_wizard {

class IOView : public ItemView {
public:
    IOView(SystemConfigModel& model, ListView& list_view, int id, QWidget* parent = nullptr);

    void updateData(int id) override;

private:
    SystemConfigModel* model;
    QLabel* display;
};

}

#endif // CONFIG_WIZARD_IO_VIEW
