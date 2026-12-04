// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-05-17

#ifndef CONFIG_WIZARD_IO_EDITOR
#define CONFIG_WIZARD_IO_EDITOR

#include <QtWidgets>

#include "models/config_model.hpp"
#include "models/enum_list_model.hpp"

namespace config_wizard {

class IOEditPage : public QWizardPage {
    Q_OBJECT

public:
    IOEditPage(IOConfig& config, const SystemConfigModel& model, QWidget* parent = nullptr);

    int nextId() const override { return -1; }

    void initializePage() override;

    bool nameAlreadyUsed() const;
    bool portAlreadyUsed() const;
    bool isComplete() const override;

    void setId(int id) {  config_id = id; }

private:
    IOConfig* config;
    int config_id = -1;

    const SystemConfigModel* model;

    QLineEdit* name_input;
    QLabel* name_invalid_msg;

    QSpinBox* frequency_input;
    QDoubleSpinBox* watchdog_timeout_input;

    QComboBox* port_selector;
    EnumListModel<IOPort> port_model;

    QComboBox* protocol_selector;
    EnumListModel<IOProtocol> protocol_model;
};

class IOEditor : public QWizard {
    Q_OBJECT

public:
    IOEditor(SystemConfigModel& model, QWidget* parent = nullptr);

public slots:
    void setId(int id);

private:
    void save();

    IOEditPage* edit_page;

    SystemConfigModel* model;
    IOConfig config;
    int config_id = -1;
};

}

#endif // CONFIG_WIZARD_IO_EDITOR
