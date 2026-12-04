// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-07-06

#ifndef CONFIG_WIZARD_CONSOLE_INPUTS_EDITOR
#define CONFIG_WIZARD_CONSOLE_INPUTS_EDITOR

#include <QtWidgets>

#include "config_sources.hpp"
#include "models/config_model.hpp"
#include "models/enum_list_model.hpp"

namespace config_wizard {

class ConsoleInputsEditor : public QWidget {
    Q_OBJECT

public:
    ConsoleInputsEditor(ConsoleInputConfig& model, ConfigSources& sources, ListModelT<ArmConfig>& arms, QWidget* parent = nullptr);

private:
    ConsoleInputConfig* model;
    ConfigSources* config_sources;
    ListModelT<ArmConfig>* arms;

    EnumListModel<ConsoleInputType> input_type_model;
    EnumListModel<HeadSensorType> head_sensor_type_model;

    QComboBox* pedals_available_mtms;
    QComboBox* head_sensor_available_mtms;

    QComboBox* available_forcedimensions;

    void updateAvailableArms();
};

}

#endif // CONFIG_WIZARD_CONSOLE_INPUTS_EDITOR
