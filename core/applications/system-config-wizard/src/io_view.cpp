// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-05-28

#include "io_view.hpp"

#include <cmath>

namespace config_wizard {

IOView::IOView(SystemConfigModel& model, ListView& list_view, int id, QWidget* parent)
    : ItemView(list_view, id, parent), model(&model) {
    QHBoxLayout* layout = new QHBoxLayout(this);

    display = new QLabel();
    updateData(id);

    QPushButton* edit_button = new QPushButton("Edit");
    QPushButton* delete_button = new QPushButton("Delete");

    layout->addWidget(display);
    layout->addStretch();
    layout->addWidget(edit_button);
    layout->addWidget(delete_button);

    QObject::connect(edit_button, &QPushButton::clicked, this, [this, &list_view](){ emit list_view.edit(this->id); });
    QObject::connect(delete_button, &QPushButton::clicked, this, [this, &list_view](){ emit list_view.try_delete(this->id); });
}

void IOView::updateData(int id) {
    this->id = id;

    const IOConfig& io = model->io_configs->get(id);
    QString text = QString::fromStdString(io.name + ": " + io.port.name());
    if (io.period_ms.has_value()) {
        int frequency = int(std::round(1.0 / *io.period_ms));
        text += " @ " + QString::number(frequency) + " Hz";
    }

    display->setText(text);
}

}
