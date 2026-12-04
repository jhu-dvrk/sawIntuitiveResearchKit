// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2025 Johns Hopkins University

// Authors: Brendan Burkhart
// Created on: 2025-05-24

#ifndef CONFIG_WIZARD_ACCORDION
#define CONFIG_WIZARD_ACCORDION

#include <QtWidgets>

namespace config_wizard {

class Accordion : public QFrame {
    Q_OBJECT

public:
    Accordion(bool start_open = true, QWidget* parent = nullptr);
    Accordion(const QString& title, const QString& background_color, bool start_open = true, QWidget* parent = nullptr);

    void setWidget(QWidget* contents);

signals:
    void toggled(bool is_open);

private:
    void toggle(bool button_checked);
    void animation_finished();

    bool is_open;

    QToolButton* button;
    QWidget* contents;

    QPropertyAnimation* animation;
};

}

#endif // CONFIG_WIZARD_ACCORDION
