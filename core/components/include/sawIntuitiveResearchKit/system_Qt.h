// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2015-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2015-07-13

#ifndef _dvrk_system_Qt_h
#define _dvrk_system_Qt_h

#include <cisstCommon/cmnGenericObject.h>
#include <cisstMultiTask/mtsDelayedConnections.h>

// Always include last!
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitQtExport.h>

class QTabWidget;
class QWidget;

namespace dvrk {
    class system;

    class CISST_EXPORT system_Qt: public cmnGenericObject
    {
        CMN_DECLARE_SERVICES(CMN_NO_DYNAMIC_CREATION, CMN_LOG_ALLOW_DEFAULT);

    public:
        system_Qt(void);

        void configure(dvrk::system * _system);

        inline void connect(void) {
            m_connections.Connect();
        }

        void add_tab(QWidget * _widget, const std::string & _name);

    protected:
        mtsDelayedConnections m_connections;
        QTabWidget * m_tab_widget;
    };
}

CMN_DECLARE_SERVICES_INSTANTIATION(dvrk::system_Qt);

#endif // _dvrk_system_Qt_h
