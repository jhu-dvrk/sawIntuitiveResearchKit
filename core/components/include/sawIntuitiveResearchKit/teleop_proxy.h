// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-05-17

#ifndef _dvrk_teleop_proxy_h
#define _dvrk_teleop_proxy_h

#include <set>

#include <cisstMultiTask/mtsForwardDeclarations.h>
#include <cisstMultiTask/mtsFunctionWrite.h>

// Always include last!
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

namespace dvrk {

    class system;
    class console;

    class CISST_EXPORT teleop_proxy {
    public:

        friend class dvrk::system;
        friend class dvrk::console;

        typedef enum {UNDEFINED, PSM, ECM} teleop_type;

        std::string m_name;
        dvrk::system * m_system = nullptr;
        dvrk::console * m_console = nullptr;

        teleop_proxy(const std::string & name,
                     dvrk::system * system,
                     dvrk::console * console);
        virtual ~teleop_proxy() = default;

        // NOT_COPYABLE(teleop_PSM_proxy);
        // NOT_MOVEABLE(teleop_PSM_proxy);

        virtual teleop_type type(void) const = 0;

        virtual void post_configure(void) = 0;

        /*! Create and configure the teleoperation component. */
        virtual void create_teleop(void) = 0;

     protected:
        mtsFunctionWrite state_command;
        mtsFunctionWrite set_scale;
        mtsInterfaceRequired * m_interface_required;

        bool m_enabled = false; // actually selected and in use
        bool m_selected = false; // user wants this

        std::set<std::string> m_arms_used;
    };
}

#endif // _dvrk_teleop_proxy_h
