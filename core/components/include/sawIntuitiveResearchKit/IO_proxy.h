// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-05-17

#ifndef _dvrk_IO_proxy_h
#define _dvrk_IO_proxy_h

#include <memory>

#include <cisstMultiTask/mtsForwardDeclarations.h>
#include <cisstMultiTask/mtsFunctionVoid.h>

#include <sawIntuitiveResearchKit/IO_proxy_configuration.h>

// Always include last!
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

class mtsRobotIO1394;

namespace dvrk {

    class system;
    class arm_proxy;

    class CISST_EXPORT IO_proxy {
     public:

        friend class dvrk::system;
        friend class dvrk::arm_proxy;

        std::string m_name;
        dvrk::system * m_system = nullptr;
        dvrk::IO_proxy_configuration * m_config = nullptr;

        IO_proxy(const std::string & name,
                 dvrk::system * console,
                 dvrk::IO_proxy_configuration * config);

        // NOT_COPYABLE(IO_proxy);
        // NOT_MOVEABLE(IO_proxy);

        /*! Configure, i.e. load json and validate. */
        void post_configure(void);

        /*! Create and configure IO component. */
        void create_IO(void);

        void configure(const std::string & _file);

        void set_calibration_mode(const bool mode);

     protected:
        std::shared_ptr<mtsRobotIO1394> m_IO = nullptr;
        mtsFunctionVoid close_all_relays;
        mtsInterfaceRequired * m_interface_required;
        bool m_calibration_mode = false;
    };
}

#endif // _dvrk_IO_proxy_h
