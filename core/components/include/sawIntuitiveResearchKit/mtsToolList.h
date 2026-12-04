// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2021 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2021-07-02

#ifndef _mtsToolList_h
#define _mtsToolList_h

#include <cisstCommon/cmnGenericObject.h>
#include <cisstCommon/cmnLogger.h>
#include <cisstCommon/cmnSearchPath.h>

#include <sawIntuitiveResearchKit/mtsIntuitiveResearchKitToolTypes.h>

// Always include last
#include <sawIntuitiveResearchKit/sawIntuitiveResearchKitExport.h>

class CISST_EXPORT mtsToolList
{
 public:
    inline mtsToolList(const cmnGenericObject & owner):
        OwnerServices(owner.Services())
    {}

    inline ~mtsToolList() {}

    bool Load(const cmnSearchPath & path,
              const std::string & file);

    bool Find(const std::string & toolName, size_t & index) const;

    std::string File(const size_t & index) const;

    std::string Name(const size_t & index) const;

    std::string VersionDescription(const size_t & index) const;

    std::string Description(const size_t & index) const;

    std::string FullDescription(const size_t & index) const;

    std::string Generation(const size_t & index) const;

    inline size_t size(void) const {
        return mTools.size();
    }

    std::string PossibleNames(const std::string & divider) const;

 protected:

    // for logs
    const cmnClassServicesBase * OwnerServices;

    inline const cmnClassServicesBase * Services(void) const {
        return this->OwnerServices;
    }

    inline cmnLogger::StreamBufType * GetLogMultiplexer(void) const {
        return cmnLogger::GetMultiplexer();
    }

    // actual list of tools by index
    std::vector<mtsIntuitiveResearchKitToolDescription *> mTools;

    // for faster searches and checks when adding tools
    std::multimap<std::string, size_t> mToolsByModel; // e.g. 400006
    std::multimap<std::string, size_t> mToolsByNameModel; // e.g. LARGE_NEEDLE_DRIVER_400006
};

#endif // _mtsToolList_h
