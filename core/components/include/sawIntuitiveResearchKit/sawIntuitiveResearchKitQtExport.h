// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2016 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2016-02-21

// check if this module is build as a DLL
#ifdef sawIntuitiveResearchKitQt_EXPORTS
#define CISST_THIS_LIBRARY_AS_DLL
#endif

// include common defines
#include <cisstCommon/cmnExportMacros.h>

// avoid impact on other modules
#undef CISST_THIS_LIBRARY_AS_DLL

