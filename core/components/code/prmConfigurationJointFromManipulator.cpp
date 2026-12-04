// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2023-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2023-01-05

#include <sawIntuitiveResearchKit/prmConfigurationJointFromManipulator.h>

void prmConfigurationJointFromManipulator(const robManipulator & manipulator,
                                          const size_t configuration_js_size,
                                          prmConfigurationJoint & configuration_js)
{
    configuration_js.Name().resize(configuration_js_size);
    configuration_js.Type().resize(configuration_js_size);
    const size_t manipulator_size = manipulator.links.size();
    std::vector<std::string> names(manipulator_size);
    std::vector<cmnJointType> types(manipulator_size);
    manipulator.GetJointNames(names);
    manipulator.GetJointTypes(types);
    for (size_t index = 0; index < manipulator_size; ++index) {
        configuration_js.Name().at(index) = names.at(index);
        configuration_js.Type().at(index) = types.at(index);
    }
    // position limits can be read as is
    configuration_js.PositionMin().SetSize(configuration_js_size, 0.0);
    configuration_js.PositionMax().SetSize(configuration_js_size, 0.0);
    manipulator.GetJointLimits(configuration_js.PositionMin().Ref(manipulator_size),
                               configuration_js.PositionMax().Ref(manipulator_size));
    // efforts
    configuration_js.EffortMin().SetSize(configuration_js_size, 0.0);
    configuration_js.EffortMax().SetSize(configuration_js_size, 0.0);
    manipulator.GetFTMaximums(configuration_js.EffortMax().Ref(manipulator_size));
    configuration_js.EffortMin().NegationOf(configuration_js.EffortMax());
}
