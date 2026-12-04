// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-11-11

#include <cppunit/TestCase.h>
#include <cppunit/extensions/HelperMacros.h>

#include <cisstVector/vctDynamicVectorTypes.h>
#include <sawIntuitiveResearchKit/robManipulatorECM.h>
#include <sawIntuitiveResearchKit/robManipulatorMTM.h>

class ManipulatorTestData {
public:
    std::string Name;
    size_t NumberOfLinks;
    robManipulator * Manipulator;
    vctDoubleVec LowerLimits;
    vctDoubleVec UpperLimits;
    vctDoubleVec Increments;
    vctDoubleVec ActualJoints, PreviousActualJoints;
    vctFrm4x4 ActualPose;
    vctDoubleVec SolutionJoints;
    vctFrm4x4 SolutionPose;

    virtual void CheckIKResults(void) = 0;
};

class robManipulatorTest : public CppUnit::TestFixture
{
protected:

    CPPUNIT_TEST_SUITE(robManipulatorTest);
    {
        CPPUNIT_TEST(TestECMIKSampleJointSpace);
        CPPUNIT_TEST(TestMTMIKSampleJointSpace);
    }
    CPPUNIT_TEST_SUITE_END();

    // helper method to load kinematics with some basic tests
    void SetupTestData(ManipulatorTestData & data,
                       const std::string & filename);

    void ComputeAndTestIK(ManipulatorTestData & data);

    // create a trajectory of points over the whole joint space and
    // returns joint values as well as forward kinematic
    void TestSampleJointSpace(ManipulatorTestData & data);

public:

    void setUp(void) {
    }

    void tearDown(void) {
    }

    void TestECMIKSampleJointSpace(void);

    void TestMTMIKSampleJointSpace(void);
};

CPPUNIT_TEST_SUITE_REGISTRATION(robManipulatorTest);
