// Center for Coastal and Ocean Mapping
// University of New Hampshire
// Copyright 2026, All rights reserved.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "asv_helm/throttle_floor.hpp"

using asv_helm::throttleFloor;
using asv_helm::validFloorParameter;

TEST(ThrottleFloor, WithoutASteerageSpeedItIsTheHistoricalHalfOfTheRudder)
{
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 0.0, 10.0, true), 0.5);
  EXPECT_DOUBLE_EQ(throttleFloor(-0.4, 0.5, 0.0, 30.0, true), 0.2);
  EXPECT_DOUBLE_EQ(throttleFloor(0.0, 0.5, 0.0, 0.0, true), 0.0);
}

TEST(ThrottleFloor, FadesWithTheSurgeToNoneAtTheSteerageSpeed)
{
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 2.0, 0.0, true), 0.5);     // at rest: all of it
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 2.0, 1.0, true), 0.25);    // half way
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 2.0, 2.0, true), 0.0);     // steering on speed
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 2.0, 10.0, true), 0.0);    // survey speed
}

TEST(ThrottleFloor, GoingAsternFadesTheSameWay)
{
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 2.0, -1.0, true), 0.25);
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 2.0, -5.0, true), 0.0);
}

TEST(ThrottleFloor, AnUnknownSurgeKeepsTheFullFloor)
{
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 0.5, 2.0, 10.0, false), 0.5);
  EXPECT_DOUBLE_EQ(
    throttleFloor(1.0, 0.5, 2.0, std::numeric_limits<double>::quiet_NaN(), true), 0.5);
}

TEST(ThrottleFloor, AFactorAboveOneNeverAsksForMoreThanFullThrottle)
{
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 2.0, 0.0, 0.0, true), 1.0);
  EXPECT_DOUBLE_EQ(throttleFloor(-0.8, 2.0, 0.0, 0.0, true), 1.0);
  EXPECT_DOUBLE_EQ(throttleFloor(1.0, 2.0, 2.0, 1.0, true), 0.5);     // fades from 1
  EXPECT_DOUBLE_EQ(throttleFloor(0.25, 2.0, 0.0, 0.0, true), 0.5);    // below 1: as before
}

TEST(ThrottleFloor, ParametersMustBeFiniteAndNotNegative)
{
  EXPECT_TRUE(validFloorParameter(0.0));
  EXPECT_TRUE(validFloorParameter(0.5));
  EXPECT_FALSE(validFloorParameter(-0.1));
  EXPECT_FALSE(validFloorParameter(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(validFloorParameter(std::numeric_limits<double>::quiet_NaN()));
}
