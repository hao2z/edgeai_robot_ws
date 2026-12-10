#include <gtest/gtest.h>
#include "simulation_rate.hpp"

TEST(SimulationRate, UsesSteadyWallWindowAndExcludesOldLoad)
{
  edgeai_navigation_rviz::SimulationRate rate;
  EXPECT_FALSE(rate.sample(0., 1.));
  for (int i = 1; i <= 10; ++i) {EXPECT_DOUBLE_EQ(*rate.sample(i, 1.+i*.5), .5);}
  for (int i = 11; i <= 20; ++i) {rate.sample(i, 6.+(i-10)*.8);}
  EXPECT_NEAR(*rate.sample(21., 14.8), .8, 1e-10);
}

TEST(SimulationRate, HandlesMissingClockPauseResetAndResume)
{
  edgeai_navigation_rviz::SimulationRate rate;
  EXPECT_FALSE(rate.sample(0., 0.));
  EXPECT_FALSE(rate.sample(1., 0.));
  EXPECT_FALSE(rate.sample(2., 1.));
  for (int i = 3; i <= 12; ++i) {rate.sample(i, 1.);}
  EXPECT_DOUBLE_EQ(*rate.sample(13., 1.), 0.);
  EXPECT_FALSE(rate.sample(14., 0.));
  EXPECT_FALSE(rate.sample(15., .7));
  EXPECT_DOUBLE_EQ(*rate.sample(16., 1.4), .7);
  EXPECT_FALSE(rate.sample(16., 1.5));  // Non-increasing wall clock resets.
}
