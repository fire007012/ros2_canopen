#include <gtest/gtest.h>
#include <limits>
#include "canopen_402_driver/position_trajectory.hpp"

using ros2_canopen::PositionTrajectory;

TEST(PositionTrajectory, SamplesCompletePlanWithoutAnyClientUpdates)
{
  PositionTrajectory plan;
  plan.start({1., 2., 1.}, {0., 3., 6.}, 1., 1., 1., 7, 10.);
  double previous = 1.;
  for (int tick = 0; tick <= 300; ++tick)
  {
    const double elapsed = tick * .02;
    const auto p = plan.sample(7, true, 10. + elapsed);
    ASSERT_TRUE(p);
    EXPECT_LE(std::abs(*p - previous), .013);
    EXPECT_GE(*p, 1.);
    EXPECT_LE(*p, 2.);
    if (tick == 75 || tick == 225) { EXPECT_NEAR(*p, 1.5, 1e-10); }
    if (tick == 150) { EXPECT_DOUBLE_EQ(*p, 2.); }
    previous = *p;
  }
  EXPECT_DOUBLE_EQ(previous, 1.);
  EXPECT_FALSE(plan.active());
  EXPECT_FALSE(plan.sample(7, true, 16.02));
}

TEST(PositionTrajectory, InvalidPlansDoNotArmMotion)
{
  PositionTrajectory p;
  auto reject = [&](std::vector<double> positions, std::vector<double> times,
                    double velocity = 1., double acceleration = 1.) {
    EXPECT_THROW(p.start(positions, times, 0., velocity, acceleration, 1, 0.), std::invalid_argument);
    EXPECT_FALSE(p.active());
  };
  reject({}, {});
  reject({0., 1.}, {0.});
  reject({.1, 1.}, {0., 3.});
  reject({0., 1.}, {1., 3.});
  reject({0., 1.}, {0., 0.});
  reject({0., 1.}, {0., -1.});
  reject({0., 1.}, {0., 31.});
  reject({0., 1.}, {0., 3.}, .1, 1.);
  reject({0., 1.}, {0., 3.}, 1., .1);
  reject({0., std::numeric_limits<double>::quiet_NaN()}, {0., 3.});
  reject({0., 1.}, {0., std::numeric_limits<double>::infinity()});
  reject({0., 1.}, {0., 3.}, -1., 1.);
}

TEST(PositionTrajectory, RevokedSessionCannotResumeOldPlan)
{
  PositionTrajectory p;
  p.start({0., 1.}, {0., 3.}, 0., 1., 1., 4, 0.);
  EXPECT_FALSE(p.sample(5, true, .02));
  EXPECT_FALSE(p.sample(4, true, .04));
  p.start({0., 1.}, {0., 3.}, 0., 1., 1., 5, .04);
  EXPECT_FALSE(p.sample(5, false, .06));
  EXPECT_FALSE(p.sample(5, true, .08));
}

TEST(PositionTrajectory, DeadlineOrClockFailureClearsPlanInsteadOfCatchingUp)
{
  PositionTrajectory p;
  p.start({0., 1.}, {0., 3.}, 0., 1., 1., 1, 1.);
  EXPECT_THROW(p.sample(1, true, 1.101), std::runtime_error);
  EXPECT_FALSE(p.active());
  p.start({0., 1.}, {0., 3.}, 0., 1., 1., 1, 2.);
  EXPECT_THROW(p.sample(1, true, 1.99), std::runtime_error);
  EXPECT_FALSE(p.active());
}

TEST(PositionTrajectory, ReplacementRequiresExplicitStop)
{
  PositionTrajectory p;
  p.start({0., 1.}, {0., 3.}, 0., 1., 1., 1, 0.);
  EXPECT_THROW(p.start({0., -1.}, {0., 3.}, 0., 1., 1., 1, .02), std::invalid_argument);
  EXPECT_TRUE(p.active());
  EXPECT_GT(*p.sample(1, true, .04), 0.);
  p.clear();
  EXPECT_FALSE(p.sample(1, true, .06));
}
