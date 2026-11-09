#include <gtest/gtest.h>
#include "canopen_402_driver/mode_support.hpp"

using ros2_canopen::drive_mode_supported;
using ros2_canopen::eyou_zero_mode_support_mask;

TEST(ModeSupport, ExactIdentityAndFirmwareOnly)
{
  const auto mask = eyou_zero_mode_support_mask(0x220811, 0x668, 0x221401, 16, "V133-0262");
  EXPECT_EQ(mask, 0x1C0u);
  EXPECT_EQ(eyou_zero_mode_support_mask(0x220811, 0x668, 0x221401, 16,
    std::string("V133-0262\0\0", 11)), mask);
  EXPECT_EQ(eyou_zero_mode_support_mask(0, 0x668, 0x221401, 16, "V133-0262"), 0u);
  EXPECT_EQ(eyou_zero_mode_support_mask(0x220811, 0, 0x221401, 16, "V133-0262"), 0u);
  EXPECT_EQ(eyou_zero_mode_support_mask(0x220811, 0x668, 0, 16, "V133-0262"), 0u);
  EXPECT_EQ(eyou_zero_mode_support_mask(0x220811, 0x668, 0x221401, 17, "V133-0262"), 0u);
  EXPECT_EQ(eyou_zero_mode_support_mask(0x220811, 0x668, 0x221401, 16, "V133-0263"), 0u);
  EXPECT_EQ(eyou_zero_mode_support_mask(0x220811, 0x668, 0x221401, 16, ""), 0u);
}

TEST(ModeSupport, ZeroFallbackOnlyAllowsProjectPositionAndVelocityModes)
{
  for (uint16_t mode = 0; mode <= 33; ++mode) {
    EXPECT_FALSE(drive_mode_supported(mode, 0));
    EXPECT_EQ(drive_mode_supported(mode, 0, 0x1C0), mode >= 7 && mode <= 9);
  }
}

TEST(ModeSupport, NonzeroDeviceReportAlwaysTakesPrecedence)
{
  EXPECT_TRUE(drive_mode_supported(1, 1, 0x1C0));
  EXPECT_FALSE(drive_mode_supported(9, 1, 0x1C0));
  EXPECT_TRUE(drive_mode_supported(9, 0x100));
  EXPECT_TRUE(drive_mode_supported(32, 0x80000000));
  EXPECT_FALSE(drive_mode_supported(0, 0xFFFFFFFF));
  EXPECT_FALSE(drive_mode_supported(33, 0xFFFFFFFF));
}
