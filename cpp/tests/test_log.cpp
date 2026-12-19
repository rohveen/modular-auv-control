#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "auv/log.hpp"

TEST(LogFormat, ColumnOffsetsMatchTheColumnNames) {
  const std::vector<std::string> c = auv::expected_columns();
  ASSERT_EQ(static_cast<int>(c.size()), auv::col::count);
  EXPECT_EQ(c[auv::col::t], "t");
  EXPECT_EQ(c[auv::col::dt], "dt");
  EXPECT_EQ(c[auv::col::meas_eta], "meas_x");
  EXPECT_EQ(c[auv::col::meas_nu], "meas_u");
  EXPECT_EQ(c[auv::col::ref_depth], "ref_depth");
  EXPECT_EQ(c[auv::col::ref_sway], "ref_sway");
  EXPECT_EQ(c[auv::col::tau], "tau_X");
  EXPECT_EQ(c[auv::col::u_cmd], "u_cmd_H_FR");
  EXPECT_EQ(c[auv::col::u_act], "u_act_H_FR");
  EXPECT_EQ(c[auv::col::true_eta], "true_x");
  EXPECT_EQ(c[auv::col::true_nu], "true_u");
  EXPECT_EQ(c[auv::col::depth_raw], "depth_raw");
}

TEST(LogFormat, RejectsMissingAndForeignFiles) {
  EXPECT_THROW(auv::read_log("does/not/exist.csv"), std::runtime_error);
  const auto path = std::filesystem::temp_directory_path() / "auv_not_a_log.csv";
  {
    std::ofstream f(path);
    f << "# auv-log v2\nt,dt\n";
  }
  EXPECT_THROW(auv::read_log(path.string()), std::runtime_error);
  {
    std::ofstream f(path);
    f << "# auv-log v1\n# units\nt,dt\n";
  }
  EXPECT_THROW(auv::read_log(path.string()), std::runtime_error);
  std::filesystem::remove(path);
}
