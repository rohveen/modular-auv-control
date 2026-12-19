// Reader for the shared run-log format (docs/log_format.md, "auv-log v1").
// The Python side is auv/logio.py; the column list below must match it exactly. A mismatch makes
// read_log() throw, and the parity tests then fail, so the two cannot drift apart unnoticed.
#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace auv {

// Column offsets (each group is contiguous, in the order given in docs/log_format.md).
namespace col {
constexpr int t = 0;
constexpr int dt = 1;
constexpr int meas_eta = 2;    // x y z roll pitch yaw   (6)
constexpr int meas_nu = 8;     // u v w p q r            (6)
constexpr int ref_depth = 14;
constexpr int ref_heading = 15;
constexpr int ref_surge = 16;
constexpr int ref_sway = 17;
constexpr int tau = 18;        // X Y Z K M N            (6)
constexpr int u_cmd = 24;      // 8 thrusters
constexpr int u_act = 32;      // 8 thrusters
constexpr int true_eta = 40;   // 6
constexpr int true_nu = 46;    // 6
constexpr int depth_raw = 52;
constexpr int count = 53;
}  // namespace col

struct Log {
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> data;  // rows x col::count
  Eigen::Index rows() const { return data.rows(); }
  double at(Eigen::Index row, int column) const { return data(row, column); }
  // `n` consecutive columns of one row as a fixed-size vector.
  template <int N>
  Eigen::Matrix<double, N, 1> vec(Eigen::Index row, int first_column) const {
    return data.row(row).segment<N>(first_column).transpose();
  }
};

// Column names in file order (identical to auv.logio.columns()).
std::vector<std::string> expected_columns();

// Throws std::runtime_error if the file is missing, is not "auv-log v1", or has other columns.
Log read_log(const std::string& path);

}  // namespace auv
