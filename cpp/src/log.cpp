#include "auv/log.hpp"

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace auv {
namespace {

const char* const kEuler[] = {"x", "y", "z", "roll", "pitch", "yaw"};
const char* const kVel[] = {"u", "v", "w", "p", "q", "r"};
const char* const kWrench[] = {"X", "Y", "Z", "K", "M", "N"};
const char* const kThrusters[] = {"H_FR", "H_FL", "H_RR", "H_RL", "V_FR", "V_FL", "V_RR", "V_RL"};

template <std::size_t N>
void add_group(std::vector<std::string>& out, const std::string& prefix, const char* const (&names)[N]) {
  for (const char* n : names) out.push_back(prefix + "_" + n);
}

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> parts;
  std::string item;
  std::stringstream ss(line);
  while (std::getline(ss, item, ',')) parts.push_back(item);
  return parts;
}

}  // namespace

std::vector<std::string> expected_columns() {
  std::vector<std::string> c = {"t", "dt"};
  add_group(c, "meas", kEuler);
  add_group(c, "meas", kVel);
  for (const char* n : {"ref_depth", "ref_heading", "ref_surge", "ref_sway"}) c.push_back(n);
  add_group(c, "tau", kWrench);
  add_group(c, "u_cmd", kThrusters);
  add_group(c, "u_act", kThrusters);
  add_group(c, "true", kEuler);
  add_group(c, "true", kVel);
  c.push_back("depth_raw");
  return c;
}

Log read_log(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot open log file: " + path);

  std::string line;
  if (!std::getline(f, line) || line.rfind("# auv-log v1", 0) != 0) {
    throw std::runtime_error(path + ": not an auv-log v1 file");
  }
  std::vector<std::string> header;
  while (std::getline(f, line)) {
    if (!line.empty() && line[0] == '#') continue;
    header = split(line);
    break;
  }
  if (header != expected_columns()) {
    throw std::runtime_error(path + ": columns do not match the auv-log v1 schema");
  }

  std::vector<double> values;
  Eigen::Index rows = 0;
  while (std::getline(f, line)) {
    if (line.empty()) continue;
    const std::vector<std::string> parts = split(line);
    if (static_cast<int>(parts.size()) != col::count) {
      throw std::runtime_error(path + ": row " + std::to_string(rows + 1) + " has the wrong number of columns");
    }
    for (const std::string& p : parts) values.push_back(std::strtod(p.c_str(), nullptr));
    ++rows;
  }
  Log log;
  log.data = Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>(
      values.data(), rows, col::count);
  return log;
}

}  // namespace auv
