// Shared by the parity tests: where the Python-written logs live.
#pragma once

#include <gtest/gtest.h>

#include <cstdlib>
#include <string>

inline std::string trace(const char* name) {
  const char* dir = std::getenv("AUV_TRACE_DIR");
  if (!dir) {
    ADD_FAILURE() << "AUV_TRACE_DIR is not set. Run these through ctest (it generates the traces), "
                     "or run tools/make_parity_traces.py and set AUV_TRACE_DIR to its output folder.";
    return "";
  }
  return std::string(dir) + "/" + name;
}
