#pragma once

#include <iostream>
#include <string>
#include <string_view>

namespace uav_planner {

/// Persistent NDJSON (newline-delimited JSON) Engine RPC bridge that allows desktop GUI shells
/// (Electron / native WebView / Qt) to drive the compiled C++20 mission planner in sub-millisecond
/// latency over stdin/stdout with zero external dependencies.
class EngineRpcServer {
 public:
  /// Processes a single JSON request line and returns a single-line JSON response.
  /// Never throws; errors are serialized as `{"ok":false,"id":...,"error":"..."}`.
  [[nodiscard]] static std::string handle_request(std::string_view request_line) noexcept;

  /// Runs a blocking NDJSON read-eval-print loop on `in` / `out` until EOF.
  static int run_stdio_loop(std::istream& in = std::cin, std::ostream& out = std::cout);
};

}  // namespace uav_planner
