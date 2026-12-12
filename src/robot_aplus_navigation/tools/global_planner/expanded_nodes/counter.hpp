// Instrumentation for one synchronous NavFn propagation in a benchmark thread.
#pragma once
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace gpl_trace
{
struct Counter
{
  std::vector<unsigned char> grid;
  std::vector<uint32_t> visits;

  void reset(const unsigned char * cells, int n)
  {
    grid.assign(cells, cells + n);
    visits.assign(n, 0);
  }

  void save(bool astar, int nx, int ny, const int * from, const int * to, int nc) const
  {
    const char * path = std::getenv("GPL_TRACE");
    if (!path) {
      throw std::runtime_error("Benchmark overlay requires GPL_TRACE");
    }
    const int32_t header[] = {1, astar, nx, ny, from[0], from[1], to[0], to[1], nc};
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path, std::ios::binary | std::ios::app);
    file.write(reinterpret_cast<const char *>(header), sizeof(header));
    file.write(reinterpret_cast<const char *>(grid.data()), grid.size());
    file.write(reinterpret_cast<const char *>(visits.data()), visits.size() * sizeof(uint32_t));
    file.close();
  }
};
static thread_local Counter counter;
}  // namespace gpl_trace
