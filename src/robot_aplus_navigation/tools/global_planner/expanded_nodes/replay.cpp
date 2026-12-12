// Compare the measured calls with unmodified NavFn's debug counter and path.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <nav2_navfn_planner/navfn.hpp>
#include <rcutils/logging.h>

static int visits = -1;
static void observe(const rcutils_log_location_t *, int, const char *,
                    rcutils_time_point_value_t, const char * format, va_list * args)
{
  if (std::strstr(format, "cells visited")) {
    char buffer[256];
    std::vsnprintf(buffer, sizeof(buffer), format, *args);
    if (std::sscanf(buffer, "[NavFn] Used %*d cycles, %d cells visited", &visits) != 1) {
      visits = -1;
    }
  }
}

int main()
{
  if (rcutils_logging_initialize() != RCUTILS_RET_OK) return 1;
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_DEBUG);
  rcutils_logging_set_output_handler(observe);
  int h[9];
  unsigned char grid[8000];
  while (std::fread(h, sizeof(h), 1, stdin) == 1) {
    if (h[2] != 100 || h[3] != 80 || std::fread(grid, sizeof(grid), 1, stdin) != 1) return 2;
    nav2_navfn_planner::NavFn planner(h[2], h[3]);
    planner.setCostmap(grid, true, false);
    planner.setStart(h+6);
    planner.setGoal(h+4);
    visits = -1;
    auto cancel = [] {return false;};
    if (h[1]) planner.calcNavFnAstar(cancel);
    else planner.calcNavFnDijkstra(cancel, true);
    if (visits != h[8]) {
      std::fprintf(stderr, "Stock NavFn visited %d vs recorded %d\n", visits, h[8]);
      return 3;
    }
    planner.setStart(h+6);
    const int len = planner.calcPath(400);
    if (len <= 0) return 4;
    std::fwrite(&len, sizeof(len), 1, stdout);
    std::fwrite(planner.getPathX(), sizeof(float), len, stdout);
    std::fwrite(planner.getPathY(), sizeof(float), len, stdout);
  }
  return std::feof(stdin) ? 0 : 5;
}
