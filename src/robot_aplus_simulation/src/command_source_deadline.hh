#pragma once

#include <cstdint>

namespace robot_aplus
{
inline bool SourceDeadlineElapsed(int64_t sourceNs, int64_t nowNs, int64_t limitNs)
{
  return sourceNs > 0 && limitNs > 0 && nowNs >= sourceNs && nowNs - sourceNs >= limitNs;
}

inline bool SourceStampIsCurrent(int64_t stampNs, int64_t nowNs, int64_t boundaryNs,
                                 int64_t previousNs, int64_t limitNs)
{
  return stampNs > boundaryNs && stampNs > previousNs && stampNs <= nowNs &&
         !SourceDeadlineElapsed(stampNs, nowNs, limitNs);
}
}  // namespace robot_aplus
