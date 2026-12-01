#pragma once
#include "lio/params.h"
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

namespace IDW_LIO_F {
template <class Range, class Body>
void parallelFor(const Range& range, const Body& body) {
  if (g_enable_tbb) tbb::parallel_for(range, body);
  else body(range);
}
}  // namespace IDW_LIO_F
