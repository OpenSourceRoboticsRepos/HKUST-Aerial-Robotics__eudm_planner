// Replication shim: eudm_planner.h includes "common/basics/ma_filter.h", a header of the
// HKUST-internal `common` package that is not part of the public EPSILON release. Nothing
// from it is used by eudm_planner; a minimal moving-average filter is provided for safety.
#ifndef _REPLICATION_COMMON_BASICS_MA_FILTER_H_
#define _REPLICATION_COMMON_BASICS_MA_FILTER_H_
#include <deque>
namespace common {
class MovingAverageFilter {
 public:
  explicit MovingAverageFilter(int window = 5) : window_(window) {}
  double Update(double v) {
    buf_.push_back(v);
    sum_ += v;
    if (static_cast<int>(buf_.size()) > window_) { sum_ -= buf_.front(); buf_.pop_front(); }
    return sum_ / buf_.size();
  }
 private:
  int window_;
  double sum_ = 0.0;
  std::deque<double> buf_;
};
}  // namespace common
#endif
