#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <plan_env/solve_budget.hpp>

namespace scan_planner {

// Owner-only, fixed-capacity completion storage. Finishing computation is not
// geometry adoption: the original budget and generation travel with the value.
template<class Result> struct CompletedOwnerSolve {
  Result result;
  SolveBudget::Ptr budget;
  std::uint64_t generation{0};
};

struct RetiredOwnerSolveFailure {
  std::uint64_t generation{0};
  std::string reason;
};

// A failed whole candidate has no executable prefix. At the next normal solve
// opportunity, choose a different intermediate endpoint and solve a whole new
// curve. Cycle back to nominal so a persistent obstacle can still be bypassed.
class CandidateCollisionHorizon {
public:
  void recordResult(std::uint64_t generation, const std::string& failure) {
    if (failure == "failed_final_collision") {
      advance(generation);
    } else {
      generation_ = generation;
      stage_ = 0;
    }
  }
  void advance(std::uint64_t generation) {
    if (generation != generation_) stage_ = 0;
    generation_ = generation;
    stage_ = (stage_ + 1) % 3;
  }
  bool shortened(std::uint64_t generation) const {
    return generation == generation_ && stage_ != 0;
  }
  double distance(double nominal, double remaining, double minimum) const {
    const double window = std::min(nominal, remaining);
    return std::min(nominal, std::max(minimum, std::ldexp(window, -stage_)));
  }
private:
  std::uint64_t generation_{0};
  int stage_{0};
};

enum class OwnerSolveCompletionDisposition { Discard, Failed, AwaitMap };

inline OwnerSolveCompletionDisposition ownerSolveCompletionDisposition(
    std::uint64_t generation, std::uint64_t current_generation, bool have_target,
    const SolveBudget::Ptr& budget, bool has_candidate) {
  if (generation != current_generation || !have_target || !budget ||
      budget->stop() == SolveBudget::Stop::Cancelled)
    return OwnerSolveCompletionDisposition::Discard;
  if (!budget->allowed() || !has_candidate)
    return OwnerSolveCompletionDisposition::Failed;
  return OwnerSolveCompletionDisposition::AwaitMap;
}

}  // namespace scan_planner
