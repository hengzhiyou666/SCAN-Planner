#ifndef PLAN_MANAGE_AVOIDANCE_SMOOTHNESS_H_
#define PLAN_MANAGE_AVOIDANCE_SMOOTHNESS_H_

#include <algorithm>
#include <array>

namespace codegroup_scanplanner
{

struct AvoidanceSmoothnessProfile
{
  int requested_level{9};
  int effective_level{9};
  double smoothness_multiplier{1.0};
  double reference_multiplier{1.0};
  double deviation_multiplier{1.0};
  double transition_extension{0.0};
  bool legacy_two_point_mode{false};
};

inline AvoidanceSmoothnessProfile avoidanceSmoothnessProfileForLevel(
    const int requested_level)
{
  struct OrderedReferenceProfile
  {
    double smoothness_multiplier;
    double reference_multiplier;
    double deviation_multiplier;
    double transition_extension;
  };

  static constexpr std::array<OrderedReferenceProfile, 10> kProfiles{{
      {0.50, 8.00, 0.20, 0.00},
      {0.55, 6.00, 0.30, 0.00},
      {0.65, 4.00, 0.45, 0.00},
      {0.75, 2.50, 0.60, 0.00},
      {0.88, 1.50, 0.80, 0.00},
      {1.00, 1.00, 1.00, 0.00},
      {1.20, 0.70, 1.50, 0.15},
      {1.45, 0.45, 2.00, 0.30},
      {1.70, 0.28, 2.50, 0.45},
      {2.00, 0.18, 3.00, 0.60},
  }};

  AvoidanceSmoothnessProfile result;
  result.requested_level = requested_level;
  result.effective_level = std::clamp(requested_level, 0, 10);
  if (result.effective_level == 10)
  {
    result.legacy_two_point_mode = true;
    result.smoothness_multiplier = 1.0;
    result.reference_multiplier = 0.0;
    result.deviation_multiplier = 1.0;
    result.transition_extension = 0.0;
    return result;
  }

  const auto &profile = kProfiles[static_cast<std::size_t>(result.effective_level)];
  result.smoothness_multiplier = profile.smoothness_multiplier;
  result.reference_multiplier = profile.reference_multiplier;
  result.deviation_multiplier = profile.deviation_multiplier;
  result.transition_extension = profile.transition_extension;
  return result;
}

inline const char *avoidanceSmoothnessModeName(
    const AvoidanceSmoothnessProfile &profile)
{
  return profile.legacy_two_point_mode ? "LEGACY_TWO_POINT"
                                       : "ORDERED_REFERENCE";
}

}  // namespace codegroup_scanplanner

#endif  // PLAN_MANAGE_AVOIDANCE_SMOOTHNESS_H_
