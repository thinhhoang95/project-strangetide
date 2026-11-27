#pragma once

// Human-readable and machine-readable views of trajectories and solves.

#include <string>

#include "strangetide/optimizer.hpp"

namespace strangetide {

std::string describe_profile(const ProfileParams& p, const Problem& problem);
std::string trajectory_summary(const Trajectory& t);
// Signed margin of every constraint, violations first.
std::string margin_report(const Trajectory& t, bool only_violations = false);
std::string crossing_report(const Trajectory& t);
// The VNAV path flown to the end (path mode): markers, segments with their
// barometric and geometric angles, restrictions and builder notes.
std::string vertical_path_report(const Trajectory& t);
std::string optimization_report(const OptimizationResult& r, const Problem& problem);

bool write_samples_csv(const Trajectory& t, const std::string& path);
std::string trajectory_json(const Trajectory& t, const ProfileParams& profile, const Problem& problem);
bool write_text(const std::string& path, const std::string& text);

}  // namespace strangetide
