#pragma once
#include <array>
#include <cstdint>
#include <string>

namespace lekiwi {

constexpr int kArmCount = 6;
constexpr int kBaseCount = 3;
constexpr int kMotorCount = 9;
constexpr int kIkCount = 5;
constexpr double kResolution = 4096.0;
constexpr double kTwoPi = 6.283185307179586476925286766559;
constexpr double kTicksPerDeg = kResolution / 360.0;
constexpr double kDegPerTick = 360.0 / kResolution;

// Arm indices 0..4 are also IK joint indices 0..4; index 5 is gripper.
inline const std::array<std::string, kArmCount> kArmNames = {
    "arm_shoulder_pan", "arm_shoulder_lift", "arm_elbow_flex",
    "arm_wrist_flex", "arm_wrist_roll", "arm_gripper"};
inline const std::array<std::string, kBaseCount> kBaseNames = {
    "base_left_wheel", "base_back_wheel", "base_right_wheel"};
inline const std::array<std::string, kIkCount> kIkMotorNames = {
    "arm_shoulder_pan", "arm_shoulder_lift", "arm_elbow_flex",
    "arm_wrist_flex", "arm_wrist_roll"};

// Motor IDs: arm 1..6 (index+1), base 7..9 (index+7).
inline constexpr int armId(int idx) { return idx + 1; }
inline constexpr int baseId(int idx) { return idx + 7; }

using ArmArr = std::array<double, kArmCount>;
using ArmIntArr = std::array<int, kArmCount>;
using BaseIntArr = std::array<int, kBaseCount>;
using QArr = std::array<double, kIkCount>;
using Vec3 = std::array<double, 3>;

enum class SpeedLevel { Low = 0, Medium = 1, High = 2 };

struct SpeedProfile {
  double lin;   // m/s
  double ang;   // deg/s
  SpeedLevel level;
  const char* name;
};

inline constexpr SpeedProfile kProfiles[3] = {
    {0.08, 25.0, SpeedLevel::Low, "low"},
    {0.15, 45.0, SpeedLevel::Medium, "medium"},
    {0.25, 70.0, SpeedLevel::High, "high"},
};

// Manual single-joint slider ranges around origin in +/- degrees.
inline constexpr double kManualSpanDeg[5] = {90.0, 50.0, 55.0, 60.0, 120.0};

}  // namespace lekiwi
