#include "hal/robot_profile_loader.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

namespace teleop::hal
{
namespace
{

std::string trim(const std::string & s)
{
  std::size_t start = 0U;
  while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start])) != 0) {
    ++start;
  }
  std::size_t end = s.size();
  while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1U])) != 0) {
    --end;
  }
  return s.substr(start, end - start);
}

std::string strip_quotes(std::string s)
{
  s = trim(s);
  if (s.size() >= 2U &&
    ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\'')))
  {
    return s.substr(1U, s.size() - 2U);
  }
  return s;
}

std::string strip_inline_comment(const std::string & line)
{
  bool in_single = false;
  bool in_double = false;
  for (std::size_t i = 0U; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '\'' && !in_double) {
      in_single = !in_single;
    } else if (c == '"' && !in_single) {
      in_double = !in_double;
    } else if (c == '#' && !in_single && !in_double) {
      return line.substr(0U, i);
    }
  }
  return line;
}

bool parse_bool(const std::string & raw, bool & out)
{
  std::string v = strip_quotes(raw);
  std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (v == "true" || v == "1" || v == "yes" || v == "on") {
    out = true;
    return true;
  }
  if (v == "false" || v == "0" || v == "no" || v == "off") {
    out = false;
    return true;
  }
  return false;
}

bool parse_double_list(const std::string & raw, std::vector<double> & out)
{
  out.clear();
  std::string cleaned = strip_quotes(raw);
  for (char & c : cleaned) {
    if (c == '[' || c == ']' || c == ',') {
      c = ' ';
    }
  }
  std::istringstream iss(cleaned);
  double val = 0.0;
  while (iss >> val) {
    if (!std::isfinite(val)) {
      return false;
    }
    out.push_back(val);
  }
  if (!iss.eof()) {
    return false;
  }
  return !out.empty();
}

bool parse_strict_double(const std::string & raw, double & out)
{
  const std::string s = trim(raw);
  if (s.empty()) {
    return false;
  }
  std::size_t pos = 0U;
  const double v = std::stod(s, &pos);
  if (pos != s.size() || !std::isfinite(v)) {
    return false;
  }
  out = v;
  return true;
}

bool parse_strict_int(const std::string & raw, int & out)
{
  const std::string s = trim(raw);
  if (s.empty()) {
    return false;
  }
  std::size_t pos = 0U;
  const int v = std::stoi(s, &pos);
  if (pos != s.size()) {
    return false;
  }
  out = v;
  return true;
}

bool parse_strict_index(const std::string & raw, std::size_t & out)
{
  const std::string s = trim(raw);
  if (s.empty() || s.front() == '-') {
    return false;
  }
  std::size_t pos = 0U;
  const unsigned long v = std::stoul(s, &pos);
  if (pos != s.size()) {
    return false;
  }
  out = static_cast<std::size_t>(v);
  return true;
}

template<std::size_t N>
bool assign_array(const std::string & raw, std::array<double, N> & dst, std::size_t expected_min = N)
{
  std::vector<double> vals;
  if (!parse_double_list(raw, vals) || vals.size() < expected_min || vals.size() > N) {
    return false;
  }
  dst.fill(0.0);
  for (std::size_t i = 0U; i < vals.size(); ++i) {
    dst[i] = vals[i];
  }
  return true;
}

}  // namespace

bool parse_robot_config_string(
  const std::string & content,
  RobotConfigFile & out_cfg,
  std::string & out_error)
{
  out_cfg = RobotConfigFile{};
  out_error.clear();

  std::istringstream stream(content);
  std::string line;
  std::size_t line_no = 0U;

  while (std::getline(stream, line)) {
    ++line_no;
    const std::string clean = trim(strip_inline_comment(line));
    if (clean.empty()) {
      continue;
    }

    std::size_t sep = clean.find('=');
    if (sep == std::string::npos) {
      sep = clean.find(':');
    }
    if (sep == std::string::npos) {
      out_error = "Line " + std::to_string(line_no) + ": expected key=value or key: value";
      return false;
    }

    const std::string key = trim(clean.substr(0U, sep));
    const std::string val = strip_quotes(clean.substr(sep + 1U));
    if (key.empty()) {
      out_error = "Line " + std::to_string(line_no) + ": empty key";
      return false;
    }

    try {
      if (key == "driver") {
        out_cfg.driver_name = val;
      } else if (key.rfind("driver.", 0U) == 0U) {
        out_cfg.driver_params[key.substr(7U)] = val;
      } else if (key == "robot.preset") {
        if (val == "generic_7dof") {
          out_cfg.profile = make_generic_seven_dof_profile();
          out_cfg.has_profile = true;
        } else if (val == "generic_6dof") {
          out_cfg.profile = make_generic_six_dof_profile();
          out_cfg.has_profile = true;
        } else {
          out_error = "Line " + std::to_string(line_no) + ": unknown preset '" + val + "'";
          return false;
        }
      } else if (key == "robot.name") {
        out_cfg.profile.name = val;
        out_cfg.has_profile = true;
      } else if (key == "robot.dof") {
        std::size_t d = 0U;
        if (!parse_strict_index(val, d) || d == 0U || d > kMaxJoints) {
          out_error = "Line " + std::to_string(line_no) + ": dof must be in [1, " +
            std::to_string(kMaxJoints) + "]";
          return false;
        }
        out_cfg.profile.dof = d;
        out_cfg.profile.limits.dof = d;
        out_cfg.has_profile = true;
      } else if (key == "robot.rate_hz") {
        int rate = 0;
        if (!parse_strict_int(val, rate) || rate <= 0 || rate > 10000) {
          out_error = "Line " + std::to_string(line_no) + ": robot.rate_hz must be in [1, 10000]";
          return false;
        }
        out_cfg.profile.capabilities.preferred_rate_hz = rate;
        out_cfg.has_profile = true;
      } else if (key == "robot.ready_pose") {
        if (!assign_array(val, out_cfg.profile.ready_pose, 1U)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid ready_pose";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "limits.q_min") {
        if (!assign_array(val, out_cfg.profile.limits.q_min, 1U)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid limits.q_min";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "limits.q_max") {
        if (!assign_array(val, out_cfg.profile.limits.q_max, 1U)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid limits.q_max";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "limits.dq_max") {
        if (!assign_array(val, out_cfg.profile.limits.dq_max, 1U)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid limits.dq_max";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "limits.ddq_max") {
        if (!assign_array(val, out_cfg.profile.limits.ddq_max, 1U)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid limits.ddq_max";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "limits.dddq_max") {
        if (!assign_array(val, out_cfg.profile.limits.dddq_max, 1U)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid limits.dddq_max";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "ee_offset.xyz") {
        if (!assign_array(val, out_cfg.profile.ee_offset.xyz)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid ee_offset.xyz";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "ee_offset.rpy") {
        if (!assign_array(val, out_cfg.profile.ee_offset.rpy)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid ee_offset.rpy";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "base_mount.xyz") {
        if (!assign_array(val, out_cfg.profile.base_mount.xyz)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid base_mount.xyz";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "base_mount.rpy") {
        if (!assign_array(val, out_cfg.profile.base_mount.rpy)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid base_mount.rpy";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "workspace.min") {
        if (!assign_array(val, out_cfg.profile.workspace.min_bound)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid workspace.min";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "workspace.max") {
        if (!assign_array(val, out_cfg.profile.workspace.max_bound)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid workspace.max";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "workspace.table_z") {
        if (!parse_strict_double(val, out_cfg.profile.workspace.virtual_table_z)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid workspace.table_z";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "workspace.max_reach") {
        if (!parse_strict_double(val, out_cfg.profile.workspace.max_reach_radius)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid workspace.max_reach";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "workspace.shoulder_origin") {
        if (!assign_array(val, out_cfg.profile.workspace.shoulder_origin)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid workspace.shoulder_origin";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "workspace.max_linear_speed") {
        if (!parse_strict_double(val, out_cfg.profile.workspace.max_linear_speed)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid workspace.max_linear_speed";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key == "workspace.max_angular_speed") {
        if (!parse_strict_double(val, out_cfg.profile.workspace.max_angular_speed)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid workspace.max_angular_speed";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key.rfind("capabilities.", 0U) == 0U) {
        bool b = false;
        if (!parse_bool(val, b)) {
          out_error = "Line " + std::to_string(line_no) + ": invalid boolean for " + key;
          return false;
        }
        const std::string cap = key.substr(13U);
        if (cap == "joint_position") out_cfg.profile.capabilities.supports_joint_position = b;
        else if (cap == "joint_velocity") out_cfg.profile.capabilities.supports_joint_velocity = b;
        else if (cap == "joint_torque") out_cfg.profile.capabilities.supports_joint_torque = b;
        else if (cap == "cartesian_pose") out_cfg.profile.capabilities.supports_cartesian_pose = b;
        else if (cap == "cartesian_twist") out_cfg.profile.capabilities.supports_cartesian_twist = b;
        else if (cap == "fault_recovery") out_cfg.profile.capabilities.has_fault_recovery = b;
        else if (cap == "callback_driven") out_cfg.profile.capabilities.is_callback_driven = b;
        else {
          out_error = "Line " + std::to_string(line_no) + ": unknown capability '" + cap + "'";
          return false;
        }
        out_cfg.has_profile = true;
      } else if (key.rfind("chain.", 0U) == 0U) {
        const std::size_t dot2 = key.find('.', 6U);
        if (dot2 == std::string::npos) {
          out_error = "Line " + std::to_string(line_no) + ": expected chain.<idx>.<field>";
          return false;
        }
        std::size_t idx = 0U;
        if (!parse_strict_index(key.substr(6U, dot2 - 6U), idx) || idx >= kMaxJoints) {
          out_error = "Line " + std::to_string(line_no) + ": chain index out of bounds";
          return false;
        }
        const std::string field = key.substr(dot2 + 1U);
        if (field == "xyz") {
          if (!assign_array(val, out_cfg.profile.chain[idx].xyz)) {
            out_error = "Line " + std::to_string(line_no) + ": invalid chain xyz";
            return false;
          }
        } else if (field == "rpy") {
          if (!assign_array(val, out_cfg.profile.chain[idx].rpy)) {
            out_error = "Line " + std::to_string(line_no) + ": invalid chain rpy";
            return false;
          }
        } else if (field == "axis") {
          if (!assign_array(val, out_cfg.profile.chain[idx].axis)) {
            out_error = "Line " + std::to_string(line_no) + ": invalid chain axis";
            return false;
          }
        } else if (field == "prismatic") {
          bool b = false;
          if (!parse_bool(val, b)) {
            out_error = "Line " + std::to_string(line_no) + ": invalid prismatic boolean";
            return false;
          }
          out_cfg.profile.chain[idx].is_prismatic = b;
        } else {
          out_error = "Line " + std::to_string(line_no) + ": unknown chain field '" + field + "'";
          return false;
        }
        out_cfg.has_profile = true;
      } else {
        out_error = "Line " + std::to_string(line_no) + ": unknown config key '" + key + "'";
        return false;
      }
    } catch (const std::exception & e) {
      out_error = "Line " + std::to_string(line_no) + ": parse error (" + e.what() + ")";
      return false;
    }
  }

  if (out_cfg.has_profile) {
    for (std::size_t i = 0U; i < out_cfg.profile.dof; ++i) {
      if (out_cfg.profile.limits.q_min[i] > out_cfg.profile.limits.q_max[i]) {
        out_error = "Invalid limits: q_min > q_max for joint " + std::to_string(i);
        return false;
      }
      if (out_cfg.profile.limits.dq_max[i] <= 0.0 ||
        out_cfg.profile.limits.ddq_max[i] <= 0.0 ||
        out_cfg.profile.limits.dddq_max[i] <= 0.0)
      {
        out_error = "Invalid limits: velocity/accel/jerk limits must be > 0 for joint " +
          std::to_string(i);
        return false;
      }
    }
    for (std::size_t k = 0U; k < 3U; ++k) {
      if (out_cfg.profile.workspace.min_bound[k] > out_cfg.profile.workspace.max_bound[k]) {
        out_error = "Invalid workspace bounds: workspace.min > workspace.max";
        return false;
      }
    }
    if (out_cfg.profile.workspace.max_reach_radius <= 0.0 ||
      out_cfg.profile.workspace.max_linear_speed <= 0.0 ||
      out_cfg.profile.workspace.max_angular_speed <= 0.0)
    {
      out_error = "Invalid workspace bounds: max_reach and speed limits must be > 0";
      return false;
    }
  }

  return true;
}

bool load_robot_config_file(
  const std::string & path,
  RobotConfigFile & out_cfg,
  std::string & out_error)
{
  constexpr std::uintmax_t kMaxConfigBytes = 1024U * 1024U;
  std::error_code ec{};
  const auto fsize = std::filesystem::file_size(path, ec);
  if (!ec && fsize > kMaxConfigBytes) {
    out_error = "Robot config file exceeds 1 MiB limit: " + path;
    return false;
  }
  std::ifstream f(path);
  if (!f.is_open()) {
    out_error = "Cannot open robot config file: " + path;
    return false;
  }
  std::ostringstream ss;
  ss << f.rdbuf();
  return parse_robot_config_string(ss.str(), out_cfg, out_error);
}

}  // namespace teleop::hal
