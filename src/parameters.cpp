#include "parameters.h"

bool is_first_frame = true;

double lidar_end_time = 0.0;
double first_lidar_time = 0.0;
double time_con = 0.0;

double last_timestamp_lidar = -1.0;
double last_timestamp_imu = -1.0;

int pcd_index = 0;

std::string lid_topic;
std::string imu_topic;
bool reliable_qos = true;

bool prop_at_freq_of_imu;
bool check_satu;
bool con_frame;
bool cut_frame;

bool use_imu_as_input;
bool space_down_sample;
bool publish_odometry_without_downsample;

int init_map_size;
int con_frame_num;

double match_s;
double satu_acc;
double satu_gyro;
double cut_frame_time_interval;

float plane_thr;

double filter_size_surf_min;
double filter_size_map_min;
double fov_deg;

double cube_len;
float DET_RANGE;

bool imu_en;
bool gravity_align;
bool non_station_start;

double imu_time_inte;

double laser_point_cov;
double acc_norm;

double vel_cov;
double acc_cov_input;
double gyr_cov_input;

double gyr_cov_output;
double acc_cov_output;
double b_gyr_cov;
double b_acc_cov;

double imu_meas_acc_cov;
double imu_meas_omg_cov;

int lidar_type;
int pcd_save_interval;

std::vector<double> gravity_init;
std::vector<double> gravity;

std::vector<double> extrinT;
std::vector<double> extrinR;

bool runtime_pos_log;
bool pcd_save_en;
bool path_en;
bool extrinsic_est_en = true;

bool scan_pub_en;
bool scan_body_pub_en;

std::string odom_frame;
std::string body_frame;
std::string cloud_body_frame;

shared_ptr<Preprocess> p_pre;
double time_lag_imu_to_lidar = 0.0;

namespace
{
// ROS 1 parameters were loosely typed, and the configs rely on it (e.g. "satu_gyro: 35" for a
// double). ROS 2 parameters are strictly typed, so convert between the numeric types here.
bool convert_param(const rclcpp::Parameter &p, bool &out)
{
  switch (p.get_type())
  {
    case rclcpp::ParameterType::PARAMETER_BOOL: out = p.as_bool(); return true;
    case rclcpp::ParameterType::PARAMETER_INTEGER: out = p.as_int() != 0; return true;
    default: return false;
  }
}

bool convert_param(const rclcpp::Parameter &p, int &out)
{
  switch (p.get_type())
  {
    case rclcpp::ParameterType::PARAMETER_INTEGER: out = static_cast<int>(p.as_int()); return true;
    case rclcpp::ParameterType::PARAMETER_BOOL: out = p.as_bool() ? 1 : 0; return true;
    case rclcpp::ParameterType::PARAMETER_DOUBLE: out = static_cast<int>(p.as_double()); return true;
    default: return false;
  }
}

bool convert_param(const rclcpp::Parameter &p, double &out)
{
  switch (p.get_type())
  {
    case rclcpp::ParameterType::PARAMETER_DOUBLE: out = p.as_double(); return true;
    case rclcpp::ParameterType::PARAMETER_INTEGER: out = static_cast<double>(p.as_int()); return true;
    default: return false;
  }
}

bool convert_param(const rclcpp::Parameter &p, float &out)
{
  double value;
  if (!convert_param(p, value)) return false;
  out = static_cast<float>(value);
  return true;
}

bool convert_param(const rclcpp::Parameter &p, std::string &out)
{
  if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING) return false;
  out = p.as_string();
  return true;
}

bool convert_param(const rclcpp::Parameter &p, std::vector<double> &out)
{
  switch (p.get_type())
  {
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
      out = p.as_double_array();
      return true;
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
    {
      const auto values = p.as_integer_array();
      out.assign(values.begin(), values.end());
      return true;
    }
    default:
      return false;
  }
}

// Equivalent of ros::NodeHandle::param(): take the value given in the config or launch file
// (the node declares its parameters from those overrides), otherwise the default.
template <typename T, typename D>
void get_param(const rclcpp::Node::SharedPtr &node, const std::string &name, T &out, const D &default_value)
{
  out = default_value;
  rclcpp::Parameter p;
  if (node->get_parameter(name, p) && p.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET)
  {
    if (!convert_param(p, out))
    {
      out = default_value;
      RCLCPP_WARN(node->get_logger(), "Parameter '%s' has the wrong type (%s), using the default value",
                  name.c_str(), p.get_type_name().c_str());
    }
    return;
  }
  if (!node->has_parameter(name))
  {
    node->declare_parameter(name, rclcpp::ParameterValue(out));
  }
}

void check_size(const rclcpp::Node::SharedPtr &node, const std::string &name, const std::vector<double> &value, size_t size)
{
  if (value.size() != size)
  {
    RCLCPP_FATAL(node->get_logger(), "Parameter '%s' must have %zu elements, but has %zu. Was a config file loaded?",
                 name.c_str(), size, value.size());
    throw std::runtime_error("invalid parameter " + name);
  }
}
}  // namespace

void readParameters(const rclcpp::Node::SharedPtr &nh)
{
  p_pre.reset(new Preprocess());
  get_param(nh, "prop_at_freq_of_imu", prop_at_freq_of_imu, true);
  get_param(nh, "use_imu_as_input", use_imu_as_input, true);
  get_param(nh, "check_satu", check_satu, true);
  get_param(nh, "init_map_size", init_map_size, 100);
  get_param(nh, "space_down_sample", space_down_sample, true);
  get_param(nh, "mapping.satu_acc", satu_acc, 3.0);
  get_param(nh, "mapping.satu_gyro", satu_gyro, 35.0);
  get_param(nh, "mapping.acc_norm", acc_norm, 1.0);
  get_param(nh, "mapping.plane_thr", plane_thr, 0.05f);
  get_param(nh, "point_filter_num", p_pre->point_filter_num, 2);
  get_param(nh, "common.lid_topic", lid_topic, "/livox/lidar");
  get_param(nh, "common.imu_topic", imu_topic, "/livox/imu");
  get_param(nh, "common.con_frame", con_frame, false);
  get_param(nh, "common.con_frame_num", con_frame_num, 1);
  get_param(nh, "common.cut_frame", cut_frame, false);
  get_param(nh, "common.cut_frame_time_interval", cut_frame_time_interval, 0.1);
  get_param(nh, "common.time_lag_imu_to_lidar", time_lag_imu_to_lidar, 0.0);
  get_param(nh, "filter_size_surf", filter_size_surf_min, 0.5);
  get_param(nh, "filter_size_map", filter_size_map_min, 0.5);
  get_param(nh, "cube_side_length", cube_len, 200);
  get_param(nh, "mapping.det_range", DET_RANGE, 300.f);
  get_param(nh, "mapping.fov_degree", fov_deg, 180);
  get_param(nh, "mapping.imu_en", imu_en, true);
  get_param(nh, "mapping.start_in_aggressive_motion", non_station_start, false);
  get_param(nh, "mapping.extrinsic_est_en", extrinsic_est_en, true);
  get_param(nh, "mapping.imu_time_inte", imu_time_inte, 0.005);
  get_param(nh, "mapping.lidar_meas_cov", laser_point_cov, 0.1);
  get_param(nh, "mapping.acc_cov_input", acc_cov_input, 0.1);
  get_param(nh, "mapping.vel_cov", vel_cov, 20);
  get_param(nh, "mapping.gyr_cov_input", gyr_cov_input, 0.1);
  get_param(nh, "mapping.gyr_cov_output", gyr_cov_output, 0.1);
  get_param(nh, "mapping.acc_cov_output", acc_cov_output, 0.1);
  get_param(nh, "mapping.b_gyr_cov", b_gyr_cov, 0.0001);
  get_param(nh, "mapping.b_acc_cov", b_acc_cov, 0.0001);
  get_param(nh, "mapping.imu_meas_acc_cov", imu_meas_acc_cov, 0.1);
  get_param(nh, "mapping.imu_meas_omg_cov", imu_meas_omg_cov, 0.1);
  get_param(nh, "preprocess.blind", p_pre->blind, 1.0);
  get_param(nh, "preprocess.lidar_type", lidar_type, 1);
  get_param(nh, "preprocess.scan_line", p_pre->N_SCANS, 16);
  get_param(nh, "preprocess.scan_rate", p_pre->SCAN_RATE, 10);
  get_param(nh, "preprocess.timestamp_unit", p_pre->time_unit, 1);
  get_param(nh, "mapping.match_s", match_s, 81);
  get_param(nh, "mapping.gravity_align", gravity_align, true);
  get_param(nh, "mapping.gravity", gravity, std::vector<double>());
  get_param(nh, "mapping.gravity_init", gravity_init, std::vector<double>());
  get_param(nh, "mapping.extrinsic_T", extrinT, std::vector<double>());
  get_param(nh, "mapping.extrinsic_R", extrinR, std::vector<double>());
  get_param(nh, "odometry.publish_odometry_without_downsample", publish_odometry_without_downsample, false);
  get_param(nh, "publish.path_en", path_en, true);
  get_param(nh, "publish.scan_publish_en", scan_pub_en, true);
  get_param(nh, "publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
  get_param(nh, "publish.odom_frame", odom_frame, "camera_init");
  get_param(nh, "publish.body_frame", body_frame, "aft_mapped");
  get_param(nh, "publish.cloud_body_frame", cloud_body_frame, "body");
  get_param(nh, "runtime_pos_log_enable", runtime_pos_log, false);
  get_param(nh, "pcd_save.pcd_save_en", pcd_save_en, false);
  get_param(nh, "pcd_save.interval", pcd_save_interval, -1);
  get_param(nh, "common.reliable_qos", reliable_qos, true);

  check_size(nh, "mapping.gravity", gravity, 3);
  check_size(nh, "mapping.gravity_init", gravity_init, 3);
  check_size(nh, "mapping.extrinsic_T", extrinT, 3);
  check_size(nh, "mapping.extrinsic_R", extrinR, 9);
}
