#include "utilies/params.h"
#include "utilies/common.h"

#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include <sstream>
#include <stdexcept>

namespace
{
template <typename T>
T read_scalar(const YAML::Node &root, const std::string &key)
{
    const YAML::Node value = root[key];
    if (!value || value.IsNull())
        throw std::runtime_error("Missing required key '" + key + "'");
    if (!value.IsScalar())
        throw std::runtime_error("Key '" + key + "' must be a scalar");
    try
    {
        return value.as<T>();
    }
    catch (const YAML::Exception &e)
    {
        throw std::runtime_error("Invalid scalar value for key '" + key + "': " + e.what());
    }
}

template <std::size_t N>
Eigen::Matrix<double, N, 1> read_vector(const YAML::Node &root, const std::string &key)
{
    const YAML::Node value = root[key];
    if (!value || value.IsNull())
        throw std::runtime_error("Missing required key '" + key + "'");
    if (!value.IsSequence())
        throw std::runtime_error("Key '" + key + "' must be a sequence of length " + std::to_string(N));
    if (value.size() != N)
        throw std::runtime_error("Key '" + key + "' has length " + std::to_string(value.size()) +
                                 "; expected " + std::to_string(N));

    Eigen::Matrix<double, N, 1> result;
    for (std::size_t i = 0; i < N; ++i)
    {
        try
        {
            result(static_cast<Eigen::Index>(i)) = value[i].as<double>();
        }
        catch (const YAML::Exception &e)
        {
            throw std::runtime_error("Invalid numeric element in key '" + key + "' at index " +
                                     std::to_string(i) + ": " + e.what());
        }
    }
    return result;
}

template <std::size_t N>
Eigen::Matrix<double, N, N> read_matrix(const YAML::Node &root, const std::string &key)
{
    const auto values = read_vector<N * N>(root, key);
    Eigen::Matrix<double, N, N> result;
    for (std::size_t row = 0; row < N; ++row)
        for (std::size_t col = 0; col < N; ++col)
            result(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) =
                values(static_cast<Eigen::Index>(row * N + col));
    return result;
}

Eigen::Isometry3d read_transform(const YAML::Node &root, const std::string &key)
{
    const auto values = read_vector<16>(root, key);
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    for (std::size_t row = 0; row < 4; ++row)
        for (std::size_t col = 0; col < 4; ++col)
            result.matrix()(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) =
                values(static_cast<Eigen::Index>(row * 4 + col));
    lie::normalize_tf(result);
    return result;
}

lvio_2d::param::manager::ptr &manager_storage()
{
    static lvio_2d::param::manager::ptr instance;
    return instance;
}
} // namespace

namespace lvio_2d::param
{
manager::ptr manager::get_param_manager()
{
    auto &instance = manager_storage();
    if (!instance)
        throw std::logic_error("lvio_2d parameters were accessed before initialization");
    return instance;
}

void manager::initialize(const std::string &config_file, const rclcpp::Logger &logger)
{
    if (config_file.empty())
        throw std::runtime_error("Parameter 'config_file' must not be empty");
    auto &instance = manager_storage();
    instance = manager::ptr(new manager(config_file));
    RCLCPP_INFO(logger, "Loaded and validated configuration: %s", config_file.c_str());
}

manager::manager(const std::string &config_file)
{
    YAML::Node root;
    try
    {
        root = YAML::LoadFile(config_file);
    }
    catch (const YAML::Exception &e)
    {
        throw std::runtime_error("Unable to load config_file '" + config_file + "': " + e.what());
    }
    if (!root.IsMap())
        throw std::runtime_error("Config file root must be a YAML mapping: " + config_file);

    wheel_odom_topic = read_scalar<std::string>(root, "wheel_odom_topic");
    laser_topic = read_scalar<std::string>(root, "laser_topic");
    imu_topic = read_scalar<std::string>(root, "imu_topic");
    camera_topic = read_scalar<std::string>(root, "camera_topic");
    g = read_scalar<double>(root, "g");

    manifold_p_sigma = read_scalar<double>(root, "manifold_p_sigma");
    manifold_q_sigma = read_scalar<double>(root, "manifold_q_sigma");

    T_imu_to_camera = read_transform(root, "T_imu_to_camera");
    T_imu_to_laser = read_transform(root, "T_imu_to_laser");
    T_imu_to_wheel = read_transform(root, "T_imu_to_wheel");

    imu_noise_acc_sigma = read_vector<3>(root, "imu_noise_acc_sigma");
    imu_bias_acc_sigma = read_vector<3>(root, "imu_bias_acc_sigma");
    imu_noise_gyro_sigma = read_vector<3>(root, "imu_noise_gyro_sigma");
    imu_bias_gyro_sigma = read_vector<3>(root, "imu_bias_gyro_sigma");
    wheel_sigma = read_vector<3>(root, "wheel_sigma");
    camera_sigma = read_vector<2>(root, "camera_sigma");

    max_feature_num = read_scalar<int>(root, "max_feature_num");
    slide_window_size = read_scalar<int>(root, "slide_window_size");
    p_motion_threshold = read_scalar<double>(root, "p_motion_threshold");
    q_motion_threshold = read_scalar<double>(root, "q_motion_threshold");

    w_laser_each_scan = read_scalar<double>(root, "w_laser_each_scan");
    h_laser_each_scan = read_scalar<double>(root, "h_laser_each_scan");
    laser_resolution = read_scalar<double>(root, "laser_resolution");
    line_continuous_threshold = read_scalar<double>(root, "line_continuous_threshold");
    line_max_tolerance_angle = read_scalar<double>(root, "line_max_tolerance_angle");
    line_min_len = read_scalar<double>(root, "line_min_len");
    line_max_dis = read_scalar<double>(root, "line_max_dis");
    line_to_line_sigma = read_scalar<double>(root, "line_to_line_sigma");

    enable_camera = read_scalar<bool>(root, "enable_camera");
    enable_laser = read_scalar<bool>(root, "enable_laser");
    enable_camera_vis = read_scalar<bool>(root, "enable_camera_vis");
    enable_laser_vis = read_scalar<bool>(root, "enable_laser_vis");
    max_camera_reproject_error = read_scalar<double>(root, "max_camera_reproject_error");
    max_camera_feature_dis = read_scalar<double>(root, "max_camera_feature_dis");
    camera_K = read_matrix<3>(root, "camera_K");
    feature_min_dis = read_scalar<double>(root, "feature_min_dis");
    FPS = read_scalar<int>(root, "FPS");

    key_frame_p_motion_threshold = read_scalar<double>(root, "key_frame_p_motion_threshold");
    key_frame_q_motion_threshold = read_scalar<double>(root, "key_frame_q_motion_threshold");
    a_res = read_scalar<double>(root, "a_res");
    d_res = read_scalar<double>(root, "d_res");
    submap_count = read_scalar<int>(root, "submap_count");
    laser_loop_min_match_threshold = read_scalar<int>(root, "laser_loop_min_match_threshold");
    loop_detect_min_interval = read_scalar<int>(root, "loop_detect_min_interval");
    output_dir = read_scalar<std::string>(root, "output_dir");
    output_tum = read_scalar<bool>(root, "output_tum");
    use_ground_p_factor = read_scalar<bool>(root, "use_ground_p_factor");
    use_ground_q_factor = read_scalar<bool>(root, "use_ground_q_factor");
    verify_loop_rate = read_scalar<double>(root, "verify_loop_rate");
    loop_max_dis = read_scalar<double>(root, "loop_max_dis");
    loop_edge_k = read_scalar<double>(root, "loop_edge_k");
    ref_motion_filter_p = read_scalar<double>(root, "ref_motion_filter_p");
    ref_motion_filter_q = read_scalar<double>(root, "ref_motion_filter_q");
    ref_n_accumulation = read_scalar<int>(root, "ref_n_accumulation");
    loop_max_tf_p = read_scalar<double>(root, "loop_max_tf_p");
    loop_max_tf_q = read_scalar<double>(root, "loop_max_tf_q");
    loop_sigma_p = read_vector<3>(root, "loop_sigma_p");
    loop_sigma_q = read_vector<3>(root, "loop_sigma_q");
    fast_mode = read_scalar<bool>(root, "fast_mode");

    if (!check_param())
        throw std::runtime_error("Configuration is invalid: enable_camera and enable_laser cannot both be false");
}

bool manager::check_param()
{
    if (!enable_laser)
        enable_laser_vis = false;
    if (!enable_camera)
        enable_camera_vis = false;
    if (!enable_camera && !enable_laser)
        return false;
    max_camera_reproject_error /= camera_K(0, 0);
    min_delta_t = 1.0 / static_cast<double>(FPS);
    return true;
}
} // namespace lvio_2d::param
