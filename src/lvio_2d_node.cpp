#include "trajectory/dispatch.h"
#include "trajectory/trajectory.h"
#include "utilies/params.h"
#include "utilies/visualization.h"

#include <image_transport/image_transport.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <functional>
#include <memory>
#include <string>

class LvioRuntime
{
public:
    explicit LvioRuntime(const rclcpp::Node::SharedPtr &node)
        : node_(node), visualization_(lvio_2d::visualization::create(node)), trajectory_(),
          sensor_queues_(&trajectory_, node->get_logger())
    {
        const auto sensor_qos = rclcpp::SensorDataQoS(rclcpp::KeepLast(1000));
        laser_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
            PARAM(laser_topic), sensor_qos,
            std::bind(&LvioRuntime::laser_callback, this, std::placeholders::_1));
        imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
            PARAM(imu_topic), sensor_qos,
            std::bind(&LvioRuntime::imu_callback, this, std::placeholders::_1));
        wheel_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            PARAM(wheel_odom_topic), sensor_qos,
            std::bind(&LvioRuntime::wheel_odom_callback, this, std::placeholders::_1));

        const auto image_qos = rclcpp::SensorDataQoS(rclcpp::KeepLast(1));
        camera_sub_ = image_transport::create_subscription(
            node_.get(), PARAM(camera_topic),
            std::bind(&LvioRuntime::image_callback, this, std::placeholders::_1), "raw",
            image_qos.get_rmw_qos_profile());
    }

private:
    void laser_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr &msg)
    {
        if (PARAM(enable_laser))
            sensor_queues_.add_laser_msg(msg);
    }

    void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr &msg)
    {
        sensor_queues_.add_imu_msg(msg);
    }

    void wheel_odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
    {
        sensor_queues_.add_wheel_odom_msg(msg);
    }

    void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr &msg)
    {
        if (PARAM(enable_camera))
            sensor_queues_.add_camera_msg(msg);
    }

    rclcpp::Node::SharedPtr node_;
    lvio_2d::visualization::ptr visualization_;
    lvio_2d::trajectory trajectory_;
    lvio_2d::dispatch_queue sensor_queues_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
    image_transport::Subscriber camera_sub_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("lvio_2d_node");

    try
    {
        const std::string config_file = node->declare_parameter<std::string>("config_file", "");
        lvio_2d::param::manager::initialize(config_file, node->get_logger());
        {
            LvioRuntime runtime(node);
            RCLCPP_INFO(node->get_logger(), "lvio_2d is running");
            rclcpp::spin(node);
        }
    }
    catch (const std::exception &e)
    {
        RCLCPP_FATAL(node->get_logger(), "lvio_2d startup/runtime failure: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}
