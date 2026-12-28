#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/utils.h"

using namespace std::chrono_literals;

class TFListener : public rclcpp::Node
{
public:
    TFListener() : Node("tf2_listener")
    {
        // 创建 TF buffer 和 listener
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        
        // 创建定时器，每秒查询一次
        timer_ = this->create_wall_timer(
            1s, std::bind(&TFListener::get_transform, this));
        
        RCLCPP_INFO(this->get_logger(), "TF Listener node started");
    }

private:
    void get_transform()
    {
        try {
            // 查询地图坐标系下的底盘位姿
            geometry_msgs::msg::TransformStamped transform_stamped = 
                tf_buffer_->lookupTransform(
                    "map",                    // 目标坐标系
                    "base_footprint",         // 源坐标系
                    tf2::TimePointZero,       // 查询时间点（获取最新的变换）
                    tf2::durationFromSec(1.0) // 超时时间
                );
            
            // 获取平移信息
            auto translation = transform_stamped.transform.translation;
            
            // 获取旋转四元数
            auto rotation = transform_stamped.transform.rotation;
            
            // 将四元数转换为欧拉角（roll, pitch, yaw）
            tf2::Quaternion q(
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w
            );
            
            double roll, pitch, yaw;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            
            // 打印平移和旋转信息
            RCLCPP_INFO(
                this->get_logger(),
                "平移: x=%.3f, y=%.3f, z=%.3f | "
                "旋转四元数: x=%.3f, y=%.3f, z=%.3f, w=%.3f | "
                "旋转欧拉角: roll=%.3f, pitch=%.3f, yaw=%.3f",
                translation.x, translation.y, translation.z,
                rotation.x, rotation.y, rotation.z, rotation.w,
                roll, pitch, yaw
            );
            
        } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN(
                this->get_logger(),
                "不能够获取坐标变换，原因: %s",
                ex.what()
            );
        }
    }

    // TF2 相关成员变量
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TFListener>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
