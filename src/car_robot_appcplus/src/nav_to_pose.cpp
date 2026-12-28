#include <chrono>
#include <memory>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class NavToPose : public rclcpp::Node
{
public:
    NavToPose() : Node("nav_to_pose")
    {
        // 声明参数
        const auto initialize_only = this->declare_parameter<bool>("initialize_only", false);
        this->declare_parameter<double>("initial_pose_x", initialize_only ? 0.0 : 2.0);
        this->declare_parameter<double>("initial_pose_y", initialize_only ? 0.0 : 1.0);
        this->declare_parameter<double>("initial_pose_yaw", 0.0);
        this->declare_parameter<double>("goal_x", 3.0);
        this->declare_parameter<double>("goal_y", 4.0);
        this->declare_parameter<double>("goal_yaw", 0.0);
        this->declare_parameter<int>("wait_time", 5);  // 增加到5秒
        
        // 创建初始位姿发布者（使用可靠的 QoS）
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
            .reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
        initial_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", qos);

        if (initialize_only) {
            set_initial_pose();
            republish_timer_ = this->create_wall_timer(
                1s, std::bind(&NavToPose::republish_initial_pose, this));
            timer_ = this->create_wall_timer(
                std::chrono::seconds(this->get_parameter("wait_time").as_int()),
                []() { rclcpp::shutdown(); });
            return;
        }
        
        // 创建 action client
        action_client_ = rclcpp_action::create_client<NavigateToPose>(
            this, "navigate_to_pose");
        
        RCLCPP_INFO(this->get_logger(), "等待 Nav2 action server...");
        
        // 等待 action server 可用
        if (!action_client_->wait_for_action_server(10s)) {
            RCLCPP_ERROR(this->get_logger(), "Action server 不可用！");
            return;
        }
        
        RCLCPP_INFO(this->get_logger(), "Nav2 action server 已连接");
        
        // 延迟一下再发布初始位姿，确保所有节点都启动
        RCLCPP_INFO(this->get_logger(), "等待2秒后发布初始位姿...");
        rclcpp::sleep_for(2s);
        
        // 设置初始位姿
        set_initial_pose();
        
        // 获取等待时间
        int wait_time = this->get_parameter("wait_time").as_int();
        RCLCPP_INFO(this->get_logger(), "等待 %d 秒让 AMCL 处理初始位姿...", wait_time);
        
        // 创建定时器，延迟发送导航目标
        timer_ = this->create_wall_timer(
            std::chrono::seconds(wait_time), 
            std::bind(&NavToPose::send_goal, this));
        
        // 创建一个定时器，在等待期间重复发布初始位姿
        republish_timer_ = this->create_wall_timer(
            1s, std::bind(&NavToPose::republish_initial_pose, this));
    }

private:
    void set_initial_pose()
    {
        // 获取参数
        double x = this->get_parameter("initial_pose_x").as_double();
        double y = this->get_parameter("initial_pose_y").as_double();
        double yaw = this->get_parameter("initial_pose_yaw").as_double();
        
        // 创建初始位姿消息
        current_initial_pose_ = geometry_msgs::msg::PoseWithCovarianceStamped();
        current_initial_pose_.header.frame_id = "map";
        current_initial_pose_.header.stamp = this->now();
        
        // 设置位置
        current_initial_pose_.pose.pose.position.x = x;
        current_initial_pose_.pose.pose.position.y = y;
        current_initial_pose_.pose.pose.position.z = 0.0;
        
        // 将 yaw 转换为四元数
        double cy = cos(yaw * 0.5);
        double sy = sin(yaw * 0.5);
        current_initial_pose_.pose.pose.orientation.x = 0.0;
        current_initial_pose_.pose.pose.orientation.y = 0.0;
        current_initial_pose_.pose.pose.orientation.z = sy;
        current_initial_pose_.pose.pose.orientation.w = cy;
        
        // 设置协方差矩阵（使用稍大的协方差，让 AMCL 更容易接受）
        current_initial_pose_.pose.covariance = {
            0.5, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.5, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.1
        };
        
        // 发布初始位姿
        RCLCPP_INFO(this->get_logger(), "发布初始位姿: (%.2f, %.2f, yaw=%.2f)", x, y, yaw);
        initial_pose_publisher_->publish(current_initial_pose_);
        RCLCPP_INFO(this->get_logger(), "初始位姿已发布");
    }
    
    void republish_initial_pose()
    {
        // 如果还没有发送目标，继续重新发布初始位姿
        if (!goal_sent_) {
            current_initial_pose_.header.stamp = this->now();
            initial_pose_publisher_->publish(current_initial_pose_);
            RCLCPP_INFO(this->get_logger(), "重新发布初始位姿...");
        }
    }
    
    void send_goal()
    {
        // 取消定时器
        timer_->cancel();
        if (republish_timer_) {
            republish_timer_->cancel();
        }
        
        goal_sent_ = true;
        
        // 获取目标参数
        double x = this->get_parameter("goal_x").as_double();
        double y = this->get_parameter("goal_y").as_double();
        double yaw = this->get_parameter("goal_yaw").as_double();
        
        // 创建目标消息
        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose.header.frame_id = "map";
        goal_msg.pose.header.stamp = this->now();
        goal_msg.pose.pose.position.x = x;
        goal_msg.pose.pose.position.y = y;
        goal_msg.pose.pose.position.z = 0.0;
        
        // 将 yaw 转换为四元数
        double cy = cos(yaw * 0.5);
        double sy = sin(yaw * 0.5);
        goal_msg.pose.pose.orientation.x = 0.0;
        goal_msg.pose.pose.orientation.y = 0.0;
        goal_msg.pose.pose.orientation.z = sy;
        goal_msg.pose.pose.orientation.w = cy;
        
        RCLCPP_INFO(this->get_logger(), "发送导航目标: (%.1f, %.1f, yaw=%.1f)", x, y, yaw);
        
        // 设置发送选项
        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        
        send_goal_options.goal_response_callback =
            std::bind(&NavToPose::goal_response_callback, this, std::placeholders::_1);
        
        send_goal_options.feedback_callback =
            std::bind(&NavToPose::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
        
        send_goal_options.result_callback =
            std::bind(&NavToPose::result_callback, this, std::placeholders::_1);
        
        // 发送目标
        action_client_->async_send_goal(goal_msg, send_goal_options);
    }
    
    void goal_response_callback(const GoalHandleNavigateToPose::SharedPtr & goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "目标被拒绝！");
            RCLCPP_ERROR(this->get_logger(), "正在重试...");
            
            // 重新发布初始位姿
            goal_sent_ = false;
            set_initial_pose();
            
            // 5秒后重试
            auto retry_timer = this->create_wall_timer(
                5s, [this]() {
                    send_goal();
                });
        } else {
            goal_handle_ = goal_handle;
            RCLCPP_INFO(this->get_logger(), "目标被接受，开始导航...");
        }
    }
    
    void feedback_callback(
        GoalHandleNavigateToPose::SharedPtr,
        const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
        RCLCPP_INFO(this->get_logger(), 
                   "剩余距离: %.2f m, 预计剩余时间: %.1f s",
                   feedback->distance_remaining,
                   feedback->estimated_time_remaining.sec + 
                   feedback->estimated_time_remaining.nanosec / 1e9);
    }
    
    void result_callback(const GoalHandleNavigateToPose::WrappedResult & result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "导航成功！");
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "导航失败（中止）！");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), "导航被取消！");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "未知结果！");
                break;
        }
        
        rclcpp::shutdown();
    }

    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
    GoalHandleNavigateToPose::SharedPtr goal_handle_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr republish_timer_;
    geometry_msgs::msg::PoseWithCovarianceStamped current_initial_pose_;
    bool goal_sent_ = false;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavToPose>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
