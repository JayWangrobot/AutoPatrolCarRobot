#include <chrono>
#include <memory>
#include <string>
#include <cmath>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/action/follow_waypoints.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using FollowWaypoints = nav2_msgs::action::FollowWaypoints;
using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;
using GoalHandleFollowWaypoints = rclcpp_action::ClientGoalHandle<FollowWaypoints>;

class NavWaypoints : public rclcpp::Node
{
public:
    NavWaypoints() : Node("nav_waypoints")
    {
        // 声明参数
        this->declare_parameter<double>("initial_pose_x", 0.0);
        this->declare_parameter<double>("initial_pose_y", 0.0);
        this->declare_parameter<double>("initial_pose_yaw", 0.0);
        this->declare_parameter<int>("wait_time", 5);
        
        // 创建初始位姿发布者（使用可靠的 QoS）
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
            .reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
        initial_pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", qos);
        
        // 创建 FollowWaypoints action client
        waypoints_action_client_ = rclcpp_action::create_client<FollowWaypoints>(
            this, "follow_waypoints");
        
        RCLCPP_INFO(this->get_logger(), "等待 Nav2 FollowWaypoints action server...");
        
        // 等待 action server 可用
        if (!waypoints_action_client_->wait_for_action_server(10s)) {
            RCLCPP_ERROR(this->get_logger(), "FollowWaypoints action server 不可用！");
            return;
        }
        
        RCLCPP_INFO(this->get_logger(), "Nav2 FollowWaypoints action server 已连接");
        
        // 延迟一下再发布初始位姿，确保所有节点都启动
        RCLCPP_INFO(this->get_logger(), "等待2秒后发布初始位姿...");
        rclcpp::sleep_for(2s);
        
        // 设置初始位姿
        set_initial_pose();
        
        // 获取等待时间
        int wait_time = this->get_parameter("wait_time").as_int();
        RCLCPP_INFO(this->get_logger(), "等待 %d 秒让 AMCL 处理初始位姿...", wait_time);
        
        // 创建定时器，延迟发送路点导航目标
        timer_ = this->create_wall_timer(
            std::chrono::seconds(wait_time), 
            std::bind(&NavWaypoints::send_waypoints_goal, this));
        
        // 创建一个定时器，在等待期间重复发布初始位姿
        republish_timer_ = this->create_wall_timer(
            1s, std::bind(&NavWaypoints::republish_initial_pose, this));
        
        // 存储总路点数
        total_waypoints_ = 3;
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
        
        // 设置协方差矩阵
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
    
    void send_waypoints_goal()
    {
        // 取消定时器
        timer_->cancel();
        if (republish_timer_) {
            republish_timer_->cancel();
        }
        
        goal_sent_ = true;
        
        // 创建路点列表
        std::vector<geometry_msgs::msg::PoseStamped> waypoints;
        
        // 路点 1: (2.0, 1.0)
        geometry_msgs::msg::PoseStamped waypoint1;
        waypoint1.header.frame_id = "map";
        waypoint1.header.stamp = this->now();
        waypoint1.pose.position.x = 2.0;
        waypoint1.pose.position.y = 1.0;
        waypoint1.pose.position.z = 0.0;
        waypoint1.pose.orientation.w = 1.0;
        waypoints.push_back(waypoint1);
        
        // 路点 2: (0.0, 1.0)
        geometry_msgs::msg::PoseStamped waypoint2;
        waypoint2.header.frame_id = "map";
        waypoint2.header.stamp = this->now();
        waypoint2.pose.position.x = 0.0;
        waypoint2.pose.position.y = 1.0;
        waypoint2.pose.position.z = 0.0;
        waypoint2.pose.orientation.w = 1.0;
        waypoints.push_back(waypoint2);
        
        // 路点 3: (0.0, 0.0)
        geometry_msgs::msg::PoseStamped waypoint3;
        waypoint3.header.frame_id = "map";
        waypoint3.header.stamp = this->now();
        waypoint3.pose.position.x = 0.0;
        waypoint3.pose.position.y = 0.0;
        waypoint3.pose.position.z = 0.0;
        waypoint3.pose.orientation.w = 1.0;
        waypoints.push_back(waypoint3);
        
        total_waypoints_ = waypoints.size();
        
        RCLCPP_INFO(this->get_logger(), "发送路点导航目标，共 %d 个路点", total_waypoints_);
        for (size_t i = 0; i < waypoints.size(); ++i) {
            RCLCPP_INFO(this->get_logger(), "路点 %zu: (%.1f, %.1f)", 
                       i + 1, waypoints[i].pose.position.x, waypoints[i].pose.position.y);
        }
        
        // 创建路点导航目标
        auto goal_msg = FollowWaypoints::Goal();
        goal_msg.poses = waypoints;
        
        // 设置发送选项
        auto send_goal_options = rclcpp_action::Client<FollowWaypoints>::SendGoalOptions();
        
        send_goal_options.goal_response_callback =
            std::bind(&NavWaypoints::goal_response_callback, this, std::placeholders::_1);
        
        send_goal_options.feedback_callback =
            std::bind(&NavWaypoints::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
        
        send_goal_options.result_callback =
            std::bind(&NavWaypoints::result_callback, this, std::placeholders::_1);
        
        // 发送目标
        waypoints_action_client_->async_send_goal(goal_msg, send_goal_options);
    }
    
    void goal_response_callback(const GoalHandleFollowWaypoints::SharedPtr & goal_handle)
    {
        if (!goal_handle) {
            RCLCPP_ERROR(this->get_logger(), "路点导航目标被拒绝！");
            RCLCPP_ERROR(this->get_logger(), "正在重试...");
            
            // 重新发布初始位姿
            goal_sent_ = false;
            set_initial_pose();
            
            // 5秒后重试
            auto retry_timer = this->create_wall_timer(
                5s, [this]() {
                    send_waypoints_goal();
                });
        } else {
            goal_handle_ = goal_handle;
            RCLCPP_INFO(this->get_logger(), "路点导航目标被接受，开始导航...");
        }
    }
    
    void feedback_callback(
        GoalHandleFollowWaypoints::SharedPtr,
        const std::shared_ptr<const FollowWaypoints::Feedback> feedback)
    {
        RCLCPP_INFO(this->get_logger(), 
                   "当前正在前往路点编号: %d (共 %d 个路点)",
                   feedback->current_waypoint + 1,  // +1 使其从1开始计数
                   total_waypoints_);
    }
    
    void result_callback(const GoalHandleFollowWaypoints::WrappedResult & result)
    {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "路点导航成功！");
                RCLCPP_INFO(this->get_logger(), "未完成的路点数量: %zu", 
                           result.result->missed_waypoints.size());
                if (result.result->missed_waypoints.size() > 0) {
                    RCLCPP_WARN(this->get_logger(), "未完成的路点编号: ");
                    for (size_t i = 0; i < result.result->missed_waypoints.size(); ++i) {
                        RCLCPP_WARN(this->get_logger(), "  %d", result.result->missed_waypoints[i]);
                    }
                }
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_ERROR(this->get_logger(), "路点导航失败（中止）！");
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(this->get_logger(), "路点导航被取消！");
                break;
            default:
                RCLCPP_ERROR(this->get_logger(), "未知结果！");
                break;
        }
        
        rclcpp::shutdown();
    }

    rclcpp_action::Client<FollowWaypoints>::SharedPtr waypoints_action_client_;
    GoalHandleFollowWaypoints::SharedPtr goal_handle_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr republish_timer_;
    geometry_msgs::msg::PoseWithCovarianceStamped current_initial_pose_;
    bool goal_sent_ = false;
    int total_waypoints_ = 0;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<NavWaypoints>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}