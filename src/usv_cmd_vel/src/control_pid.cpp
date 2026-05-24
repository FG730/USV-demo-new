#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Float32.h>
#include <sensor_msgs/LaserScan.h>
#include <math.h>
#include <stdio.h>
#include <usv_cmd_vel/cora_pid.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

// 全局变量与消息
geometry_msgs::Twist des_vel;
nav_msgs::Odometry actu_vel;
std_msgs::Float32 left__thrust;
std_msgs::Float32 right_thrust;
std_msgs::Float32 turn_thrust_msg;
std_msgs::Float32 angular_error_msg;
std_msgs::Float32 ut_vx_msg;

geometry_msgs::PoseStamped goal_pose;  // 全局目标位置
bool has_goal = false;                 // 是否接收到全局目标
bool reached_goal = false;             // 是否进入目标区域

// 用于全局规划控制的PID参数
double kp_position = 0.1, kd_position = 0, ki_position = 0;
double kp_velocity = 0.8, kd_velocity = 0, ki_velocity = 0;
double kp_angular = 0.6, kd_angular = 0.1, ki_angular = 0.0;

// 局部避障控制参数（较简单的控制，可根据需要调整）
double local_kp = 0.1, local_kd = 0.05, local_ki = 0.0;

// 目标区域参数（全局规划控制）
const double goal_radius = 13.0;  // 当距离目标小于该值时，进入保持模式
const double static_vx = 0.0;     // 目标区域内保持的固定推力

// 障碍物判断参数
const double OBSTACLE_THRESHOLD = 60.0;  // 障碍物距离阈值
const double ANGLE_WINDOW = 0.5708;        // 角度窗口（约20°）
bool obstacle_on_path = false;           // 表示全局规划路径区域内是否有障碍物

// --- 四元数转换 ---
double getYawFromQuaternion(const geometry_msgs::Quaternion& q_msg) {
    tf2::Quaternion q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    return yaw;
}

// --- 回调函数 ---
// 全局目标点回调
void goal_back(const geometry_msgs::PoseStamped& goal) {
    goal_pose = goal;
    has_goal = true;
    reached_goal = false;  // 重置到达状态
}

// /cmd_vel回调
void desire_back(const geometry_msgs::Twist& msg) {
    des_vel = msg;
}

// odometry回调
void actual_back(const nav_msgs::Odometry& msg) {
    actu_vel = msg;
}

// 激光雷达回调，用于判断全局规划路径附近的障碍物情况
void obstacleCallback(const sensor_msgs::LaserScan::ConstPtr& scan_msg) {
    // 如果未接收到目标点或当前位姿信息不足，则不判断障碍物
    if (!has_goal) {
        obstacle_on_path = false;
        return;
    }
    // 计算目标路径方向（全局目标点与当前位姿之间的连线）
    double dx = goal_pose.pose.position.x - actu_vel.pose.pose.position.x;
    double dy = goal_pose.pose.position.y - actu_vel.pose.pose.position.y;
    double target_line_heading = atan2(dy, dx);
    // 获取当前机器人航向
    double current_yaw = getYawFromQuaternion(actu_vel.pose.pose.orientation);
    // 将目标路径方向转换到机器人坐标系：相对角度
    double desired_relative_angle = target_line_heading - current_yaw;
    // 归一化到 [-pi, pi]
    while (desired_relative_angle > M_PI) desired_relative_angle -= 2 * M_PI;
    while (desired_relative_angle < -M_PI) desired_relative_angle += 2 * M_PI;

    // 在激光雷达扫描中只考虑与desired_relative_angle在一定窗口内的激光束
    double min_range_on_path = scan_msg->range_max; // 初始化为最大测量值
    for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
        double ray_angle = scan_msg->angle_min + i * scan_msg->angle_increment;
        if (fabs(ray_angle - desired_relative_angle) < ANGLE_WINDOW) {
            if (scan_msg->ranges[i] < min_range_on_path)
                min_range_on_path = scan_msg->ranges[i];
        }
    }
    // 如果该窗口内的最小距离小于阈值，则认为全局路径附近有障碍物
    if (min_range_on_path < OBSTACLE_THRESHOLD)
        obstacle_on_path = true;
    else
        obstacle_on_path = false;
}

int main(int argc, char* argv[]) {
    setlocale(LC_ALL, "");
    ros::init(argc, argv, "combined_control_pid", ros::init_options::AnonymousName);
    ros::NodeHandle nh;

    // 订阅全局目标点、/cmd_vel、里程计、以及激光雷达扫描数据
    ros::Subscriber sub_goal   = nh.subscribe("/move_base_simple/goal", 10, goal_back);
    ros::Subscriber sub_desire = nh.subscribe("/cmd_vel", 10, desire_back);
    ros::Subscriber sub_actual = nh.subscribe("/cora/robot_localization/odometry/filtered", 10, actual_back);
    ros::Subscriber sub_obst   = nh.subscribe("/cora/sensors/lidars/front_lidar/scan", 10, obstacleCallback);

    // 发布左右推进器、转向、角误差、线速度控制量
    ros::Publisher pub_left_thrust   = nh.advertise<std_msgs::Float32>("/cora/thrusters/left_thrust_cmd", 10);
    ros::Publisher pub_right_thrust  = nh.advertise<std_msgs::Float32>("/cora/thrusters/right_thrust_cmd", 10);
    ros::Publisher pub_turn_thrust   = nh.advertise<std_msgs::Float32>("/turn_thrust", 10);
    ros::Publisher pub_angular_error = nh.advertise<std_msgs::Float32>("/angular_error", 10);
    ros::Publisher pub_ut_vx         = nh.advertise<std_msgs::Float32>("/ut_vx", 10);

    ros::Rate r(50);

    // PID控制器实例（全局规划控制）
    control::pid_wamv pid_velocity;
    control::pid_wamv pid_angular;
    control::pid_wamv pid_position;

    // 主循环
    while (ros::ok()) {
        ros::spinOnce();

        // 如果处于障碍物检测区域且障碍物在全局规划路径内，采用局部避障控制
        if (obstacle_on_path) {
            // --- 局部避障控制（类似第一段代码逻辑） ---
            control::pid_wamv pid_local;  // 局部PID实例
            double ut_vy = pid_local.pid_control(des_vel.linear.x, actu_vel.twist.twist.linear.x,
                                                   local_kp, local_kd, local_ki);
            // 限幅
            if (ut_vy >= 1) ut_vy = 1;
            if (ut_vy <= -1) ut_vy = -1;
            left__thrust.data  = ut_vy;
            right_thrust.data = ut_vy;
            // 当有角速度指令时，直接采用固定转向推力
            double local_turn_thrust=0.5;
            if (des_vel.angular.z < 0) {
                left__thrust.data =local_turn_thrust;
                right_thrust.data = -local_turn_thrust;
            }
            else if (des_vel.angular.z > 0) {
                left__thrust.data = -local_turn_thrust;
                right_thrust.data = local_turn_thrust;
            }
        }
        else {
            // --- 全局规划控制（类似第二段代码逻辑） ---
            if (!has_goal) {
                left__thrust.data = 0;
                right_thrust.data = 0;
                pub_left_thrust.publish(left__thrust);
                pub_right_thrust.publish(right_thrust);
                r.sleep();
                continue;
            }
            // 计算无人艇与全局目标的距离误差
            double pos_error_x = goal_pose.pose.position.x - actu_vel.pose.pose.position.x;
            double pos_error_y = goal_pose.pose.position.y - actu_vel.pose.pose.position.y;
            double linear_distance_error = std::sqrt(pos_error_x * pos_error_x + pos_error_y * pos_error_y);
           
            // 目标区域检测：当距离小于goal_radius时，进入保持模式
            if (!reached_goal && linear_distance_error < goal_radius) {
                reached_goal = true;
                ROS_INFO("Reached goal area (%.2fm), maintaining thrust.", linear_distance_error);
            }
            if (reached_goal) {
                left__thrust.data = static_vx;
                right_thrust.data = static_vx;
            }
            else{
                //if(pos_error_x<0) linear_distance_error=-linear_distance_error;
                // 位置环：计算目标线速度
                double target_velocity = pid_position.pid_control(linear_distance_error, 0,
                                                                    kp_position, kd_position, ki_position);
                // 速度环：计算控制输出
                double ut_vx = pid_velocity.pid_control(target_velocity, actu_vel.twist.twist.linear.x,
                                                         kp_velocity, kd_velocity, ki_velocity);
                // 限幅
                if (ut_vx >= 0.2) ut_vx = 0.2;
                if (ut_vx <= -0.2) ut_vx = -0.2;
                ut_vx_msg.data = ut_vx;
                pub_ut_vx.publish(ut_vx_msg);
                
                // 航向控制：利用目标点的四元数获得期望航向角（这里假设目标点中包含期望朝向） 
                double target_yaw = getYawFromQuaternion(goal_pose.pose.orientation);
                double current_yaw = getYawFromQuaternion(actu_vel.pose.pose.orientation);
                double yaw_error = target_yaw - current_yaw;
                if (yaw_error > M_PI) yaw_error -= 2 * M_PI;
                else if (yaw_error < -M_PI) yaw_error += 2 * M_PI;
                double turn_thrust = pid_angular.pid_control(yaw_error, 0, kp_angular, kd_angular, ki_angular);
                turn_thrust_msg.data = turn_thrust;
                angular_error_msg.data = yaw_error;
                // 分配左右推进器推力：利用 ut_vx 与转向修正
                left__thrust.data  = ut_vx - turn_thrust;
                right_thrust.data = ut_vx + turn_thrust;
            }
        }
        
        // 发布控制指令
        pub_left_thrust.publish(left__thrust);
        pub_right_thrust.publish(right_thrust);
        pub_turn_thrust.publish(turn_thrust_msg);
        pub_angular_error.publish(angular_error_msg);

        r.sleep();
    }

    return 0;
}
