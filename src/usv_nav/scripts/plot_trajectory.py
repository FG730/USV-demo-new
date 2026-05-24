#!/usr/bin/env python3
import rospy
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import numpy as np
from scipy.signal import savgol_filter
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Float32

# 数据存储
global_planned_x, global_planned_y = [] , []      # 全局规划轨迹（由全局规划器topic提供）
all_planned_x, all_planned_y = [] , []              # 局部规划轨迹（累积局部路径点）
actual_x, actual_y = [] , []                        # 实际轨迹
left_thrust_data, right_thrust_data = [] , []        # 左右推力数据
angular_error_data, turn_thrust_data = [] , []        # 角度误差和转向推力数据

N = 5  # 每次局部规划路径只取前 N 个点

# 用于存储计算出的跟踪误差数据（随时间累积）
tracking_error_data = []

# -------------------------- 辅助函数 --------------------------

def point_to_line_distance(p, a, b):
    """
    计算点 p 到直线（由点 a 和 b确定）的垂直距离，
    其中 p, a, b 均为 (x,y) 二元组
    """
    # 直线向量
    v = np.array([b[0]-a[0], b[1]-a[1]])
    # p 到 a 的向量
    w = np.array([p[0]-a[0], p[1]-a[1]])
    # 如果直线近似于点，则返回两点欧式距离
    if np.linalg.norm(v) < 1e-6:
        return np.linalg.norm(w)
    # 计算正交距离
    distance = np.linalg.norm(w - np.dot(w, v)/np.dot(v, v)*v)
    return distance

def point_to_path_distance(p, path_x, path_y):
    """
    计算点 p 到由 path_x, path_y 给出的路径的最小距离，
    路径由连续的线段构成，p 是 (x,y) 二元组
    """
    if len(path_x) < 2:
        return float('inf')
    min_dist = float('inf')
    for i in range(len(path_x)-1):
        a = (path_x[i], path_y[i])
        b = (path_x[i+1], path_y[i+1])
        d = point_to_line_distance(p, a, b)
        if d < min_dist:
            min_dist = d
    return min_dist

# -------------------------- 回调函数 --------------------------

def planned_path_callback(msg):
    global global_planned_x, global_planned_y, all_planned_x, all_planned_y
    global_planned_x = [pose.pose.position.x for pose in msg.poses]
    global_planned_y = [pose.pose.position.y for pose in msg.poses]
    new_x = global_planned_x[:N]
    new_y = global_planned_y[:N]
    all_planned_x.extend(new_x)
    all_planned_y.extend(new_y)

def actual_path_callback(msg):
    actual_x.append(msg.pose.pose.position.x)
    actual_y.append(msg.pose.pose.position.y)

def left_thrust_callback(msg):
    left_thrust_data.append(msg.data)

def right_thrust_callback(msg):
    right_thrust_data.append(msg.data)

def angular_error_callback(msg):
    angular_error_data.append(msg.data)

def turn_thrust_callback(msg):
    turn_thrust_data.append(msg.data)

# 轨迹平滑处理（Savitzky-Golay滤波）
def smooth_path(x, y, window_size=9, poly_order=3):
    if len(x) > window_size:
        try:
            if window_size % 2 == 0:
                window_size += 1  # 窗口需为奇数
            x_smooth = np.array(x)
            y_smooth = savgol_filter(y, window_size, poly_order)
            return x_smooth, y_smooth
        except Exception as e:
            rospy.logwarn(f"Savitzky-Golay smoothing failed: {e}")
    return x, y

# -------------------------- 绘图更新函数 --------------------------

def update_plot(frame):
    plt.clf()
    current_error = 0  # 当前计算的跟踪误差

    # 计算当前无人艇最新位置
    if len(actual_x)==0 or len(actual_y)==0:
        current_pos = None
    else:
        current_pos = (actual_x[-1], actual_y[-1])
    
    # 根据是否存在局部规划点，选择误差计算方式
    # 这里我们简单认为：如果局部规划数据量较多（大于5个点）则采用局部避障模式
    if current_pos is not None:
        if len(all_planned_x) > 5:
            # 当存在障碍物时，误差为实际位置到局部规划路径的最小距离
            current_error = point_to_path_distance(current_pos, all_planned_x, all_planned_y)
        elif len(global_planned_x) >= 2:
            # 无障碍时，采用全局规划路径的首尾两点构成的直线作为参考
            start_pt = (global_planned_x[0], global_planned_y[0])
            end_pt   = (global_planned_x[-1], global_planned_y[-1])
            current_error = point_to_line_distance(current_pos, start_pt, end_pt)
    
    # 将当前误差保存至 tracking_error_data，用于绘制跟踪误差随时间变化的曲线
    tracking_error_data.append(current_error)

    # 绘制三个子图

    # 子图1：轨迹图
    plt.subplot(2, 1, 1)
    plt.title("Planned vs. Actual Trajectory")
    plt.xlabel("X Position")
    plt.ylabel("Y Position")
    if actual_y:
        ymin, ymax = min(actual_y), max(actual_y)
        y_range = ymax - ymin
        ymin, ymax = ymin - 0.2 * y_range, ymax + 0.2 * y_range
        plt.ylim(ymin, ymax)
        y_ticks = np.arange(np.floor(ymin / 20)*20, np.ceil(ymax / 20)*20 + 20, 20)
        plt.yticks(y_ticks)
    if global_planned_x and global_planned_y:
        plt.plot(global_planned_x, global_planned_y, 'g--', label="Global Planned Path", linewidth=1.5)
    if all_planned_x and all_planned_y:
        smooth_x, smooth_y = smooth_path(all_planned_x, all_planned_y)
        plt.plot(smooth_x, smooth_y, 'c-', label="Local Planned Path", linewidth=2)
    plt.plot(actual_x, actual_y, 'r-', label="Actual Path", linewidth=2)
    plt.legend()
    plt.grid(True)

    # 子图2：跟踪误差图
    plt.subplot(2, 1, 2)
    plt.title("Tracking Error")
    plt.xlabel("Time")
    plt.ylabel("Error (m)")
    plt.plot(tracking_error_data, 'm-', label="Tracking Error", linewidth=2)
    plt.legend()
    plt.grid(True)

    # 子图3：左右推力图
    #plt.subplot(3, 1, 3)
    #plt.title("Left and Right Thrust")
    #plt.xlabel("Time")
    #plt.ylabel("Thrust")
    #if left_thrust_data:
    #    plt.plot(left_thrust_data, 'b-', label="Left Thrust", linewidth=2)
    #if right_thrust_data:
    #    plt.plot(right_thrust_data, 'm-', label="Right Thrust", linewidth=2)
    #plt.legend()
    #plt.grid(True)

# -------------------------- 主函数 --------------------------

def main():
    rospy.init_node("trajectory_plotter", anonymous=True)

    # 订阅各个数据topic（全局规划轨迹、实际轨迹、左右推力、角度误差、转向推力）
    rospy.Subscriber("/move_base/TrajectoryPlannerROS/global_plan", Path, planned_path_callback)
    rospy.Subscriber("/cora/robot_localization/odometry/filtered", Odometry, actual_path_callback)
    rospy.Subscriber("/cora/thrusters/left_thrust_cmd", Float32, left_thrust_callback)
    rospy.Subscriber("/cora/thrusters/right_thrust_cmd", Float32, right_thrust_callback)
    rospy.Subscriber("/angular_error", Float32, angular_error_callback)
    rospy.Subscriber("/turn_thrust", Float32, turn_thrust_callback)

    fig = plt.figure()
    ani = animation.FuncAnimation(fig, update_plot, interval=500)  # 每500ms更新一次
    plt.show()

if __name__ == "__main__":
    main()