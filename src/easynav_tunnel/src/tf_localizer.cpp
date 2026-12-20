// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include <memory>  // 引入memory的声明

#include "easynav_common/types/TFInfo.hpp"  // 引入TFInfo的声明
#include "easynav_core/LocalizerMethodBase.hpp"  // 引入LocalizerMethodBase的声明
#include "nav_msgs/msg/odometry.hpp"  // 引入odometry的声明
#include "pluginlib/class_list_macros.hpp"  // 引入class_list_macros的声明
#include "tf2_ros/buffer.hpp"  // 引入buffer的声明
#include "tf2_ros/transform_listener.hpp"  // 引入transform_listener的声明

namespace easynav  // 限定符号作用域
{  // 开始接入外部定位

// The external EKF owns odom -> chassis. This adapter only reads the TF tree.
class TfLocalizer : public LocalizerMethodBase  // 定义TfLocalizer，用于接入外部定位
{  // 开始接入外部定位
  void on_initialize() override  // 定义函数，用于建立TF缓存与监听器
  {  // 开始建立TF缓存与监听器
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_node()->get_clock());  // 建立TF缓存与监听器，设置buffer_
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_);  // 建立TF缓存与监听器，设置listener_
  }  // 结束建立TF缓存与监听器的当前作用域

  void update_rt(NavState & state) override  // 定义函数，用于查询地图到车体的变换
  {  // 开始查询地图到车体的变换
    const auto frames = state.has("tf_info") ?  // 查询地图到车体的变换，设置frames
      state.get_safe<TFInfo>("tf_info") : TFInfo{"", "map", "odom", "chassis", "chassis", "map"};  // 读取共享状态的线程安全副本，用于查询地图到车体的变换
    nav_msgs::msg::Odometry odom;  // 声明里程计数据，用于查询地图到车体的变换
    try {  // 为查询地图到车体的变换设置异常处理范围
      const auto transform = buffer_->lookupTransform(  // 查询坐标系变换，用于查询地图到车体的变换
        frames.map_frame, frames.robot_frame, tf2::TimePointZero);  // 按配置的地图系和车体系查最新可用变换
      odom.header = transform.header;  // 把变换封装为位姿估计，设置odom.header
      odom.child_frame_id = transform.child_frame_id;  // 把变换封装为位姿估计，设置子坐标系
      odom.pose.pose.position.x = transform.transform.translation.x;  // 把变换封装为位姿估计，设置odom.pose.pose.position.x
      odom.pose.pose.position.y = transform.transform.translation.y;  // 把变换封装为位姿估计，设置odom.pose.pose.position.y
      odom.pose.pose.position.z = transform.transform.translation.z;  // 把变换封装为位姿估计，设置odom.pose.pose.position.z
      odom.pose.pose.orientation = transform.transform.rotation;  // 把变换封装为位姿估计，设置odom.pose.pose.orientation
      state.set("robot_pose", odom);  // 交给规划器和控制器读取，此处不估计速度
    } catch (const tf2::TransformException &) {  // 捕获异常并进入错误处理分支
      // No estimate yet. The controller also rejects an expired last estimate.
    }  // 结束异常处理
  }  // 结束处理尚未就绪的TF的当前作用域

  void update(NavState &) override {}  // 非实时回调留空，位姿在实时回调内更新

  std::unique_ptr<tf2_ros::Buffer> buffer_;  // 声明buffer_，用于保留监听器生命周期
  std::unique_ptr<tf2_ros::TransformListener> listener_;  // 声明listener_，用于保留监听器生命周期
};  // 结束保留监听器生命周期的当前作用域

}  // namespace easynav  // 结束命名空间

PLUGINLIB_EXPORT_CLASS(easynav::TfLocalizer, easynav::LocalizerMethodBase)  // 向pluginlib注册实现，供配置文件按类名加载
