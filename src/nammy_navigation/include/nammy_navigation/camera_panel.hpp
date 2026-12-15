// Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
// Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
// Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
// Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
// License: Proprietary — All Rights Reserved (see LICENSE)

#ifndef NAMMY_NAVIGATION__CAMERA_PANEL_HPP_
#define NAMMY_NAVIGATION__CAMERA_PANEL_HPP_

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

#include <QtWidgets>
#include <QImage>
#include <QPixmap>

namespace nammy_navigation
{

class CameraPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit CameraPanel(QWidget * parent = nullptr);
  virtual ~CameraPanel() override;

  virtual void onInitialize() override;

public Q_SLOTS:
  void toggleFeed();

protected Q_SLOTS:
  void onImageReceived(const QImage & img);
  void onSummaryReceived(const QString & summary_json);

Q_SIGNALS:
  void imageSignal(const QImage & img);
  void summarySignal(const QString & summary_json);

protected:
  void setupUI();
  void processImageMsg(const sensor_msgs::msg::Image::SharedPtr & msg, bool is_seg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr seg_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr raw_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr summary_sub_;

  QLabel * cam_display_;
  QPushButton * feed_toggle_btn_;
  QLabel * vision_badge_;
  QLabel * summary_label_;

  bool show_segmented_{true};
  std::chrono::steady_clock::time_point last_seg_time_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_img_time_{std::chrono::steady_clock::now()};
};

}  // namespace nammy_navigation

#endif  // NAMMY_NAVIGATION__CAMERA_PANEL_HPP_
