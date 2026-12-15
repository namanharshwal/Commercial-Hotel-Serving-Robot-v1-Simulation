// Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
// Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
// Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
// Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
// License: Proprietary — All Rights Reserved (see LICENSE)

// ==============================================================================
// HOTEL SERVING ROBOT (NAMMY ROBOT) - DOCKING STATION RVIZ PANEL HEADER
// Author & Copyright: Naman Harshwal (namanharshwal@gmail.com)
// License: Proprietary - All Rights Reserved
// ==============================================================================

#ifndef NAMMY_NAVIGATION__DOCKING_STATION_PANEL_HPP_
#define NAMMY_NAVIGATION__DOCKING_STATION_PANEL_HPP_

#include <rviz_common/panel.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

#include "nammy_navigation/clock_direction_widget.hpp"

#include <QtWidgets>
#include <map>
#include <string>

namespace nammy_navigation
{

struct WaypointItem
{
  std::string key;
  std::string label;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

class DockingStationPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit DockingStationPanel(QWidget * parent = nullptr);
  virtual ~DockingStationPanel() override;

  virtual void onInitialize() override;

public Q_SLOTS:
  void sendCommand(const QString & cmd);

protected Q_SLOTS:
  void onStatusReceived(const QString & status);
  void onDestinationsReceived(const QString & dests_json);
  void onWaypointSelected(int index);
  void onClockAngleChanged(double rad, double deg, double clock_hour);
  void onSpinAngleChanged(double deg);
  void onApplyHeadingClicked();
  void onCapturePoseClicked();
  void onAddWaypointClicked();
  void onDeleteWaypointClicked();
  void onQuickPresetClicked(double hour);

Q_SIGNALS:
  void statusSignal(const QString & status);
  void destinationsSignal(const QString & dests_json);

protected:
  void setupUI();
  void parseAndRebuildDestinations(const QString & json_str);
  void refreshWaypointControls();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr dest_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_pose_sub_;

  // Cached state
  std::map<std::string, WaypointItem> destinations_cache_;
  double current_robot_x_{0.0};
  double current_robot_y_{0.0};
  double current_robot_yaw_{0.0};
  bool updating_ui_{false};

  // UI Components - Telemetry
  QLabel * status_badge_;
  QLabel * telemetry_label_;

  // UI Components - Docking
  QPushButton * dock_btn_;
  QPushButton * set_dock_btn_;
  QPushButton * add_pose_btn_;
  QPushButton * undock_btn_;

  // UI Components - 360 Clock & Heading Direction
  QComboBox * waypoint_combo_;
  ClockDirectionWidget * clock_widget_;
  QLabel * heading_readout_;
  QDoubleSpinBox * angle_spin_;
  QCheckBox * auto_apply_check_;
  QPushButton * apply_heading_btn_;
  QPushButton * btn_preset_12h_;
  QPushButton * btn_preset_3h_;
  QPushButton * btn_preset_6h_;
  QPushButton * btn_preset_9h_;

  // UI Components - Waypoint Manager
  QLineEdit * new_name_edit_;
  QDoubleSpinBox * new_x_spin_;
  QDoubleSpinBox * new_y_spin_;
  QPushButton * capture_pose_btn_;
  QPushButton * add_waypoint_btn_;
  QPushButton * delete_waypoint_btn_;

  // UI Components - Destinations & Actions
  QGridLayout * dest_grid_;
  QWidget * dest_container_;
  std::map<std::string, QPushButton *> dest_buttons_;
  QPushButton * patrol_btn_;
  QPushButton * clear_btn_;
  QPushButton * halt_btn_;
};

}  // namespace nammy_navigation

#endif  // NAMMY_NAVIGATION__DOCKING_STATION_PANEL_HPP_
