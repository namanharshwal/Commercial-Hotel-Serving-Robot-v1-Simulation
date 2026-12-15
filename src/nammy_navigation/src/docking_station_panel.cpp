// Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
// Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
// Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
// Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
// License: Proprietary — All Rights Reserved (see LICENSE)

// ==============================================================================
// HOTEL SERVING ROBOT (NAMMY ROBOT) - DOCKING STATION RVIZ PANEL IMPLEMENTATION
// Author & Copyright: Naman Harshwal (namanharshwal@gmail.com)
// License: Proprietary - All Rights Reserved
// ==============================================================================

#include "nammy_navigation/docking_station_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <cmath>

namespace nammy_navigation
{

DockingStationPanel::DockingStationPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setupUI();

  connect(this, &DockingStationPanel::statusSignal, this, &DockingStationPanel::onStatusReceived);
  connect(this, &DockingStationPanel::destinationsSignal, this, &DockingStationPanel::onDestinationsReceived);
}

DockingStationPanel::~DockingStationPanel()
{
}

void DockingStationPanel::setupUI()
{
  QVBoxLayout * outer_layout = new QVBoxLayout(this);
  outer_layout->setContentsMargins(0, 0, 0, 0);

  QScrollArea * scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  scroll->setStyleSheet("QScrollArea { background-color: transparent; } QScrollBar:vertical { width: 6px; background: #0f172a; } QScrollBar::handle:vertical { background: #334155; border-radius: 3px; }");

  QWidget * content = new QWidget(scroll);
  QVBoxLayout * main_layout = new QVBoxLayout(content);
  main_layout->setContentsMargins(6, 6, 6, 6);
  main_layout->setSpacing(6);

  const QString box_style =
    "QGroupBox { font-weight: bold; color: #38bdf8; border: 1px solid #1e293b; "
    "border-radius: 4px; margin-top: 6px; padding-top: 10px; background-color: #0b1120; } "
    "QGroupBox::title { subcontrol-origin: margin; left: 8px; }";

  // --------------------------------------------------------------------------
  // 1. Mission Status & Telemetry Box
  // --------------------------------------------------------------------------
  QGroupBox * status_box = new QGroupBox("MISSION TELEMETRY", content);
  status_box->setStyleSheet(box_style);
  QVBoxLayout * status_layout = new QVBoxLayout(status_box);
  status_layout->setSpacing(3);

  status_badge_ = new QLabel("⚡ DOCKED (CHARGING)", status_box);
  status_badge_->setAlignment(Qt::AlignCenter);
  status_badge_->setFont(QFont("Monospace", 9, QFont::Bold));
  status_badge_->setStyleSheet("background-color: #064e3b; color: #34d399; border-radius: 4px; padding: 4px;");
  status_layout->addWidget(status_badge_);

  telemetry_label_ = new QLabel("Pose: (0.00, 0.00)\nTarget: DOCK\nDist: 0.00m", status_box);
  telemetry_label_->setFont(QFont("Monospace", 8));
  telemetry_label_->setStyleSheet("color: #94a3b8; padding: 2px;");
  status_layout->addWidget(telemetry_label_);
  main_layout->addWidget(status_box);

  // --------------------------------------------------------------------------
  // 2. Charging Dock & Pose Management Box
  // --------------------------------------------------------------------------
  QGroupBox * dock_box = new QGroupBox("CHARGING DOCK OPERATIONS", content);
  dock_box->setStyleSheet(box_style);
  QVBoxLayout * dock_layout = new QVBoxLayout(dock_box);
  dock_layout->setSpacing(4);

  dock_btn_ = new QPushButton("⚡ RETURN TO DOCK (HOME)", dock_box);
  dock_btn_->setStyleSheet("background-color: #065f46; color: #a7f3d0; border: 1px solid #059669; font-weight: bold; font-size: 10px; padding: 5px; border-radius: 4px;");
  connect(dock_btn_, &QPushButton::clicked, this, [this]() { sendCommand("dock"); });
  dock_layout->addWidget(dock_btn_);

  QHBoxLayout * dock_row = new QHBoxLayout();
  dock_row->setSpacing(4);

  set_dock_btn_ = new QPushButton("📍 Set Start as Dock", dock_box);
  set_dock_btn_->setStyleSheet("background-color: #0f766e; color: #ccfbf1; border: 1px solid #14b8a6; font-size: 9px; padding: 4px; border-radius: 3px;");
  connect(set_dock_btn_, &QPushButton::clicked, this, [this]() { sendCommand("set_dock"); });
  dock_row->addWidget(set_dock_btn_);

  add_pose_btn_ = new QPushButton("➕ Quick Add Pose", dock_box);
  add_pose_btn_->setStyleSheet("background-color: #1e3a8a; color: #bfdbfe; border: 1px solid #3b82f6; font-size: 9px; padding: 4px; border-radius: 3px;");
  connect(add_pose_btn_, &QPushButton::clicked, this, [this]() { sendCommand("add_current_pose"); });
  dock_row->addWidget(add_pose_btn_);
  dock_layout->addLayout(dock_row);

  undock_btn_ = new QPushButton("🚀 UNDOCK / STEP OUT (0.40m)", dock_box);
  undock_btn_->setStyleSheet("background-color: #1e293b; color: #93c5fd; border: 1px solid #334155; font-size: 9px; padding: 4px; border-radius: 3px;");
  connect(undock_btn_, &QPushButton::clicked, this, [this]() { sendCommand("undock"); });
  dock_layout->addWidget(undock_btn_);
  main_layout->addWidget(dock_box);

  // --------------------------------------------------------------------------
  // 3. 360° Clock & Robot Front Direction Selector
  // --------------------------------------------------------------------------
  QGroupBox * clock_box = new QGroupBox("ROBOT FRONT HEADING (360° CLOCK)", content);
  clock_box->setStyleSheet(box_style);
  QVBoxLayout * clock_layout = new QVBoxLayout(clock_box);
  clock_layout->setSpacing(4);

  // Waypoint selector combo
  QHBoxLayout * sel_row = new QHBoxLayout();
  QLabel * sel_label = new QLabel("Select:", clock_box);
  sel_label->setStyleSheet("color: #94a3b8; font-size: 9px; font-weight: bold;");
  waypoint_combo_ = new QComboBox(clock_box);
  waypoint_combo_->setStyleSheet("QComboBox { background-color: #1e293b; color: #f8fafc; border: 1px solid #334155; border-radius: 3px; padding: 3px 6px; font-size: 9px; } QComboBox QAbstractItemView { background-color: #0f172a; color: #f8fafc; selection-background-color: #0284c7; }");
  connect(waypoint_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &DockingStationPanel::onWaypointSelected);
  sel_row->addWidget(sel_label);
  sel_row->addWidget(waypoint_combo_, 1);
  clock_layout->addLayout(sel_row);

  // Clock Widget
  clock_widget_ = new ClockDirectionWidget(clock_box);
  clock_widget_->setFixedHeight(130);
  connect(clock_widget_, &ClockDirectionWidget::angleChanged, this, &DockingStationPanel::onClockAngleChanged);
  clock_layout->addWidget(clock_widget_, 0, Qt::AlignCenter);

  // Readout banner
  heading_readout_ = new QLabel("Heading: 90.0° | 12:00 North (+Y)", clock_box);
  heading_readout_->setAlignment(Qt::AlignCenter);
  heading_readout_->setFont(QFont("Monospace", 8, QFont::Bold));
  heading_readout_->setStyleSheet("background-color: #1e293b; color: #f59e0b; border-radius: 3px; padding: 3px;");
  clock_layout->addWidget(heading_readout_);

  // Angle Spinbox & Auto-apply Checkbox Row
  QHBoxLayout * angle_row = new QHBoxLayout();
  QLabel * deg_label = new QLabel("Angle:", clock_box);
  deg_label->setStyleSheet("color: #94a3b8; font-size: 9px;");
  angle_spin_ = new QDoubleSpinBox(clock_box);
  angle_spin_->setRange(0.0, 359.9);
  angle_spin_->setSingleStep(5.0);
  angle_spin_->setSuffix("°");
  angle_spin_->setStyleSheet("background-color: #1e293b; color: #f8fafc; border: 1px solid #334155; border-radius: 3px; padding: 2px; font-size: 9px;");
  connect(angle_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &DockingStationPanel::onSpinAngleChanged);

  auto_apply_check_ = new QCheckBox("Live 3D Update", clock_box);
  auto_apply_check_->setChecked(true);
  auto_apply_check_->setStyleSheet("color: #38bdf8; font-size: 9px;");

  angle_row->addWidget(deg_label);
  angle_row->addWidget(angle_spin_);
  angle_row->addWidget(auto_apply_check_);
  clock_layout->addLayout(angle_row);

  // Quick Preset Buttons (12h, 3h, 6h, 9h)
  QHBoxLayout * preset_row = new QHBoxLayout();
  preset_row->setSpacing(3);
  const QString preset_style = "background-color: #1e293b; color: #cbd5e1; border: 1px solid #334155; font-size: 8px; padding: 3px; border-radius: 3px;";

  btn_preset_12h_ = new QPushButton("12h (90° N)", clock_box);
  btn_preset_12h_->setStyleSheet(preset_style);
  connect(btn_preset_12h_, &QPushButton::clicked, this, [this]() { onQuickPresetClicked(12.0); });
  preset_row->addWidget(btn_preset_12h_);

  btn_preset_3h_ = new QPushButton("3h (0° E)", clock_box);
  btn_preset_3h_->setStyleSheet(preset_style);
  connect(btn_preset_3h_, &QPushButton::clicked, this, [this]() { onQuickPresetClicked(3.0); });
  preset_row->addWidget(btn_preset_3h_);

  btn_preset_6h_ = new QPushButton("6h (270° S)", clock_box);
  btn_preset_6h_->setStyleSheet(preset_style);
  connect(btn_preset_6h_, &QPushButton::clicked, this, [this]() { onQuickPresetClicked(6.0); });
  preset_row->addWidget(btn_preset_6h_);

  btn_preset_9h_ = new QPushButton("9h (180° W)", clock_box);
  btn_preset_9h_->setStyleSheet(preset_style);
  connect(btn_preset_9h_, &QPushButton::clicked, this, [this]() { onQuickPresetClicked(9.0); });
  preset_row->addWidget(btn_preset_9h_);
  clock_layout->addLayout(preset_row);

  apply_heading_btn_ = new QPushButton("💾 Apply Heading to Selected Table", clock_box);
  apply_heading_btn_->setStyleSheet("background-color: #b45309; color: #fef3c7; border: 1px solid #d97706; font-size: 9px; font-weight: bold; padding: 4px; border-radius: 3px;");
  connect(apply_heading_btn_, &QPushButton::clicked, this, &DockingStationPanel::onApplyHeadingClicked);
  clock_layout->addWidget(apply_heading_btn_);
  main_layout->addWidget(clock_box);

  // --------------------------------------------------------------------------
  // 4. Add / Edit Waypoint Box
  // --------------------------------------------------------------------------
  QGroupBox * edit_box = new QGroupBox("ADD / CUSTOMIZE WAYPOINT", content);
  edit_box->setStyleSheet(box_style);
  QVBoxLayout * edit_layout = new QVBoxLayout(edit_box);
  edit_layout->setSpacing(4);

  QHBoxLayout * name_row = new QHBoxLayout();
  QLabel * name_lbl = new QLabel("Name:", edit_box);
  name_lbl->setStyleSheet("color: #94a3b8; font-size: 9px;");
  new_name_edit_ = new QLineEdit(edit_box);
  new_name_edit_->setPlaceholderText("e.g. Table 4 / Suite 201");
  new_name_edit_->setStyleSheet("background-color: #1e293b; color: #f8fafc; border: 1px solid #334155; border-radius: 3px; padding: 3px; font-size: 9px;");
  name_row->addWidget(name_lbl);
  name_row->addWidget(new_name_edit_, 1);
  edit_layout->addLayout(name_row);

  QHBoxLayout * coord_row = new QHBoxLayout();
  QLabel * x_lbl = new QLabel("X:", edit_box);
  x_lbl->setStyleSheet("color: #94a3b8; font-size: 9px;");
  new_x_spin_ = new QDoubleSpinBox(edit_box);
  new_x_spin_->setRange(-50.0, 50.0);
  new_x_spin_->setSingleStep(0.1);
  new_x_spin_->setDecimals(2);
  new_x_spin_->setStyleSheet("background-color: #1e293b; color: #f8fafc; border: 1px solid #334155; border-radius: 3px; padding: 2px; font-size: 9px;");

  QLabel * y_lbl = new QLabel("Y:", edit_box);
  y_lbl->setStyleSheet("color: #94a3b8; font-size: 9px;");
  new_y_spin_ = new QDoubleSpinBox(edit_box);
  new_y_spin_->setRange(-50.0, 50.0);
  new_y_spin_->setSingleStep(0.1);
  new_y_spin_->setDecimals(2);
  new_y_spin_->setStyleSheet("background-color: #1e293b; color: #f8fafc; border: 1px solid #334155; border-radius: 3px; padding: 2px; font-size: 9px;");

  coord_row->addWidget(x_lbl);
  coord_row->addWidget(new_x_spin_);
  coord_row->addWidget(y_lbl);
  coord_row->addWidget(new_y_spin_);
  edit_layout->addLayout(coord_row);

  capture_pose_btn_ = new QPushButton("📍 Capture Live Robot Pose & Heading", edit_box);
  capture_pose_btn_->setStyleSheet("background-color: #0369a1; color: #e0f2fe; border: 1px solid #0284c7; font-size: 9px; padding: 4px; border-radius: 3px;");
  connect(capture_pose_btn_, &QPushButton::clicked, this, &DockingStationPanel::onCapturePoseClicked);
  edit_layout->addWidget(capture_pose_btn_);

  QHBoxLayout * act_row = new QHBoxLayout();
  add_waypoint_btn_ = new QPushButton("➕ Save Waypoint", edit_box);
  add_waypoint_btn_->setStyleSheet("background-color: #15803d; color: #dcfce7; border: 1px solid #16a34a; font-weight: bold; font-size: 9px; padding: 4px; border-radius: 3px;");
  connect(add_waypoint_btn_, &QPushButton::clicked, this, &DockingStationPanel::onAddWaypointClicked);

  delete_waypoint_btn_ = new QPushButton("🗑️ Delete Selected", edit_box);
  delete_waypoint_btn_->setStyleSheet("background-color: #991b1b; color: #fee2e2; border: 1px solid #dc2626; font-size: 9px; padding: 4px; border-radius: 3px;");
  connect(delete_waypoint_btn_, &QPushButton::clicked, this, &DockingStationPanel::onDeleteWaypointClicked);

  act_row->addWidget(add_waypoint_btn_, 1);
  act_row->addWidget(delete_waypoint_btn_, 1);
  edit_layout->addLayout(act_row);
  main_layout->addWidget(edit_box);

  // --------------------------------------------------------------------------
  // 5. Hotel Destinations Box
  // --------------------------------------------------------------------------
  QGroupBox * dest_box = new QGroupBox("HOTEL DESTINATIONS (DISPATCH)", content);
  dest_box->setStyleSheet(box_style);
  QVBoxLayout * dest_layout = new QVBoxLayout(dest_box);
  dest_layout->setSpacing(4);

  dest_container_ = new QWidget(dest_box);
  dest_grid_ = new QGridLayout(dest_container_);
  dest_grid_->setContentsMargins(0, 0, 0, 0);
  dest_grid_->setSpacing(4);
  dest_layout->addWidget(dest_container_);

  // Initial placeholder destinations
  const std::vector<std::pair<std::string, std::string>> default_dests = {
    {"table_1", "🍽️ TABLE 1 (Dining)"},
    {"table_2", "☕ TABLE 2 (Lounge)"},
    {"table_3", "🛎️ TABLE 3 (Exec)"},
    {"kitchen", "🍳 KITCHEN PICKUP"}
  };

  int row = 0, col = 0;
  for (const auto & d : default_dests) {
    QPushButton * btn = new QPushButton(QString::fromStdString(d.second), dest_container_);
    btn->setStyleSheet("background-color: #1e293b; color: #f8fafc; border: 1px solid #334155; font-size: 9px; padding: 5px; border-radius: 3px; text-align: left;");
    std::string key = d.first;
    connect(btn, &QPushButton::clicked, this, [this, key]() { sendCommand(QString::fromStdString(key)); });
    dest_grid_->addWidget(btn, row, col);
    dest_buttons_[key] = btn;
    col++;
    if (col >= 2) {
      col = 0;
      row++;
    }
  }

  patrol_btn_ = new QPushButton("🔄 Patrol All Tables", dest_box);
  patrol_btn_->setStyleSheet("background-color: #4c1d95; color: #e9d5ff; border: 1px solid #7c3aed; font-size: 9px; font-weight: bold; padding: 5px; border-radius: 3px;");
  connect(patrol_btn_, &QPushButton::clicked, this, [this]() { sendCommand("patrol"); });
  dest_layout->addWidget(patrol_btn_);
  main_layout->addWidget(dest_box);

  // --------------------------------------------------------------------------
  // 6. Mission Actions Box
  // --------------------------------------------------------------------------
  QGroupBox * act_box = new QGroupBox("MISSION ACTIONS", content);
  act_box->setStyleSheet(box_style);
  QVBoxLayout * act_layout = new QVBoxLayout(act_box);
  act_layout->setSpacing(4);

  clear_btn_ = new QPushButton("🧹 Clear Custom Points", act_box);
  clear_btn_->setStyleSheet("background-color: #334155; color: #f1f5f9; border: 1px solid #475569; font-size: 9px; padding: 4px; border-radius: 3px;");
  connect(clear_btn_, &QPushButton::clicked, this, [this]() { sendCommand("clear_custom"); });
  act_layout->addWidget(clear_btn_);

  halt_btn_ = new QPushButton("🛑 EMERGENCY HALT", act_box);
  halt_btn_->setStyleSheet("background-color: #881337; color: #fecdd3; border: 1px solid #e11d48; font-weight: bold; font-size: 10px; padding: 6px; border-radius: 4px;");
  connect(halt_btn_, &QPushButton::clicked, this, [this]() { sendCommand("halt"); });
  act_layout->addWidget(halt_btn_);
  main_layout->addWidget(act_box);

  main_layout->addStretch();
  scroll->setWidget(content);
  outer_layout->addWidget(scroll);
}

void DockingStationPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  if (!node_) {
    return;
  }

  cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("/docking/command", 10);

  status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/hotel_service/status", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      Q_EMIT statusSignal(QString::fromStdString(msg->data));
    });

  dest_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/hotel_service/destinations_list", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      Q_EMIT destinationsSignal(QString::fromStdString(msg->data));
    });

  amcl_pose_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "/amcl_pose", 10,
    [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
      current_robot_x_ = msg->pose.pose.position.x;
      current_robot_y_ = msg->pose.pose.position.y;
      double qz = msg->pose.pose.orientation.z;
      double qw = msg->pose.pose.orientation.w;
      current_robot_yaw_ = 2.0 * std::atan2(qz, qw);
    });
}

void DockingStationPanel::sendCommand(const QString & cmd)
{
  if (!cmd_pub_) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = cmd.toStdString();
  cmd_pub_->publish(msg);
}

void DockingStationPanel::onStatusReceived(const QString & status)
{
  QStringList parts = status.split(" | ");
  QString state_str = "IDLE";
  QString dest_str = "DOCK";
  QString pose_str = "(0.00, 0.00)";
  QString dist_str = "0.00m";

  for (const QString & p : parts) {
    if (p.startsWith("Status:")) {
      state_str = p.mid(7).trimmed();
    } else if (p.startsWith("Dest:")) {
      dest_str = p.mid(5).trimmed();
    } else if (p.startsWith("Pose:")) {
      pose_str = p.mid(5).trimmed();
    } else if (p.startsWith("Dist:")) {
      dist_str = p.mid(5).trimmed();
    }
  }

  if (state_str == "DOCKED") {
    status_badge_->setText("⚡ DOCKED (CHARGING)");
    status_badge_->setStyleSheet("background-color: #064e3b; color: #34d399; border-radius: 4px; padding: 4px;");
  } else if (state_str == "NAVIGATING" || state_str == "RETURNING_HOME" || state_str == "FINE_DOCKING") {
    status_badge_->setText(QString("🚀 %1").arg(state_str));
    status_badge_->setStyleSheet("background-color: #78350f; color: #fde68a; border-radius: 4px; padding: 4px;");
  } else if (state_str == "PAUSED") {
    status_badge_->setText("🛑 PAUSED / STOPPED");
    status_badge_->setStyleSheet("background-color: #881337; color: #fecdd3; border-radius: 4px; padding: 4px;");
  } else {
    status_badge_->setText(QString("✓ %1").arg(state_str));
    status_badge_->setStyleSheet("background-color: #1e3a8a; color: #93c5fd; border-radius: 4px; padding: 4px;");
  }

  telemetry_label_->setText(QString("Pose: %1\nTarget: %2\nDist: %3").arg(pose_str, dest_str, dist_str));
}

void DockingStationPanel::onDestinationsReceived(const QString & json_str)
{
  parseAndRebuildDestinations(json_str);
}

void DockingStationPanel::parseAndRebuildDestinations(const QString & json_str)
{
  QJsonDocument doc = QJsonDocument::fromJson(json_str.toUtf8());
  if (!doc.isObject()) {
    return;
  }
  QJsonObject obj = doc.object();

  destinations_cache_.clear();
  for (auto it = obj.begin(); it != obj.end(); ++it) {
    std::string k = it.key().toStdString();
    QJsonObject val = it.value().toObject();
    WaypointItem item;
    item.key = k;
    item.label = val.value("label").toString().toStdString();
    item.x = val.value("x").toDouble();
    item.y = val.value("y").toDouble();
    item.yaw = val.value("yaw").toDouble();
    destinations_cache_[k] = item;
  }

  // Clear and rebuild destination buttons
  for (auto & pair : dest_buttons_) {
    dest_grid_->removeWidget(pair.second);
    pair.second->deleteLater();
  }
  dest_buttons_.clear();

  int row = 0, col = 0;
  for (const auto & pair : destinations_cache_) {
    if (pair.first == "dock") continue;
    QString label = QString::fromStdString(pair.second.label);
    if (label.isEmpty()) label = QString::fromStdString(pair.first).toUpper();

    QPushButton * btn = new QPushButton(label, dest_container_);
    btn->setStyleSheet("background-color: #1e293b; color: #f8fafc; border: 1px solid #334155; font-size: 9px; padding: 5px; border-radius: 3px; text-align: left;");
    std::string key = pair.first;
    connect(btn, &QPushButton::clicked, this, [this, key]() { sendCommand(QString::fromStdString(key)); });
    dest_grid_->addWidget(btn, row, col);
    dest_buttons_[key] = btn;

    col++;
    if (col >= 2) {
      col = 0;
      row++;
    }
  }

  // Refresh waypoint combo box
  refreshWaypointControls();
}

void DockingStationPanel::refreshWaypointControls()
{
  updating_ui_ = true;
  QString current_key = waypoint_combo_->currentData().toString();

  waypoint_combo_->clear();
  int select_idx = -1;
  int idx = 0;

  for (const auto & pair : destinations_cache_) {
    QString key_str = QString::fromStdString(pair.first);
    QString label_str = QString::fromStdString(pair.second.label);
    QString display = QString("[%1] %2").arg(key_str, label_str);
    waypoint_combo_->addItem(display, key_str);
    if (key_str == current_key) {
      select_idx = idx;
    }
    idx++;
  }

  if (select_idx >= 0) {
    waypoint_combo_->setCurrentIndex(select_idx);
  } else if (waypoint_combo_->count() > 0) {
    waypoint_combo_->setCurrentIndex(0);
  }

  updating_ui_ = false;

  if (waypoint_combo_->count() > 0) {
    onWaypointSelected(waypoint_combo_->currentIndex());
  }
}

void DockingStationPanel::onWaypointSelected(int index)
{
  if (index < 0 || updating_ui_) return;
  QString key = waypoint_combo_->itemData(index).toString();
  auto it = destinations_cache_.find(key.toStdString());
  if (it == destinations_cache_.end()) return;

  const WaypointItem & item = it->second;

  updating_ui_ = true;
  clock_widget_->setAngleRadians(item.yaw);
  double deg = clock_widget_->getAngleDegrees();
  angle_spin_->setValue(deg);

  new_name_edit_->setText(QString::fromStdString(item.label));
  new_x_spin_->setValue(item.x);
  new_y_spin_->setValue(item.y);

  double hour = clock_widget_->getClockHour();
  int h_int = static_cast<int>(hour);
  int m_int = static_cast<int>((hour - h_int) * 60.0);
  if (h_int == 0) h_int = 12;

  QString cardinal = "Facing Map Direction";
  if (deg >= 45.0 && deg < 135.0) cardinal = "North (+Y)";
  else if (deg >= 135.0 && deg < 225.0) cardinal = "West (-X)";
  else if (deg >= 225.0 && deg < 315.0) cardinal = "South (-Y)";
  else cardinal = "East (+X)";

  heading_readout_->setText(QString("Heading: %1° | %2:%3 %4")
    .arg(QString::number(deg, 'f', 1))
    .arg(h_int, 2, 10, QChar('0'))
    .arg(m_int, 2, 10, QChar('0'))
    .arg(cardinal));

  updating_ui_ = false;
}

void DockingStationPanel::onClockAngleChanged(double rad, double deg, double clock_hour)
{
  if (updating_ui_) return;

  updating_ui_ = true;
  angle_spin_->setValue(deg);

  int h_int = static_cast<int>(clock_hour);
  int m_int = static_cast<int>((clock_hour - h_int) * 60.0);
  if (h_int == 0) h_int = 12;

  QString cardinal = "Facing Map Direction";
  if (deg >= 45.0 && deg < 135.0) cardinal = "North (+Y)";
  else if (deg >= 135.0 && deg < 225.0) cardinal = "West (-X)";
  else if (deg >= 225.0 && deg < 315.0) cardinal = "South (-Y)";
  else cardinal = "East (+X)";

  heading_readout_->setText(QString("Heading: %1° | %2:%3 %4")
    .arg(QString::number(deg, 'f', 1))
    .arg(h_int, 2, 10, QChar('0'))
    .arg(m_int, 2, 10, QChar('0'))
    .arg(cardinal));

  updating_ui_ = false;

  if (auto_apply_check_->isChecked()) {
    QString key = waypoint_combo_->currentData().toString();
    if (!key.isEmpty()) {
      sendCommand(QString("set_heading %1 %2").arg(key).arg(rad, 0, 'f', 4));
    }
  }
}

void DockingStationPanel::onSpinAngleChanged(double deg)
{
  if (updating_ui_) return;
  clock_widget_->setAngleDegrees(deg);
}

void DockingStationPanel::onQuickPresetClicked(double hour)
{
  clock_widget_->setClockHour(hour);
}

void DockingStationPanel::onApplyHeadingClicked()
{
  QString key = waypoint_combo_->currentData().toString();
  if (key.isEmpty()) return;
  double rad = clock_widget_->getAngleRadians();
  sendCommand(QString("set_heading %1 %2").arg(key).arg(rad, 0, 'f', 4));
}

void DockingStationPanel::onCapturePoseClicked()
{
  new_x_spin_->setValue(current_robot_x_);
  new_y_spin_->setValue(current_robot_y_);
  clock_widget_->setAngleRadians(current_robot_yaw_);
  if (new_name_edit_->text().isEmpty()) {
    new_name_edit_->setText(QString("Table %1").arg(destinations_cache_.size()));
  }
}

void DockingStationPanel::onAddWaypointClicked()
{
  QString name = new_name_edit_->text().trimmed();
  if (name.isEmpty()) {
    name = QString("Table %1").arg(destinations_cache_.size());
  }

  // Generate safe key slug
  QString key_slug = name.toLower();
  key_slug.replace(" ", "_");
  key_slug.remove(QRegularExpression("[^a-z0-9_]"));
  if (key_slug.isEmpty()) {
    key_slug = QString("table_%1").arg(destinations_cache_.size());
  }

  double x = new_x_spin_->value();
  double y = new_y_spin_->value();
  double yaw = clock_widget_->getAngleRadians();

  QJsonObject obj;
  obj["key"] = key_slug;
  obj["label"] = name;
  obj["x"] = x;
  obj["y"] = y;
  obj["yaw"] = yaw;

  QJsonDocument doc(obj);
  QString json_cmd = QString("save_waypoint %1").arg(QString::fromUtf8(doc.toJson(QJsonDocument::Compact)));
  sendCommand(json_cmd);
}

void DockingStationPanel::onDeleteWaypointClicked()
{
  QString key = waypoint_combo_->currentData().toString();
  if (key.isEmpty()) return;
  if (key == "dock" || key == "table_1" || key == "kitchen") {
    QMessageBox::warning(this, "Protected Station", QString("Cannot delete default station '%1'.").arg(key));
    return;
  }
  sendCommand(QString("delete_waypoint %1").arg(key));
}

}  // namespace nammy_navigation

PLUGINLIB_EXPORT_CLASS(nammy_navigation::DockingStationPanel, rviz_common::Panel)
