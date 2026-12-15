// Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
// Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
// Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
// Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
// License: Proprietary — All Rights Reserved (see LICENSE)

#include "nammy_navigation/camera_panel.hpp"

#include <rviz_common/display_context.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace nammy_navigation
{

CameraPanel::CameraPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  setupUI();

  connect(this, &CameraPanel::imageSignal, this, &CameraPanel::onImageReceived);
  connect(this, &CameraPanel::summarySignal, this, &CameraPanel::onSummaryReceived);
}

CameraPanel::~CameraPanel()
{
}

void CameraPanel::setupUI()
{
  QVBoxLayout * main_layout = new QVBoxLayout(this);
  main_layout->setContentsMargins(6, 6, 6, 6);
  main_layout->setSpacing(6);

  QGroupBox * cam_box = new QGroupBox("LIVE SIMULATION VISION", this);
  cam_box->setStyleSheet("QGroupBox { font-weight: bold; color: #38bdf8; border: 1px solid #1e293b; border-radius: 4px; margin-top: 6px; padding-top: 10px; } QGroupBox::title { subcontrol-origin: margin; left: 8px; }");
  QVBoxLayout * cam_layout = new QVBoxLayout(cam_box);
  cam_layout->setSpacing(4);

  cam_display_ = new QLabel(cam_box);
  cam_display_->setAlignment(Qt::AlignCenter);
  cam_display_->setMinimumSize(240, 160);
  cam_display_->setStyleSheet("background-color: #020617; border: 1px solid #1e293b; border-radius: 4px; color: #64748b; font-size: 10px;");
  cam_display_->setText("📷 INITIALIZING VISION STREAM...");
  cam_layout->addWidget(cam_display_);

  QHBoxLayout * btn_row = new QHBoxLayout();
  btn_row->setSpacing(4);

  feed_toggle_btn_ = new QPushButton("👁️ AI Seg Feed", cam_box);
  feed_toggle_btn_->setStyleSheet("background-color: #0369a1; color: #e0f2fe; border: 1px solid #38bdf8; font-size: 9px; font-weight: bold; padding: 3px 6px; border-radius: 3px;");
  connect(feed_toggle_btn_, &QPushButton::clicked, this, &CameraPanel::toggleFeed);
  btn_row->addWidget(feed_toggle_btn_);

  vision_badge_ = new QLabel("🟢 SIM VISION", cam_box);
  vision_badge_->setAlignment(Qt::AlignCenter);
  vision_badge_->setFont(QFont("Monospace", 8, QFont::Bold));
  vision_badge_->setStyleSheet("background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; border-radius: 3px; padding: 2px 4px;");
  btn_row->addWidget(vision_badge_);
  cam_layout->addLayout(btn_row);

  summary_label_ = new QLabel("👥 Guests: 0 | 🍽️ Dining: 0 | 🧳 Bags: 0 | 🪑 Furn: 0", cam_box);
  summary_label_->setAlignment(Qt::AlignCenter);
  summary_label_->setFont(QFont("Monospace", 7));
  summary_label_->setStyleSheet("color: #94a3b8; padding: 1px;");
  cam_layout->addWidget(summary_label_);

  main_layout->addWidget(cam_box);
  main_layout->addStretch();
}

void CameraPanel::onInitialize()
{
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  if (!node_) {
    return;
  }

  // Subscribe to segmented and raw camera feeds
  seg_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
    "/camera/image_segmented", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      processImageMsg(msg, true);
    });

  raw_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
    "/camera/image_raw", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Image::SharedPtr msg) {
      processImageMsg(msg, false);
    });

  summary_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "/vision/hotel_summary", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) {
      Q_EMIT summarySignal(QString::fromStdString(msg->data));
    });
}

void CameraPanel::toggleFeed()
{
  show_segmented_ = !show_segmented_;
  if (show_segmented_) {
    feed_toggle_btn_->setText("👁️ AI Seg Feed");
    feed_toggle_btn_->setStyleSheet("background-color: #0369a1; color: #e0f2fe; border: 1px solid #38bdf8; font-size: 9px; font-weight: bold; padding: 3px 6px; border-radius: 3px;");
  } else {
    feed_toggle_btn_->setText("📷 Raw Camera");
    feed_toggle_btn_->setStyleSheet("background-color: #334155; color: #cbd5e1; border: 1px solid #64748b; font-size: 9px; font-weight: bold; padding: 3px 6px; border-radius: 3px;");
  }
}

void CameraPanel::processImageMsg(const sensor_msgs::msg::Image::SharedPtr & msg, bool is_seg)
{
  auto now = std::chrono::steady_clock::now();
  if (is_seg) {
    last_seg_time_ = now;
    if (!show_segmented_) return;
  } else {
    // If segmented requested and arriving within 2s, skip raw
    if (show_segmented_ && std::chrono::duration_cast<std::chrono::milliseconds>(now - last_seg_time_).count() < 2000) {
      return;
    }
  }

  // Throttle GUI updates to ~20 FPS
  if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_img_time_).count() < 45) {
    return;
  }
  last_img_time_ = now;

  QImage::Format fmt = QImage::Format_RGB888;
  if (msg->encoding == "bgr8") {
    fmt = QImage::Format_BGR888;
  } else if (msg->encoding == "rgb8") {
    fmt = QImage::Format_RGB888;
  } else {
    return;
  }

  QImage qimg(msg->data.data(), msg->width, msg->height, msg->step, fmt);
  Q_EMIT imageSignal(qimg.copy());
}

void CameraPanel::onImageReceived(const QImage & img)
{
  if (cam_display_->width() <= 0 || cam_display_->height() <= 0) return;
  QPixmap pixmap = QPixmap::fromImage(img).scaled(
    cam_display_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation
  );
  cam_display_->setPixmap(pixmap);
}

void CameraPanel::onSummaryReceived(const QString & summary_json)
{
  QJsonDocument doc = QJsonDocument::fromJson(summary_json.toUtf8());
  if (!doc.isObject()) return;
  QJsonObject obj = doc.object();

  double fps = obj.value("fps").toDouble();
  int guests = obj.value("guest_count").toInt();
  int dining = obj.value("dining_count").toInt();
  int luggage = obj.value("luggage_count").toInt();
  int furn = obj.value("furniture_count").toInt();
  bool alert = obj.value("guest_in_immediate_path").toBool();

  if (alert) {
    vision_badge_->setText("⚠️ GUEST ALERT");
    vision_badge_->setStyleSheet("background-color: #7f1d1d; color: #fecaca; border: 1px solid #ef4444; border-radius: 3px; font-weight: bold; font-size: 8px; padding: 2px 4px;");
  } else {
    vision_badge_->setText(QString("🟢 YOLO11 (%1 FPS)").arg(static_cast<int>(fps)));
    vision_badge_->setStyleSheet("background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; border-radius: 3px; font-weight: bold; font-size: 8px; padding: 2px 4px;");
  }

  summary_label_->setText(QString("👥 %1 Guests | 🍽️ %2 Dining | 🧳 %3 Bags | 🪑 %4 Furn").arg(guests).arg(dining).arg(luggage).arg(furn));
}

}  // namespace nammy_navigation

PLUGINLIB_EXPORT_CLASS(nammy_navigation::CameraPanel, rviz_common::Panel)
