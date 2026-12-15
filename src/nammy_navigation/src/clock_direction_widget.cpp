// Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
// Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
// Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
// Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
// License: Proprietary — All Rights Reserved (see LICENSE)

// ==============================================================================
// HOTEL SERVING ROBOT (NAMMY ROBOT) - 360° CLOCK DIRECTION WIDGET IMPLEMENTATION
// Author & Copyright: Naman Harshwal (namanharshwal@gmail.com)
// License: Proprietary - All Rights Reserved
// ==============================================================================

#include "nammy_navigation/clock_direction_widget.hpp"

#include <QPolygonF>
#include <QRadialGradient>
#include <QFont>
#include <QPen>
#include <QBrush>
#include <QColor>

namespace nammy_navigation
{

ClockDirectionWidget::ClockDirectionWidget(QWidget * parent)
: QWidget(parent)
{
  setMouseTracking(true);
  setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

double ClockDirectionWidget::getAngleDegrees() const
{
  double deg = angle_rad_ * 180.0 / M_PI;
  while (deg < 0.0) {
    deg += 360.0;
  }
  while (deg >= 360.0) {
    deg -= 360.0;
  }
  return deg;
}

double ClockDirectionWidget::getClockHour() const
{
  double deg = getAngleDegrees();
  double hour = (90.0 - deg) / 30.0;
  while (hour <= 0.0) {
    hour += 12.0;
  }
  while (hour > 12.0) {
    hour -= 12.0;
  }
  return hour;
}

void ClockDirectionWidget::setAngleRadians(double rad)
{
  double normalized = std::atan2(std::sin(rad), std::cos(rad));
  if (std::abs(normalized - angle_rad_) > 1e-4) {
    angle_rad_ = normalized;
    update();
    Q_EMIT angleChanged(angle_rad_, getAngleDegrees(), getClockHour());
  }
}

void ClockDirectionWidget::setAngleDegrees(double deg)
{
  setAngleRadians(deg * M_PI / 180.0);
}

void ClockDirectionWidget::setClockHour(double hour)
{
  double deg = 90.0 - (hour * 30.0);
  setAngleDegrees(deg);
}

void ClockDirectionWidget::paintEvent(QPaintEvent * /*event*/)
{
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing, true);

  double cx = width() / 2.0;
  double cy = height() / 2.0;
  double R = std::min(cx, cy) - 6.0;
  if (R < 15.0) return;

  // 1. Dark Cockpit Circular Background
  QRadialGradient bg(cx, cy, R);
  bg.setColorAt(0.0, QColor(15, 23, 42));   // slate-900
  bg.setColorAt(0.85, QColor(2, 6, 23));    // slate-950
  bg.setColorAt(1.0, QColor(30, 41, 59));   // slate-800
  p.setBrush(bg);
  p.setPen(QPen(QColor(56, 189, 248, 160), 2.0));  // Sky-blue border
  p.drawEllipse(QPointF(cx, cy), R, R);

  // 2. Hour Ticks and Numbers
  QFont font_hour("Monospace", 7, QFont::Bold);
  QFont font_cardinal("Monospace", 6, QFont::Bold);

  for (int h = 1; h <= 12; ++h) {
    // 12h = 90 deg, 3h = 0 deg, 6h = 270 deg, 9h = 180 deg
    double h_rad = (90.0 - (h * 30.0)) * M_PI / 180.0;
    double cos_h = std::cos(h_rad);
    double sin_h = std::sin(h_rad);

    // Screen Y is down: y = cy - r * sin_h
    double r_inner = (h % 3 == 0) ? (R * 0.84) : (R * 0.88);
    double r_outer = R * 0.94;
    QPointF p_in(cx + r_inner * cos_h, cy - r_inner * sin_h);
    QPointF p_out(cx + r_outer * cos_h, cy - r_outer * sin_h);

    if (h % 3 == 0) {
      p.setPen(QPen(QColor(56, 189, 248), 2.0));
    } else {
      p.setPen(QPen(QColor(100, 116, 139), 1.0));
    }
    p.drawLine(p_in, p_out);

    // Number text
    double r_num = R * 0.70;
    QRectF num_rect(cx + r_num * cos_h - 10.0, cy - r_num * sin_h - 7.0, 20.0, 14.0);
    p.setFont(font_hour);
    p.setPen(h % 3 == 0 ? QColor(56, 189, 248) : QColor(148, 163, 184));
    p.drawText(num_rect, Qt::AlignCenter, QString::number(h));
  }

  // 3. Subtle Cardinal Labels (N, E, S, W)
  p.setFont(font_cardinal);
  p.setPen(QColor(52, 211, 153));  // Emerald-400
  p.drawText(QRectF(cx - 8, cy - R * 0.50 - 6, 16, 12), Qt::AlignCenter, "N");
  p.drawText(QRectF(cx + R * 0.50 - 8, cy - 6, 16, 12), Qt::AlignCenter, "E");
  p.drawText(QRectF(cx - 8, cy + R * 0.50 - 6, 16, 12), Qt::AlignCenter, "S");
  p.drawText(QRectF(cx - R * 0.50 - 8, cy - 6, 16, 12), Qt::AlignCenter, "W");

  // 4. Direction Needle (Robot Front Arrow)
  double cos_a = std::cos(angle_rad_);
  double sin_a = std::sin(angle_rad_);

  double r_tip = R * 0.82;
  double tip_x = cx + r_tip * cos_a;
  double tip_y = cy - r_tip * sin_a;

  // Arrowhead wings
  double r_base = R * 0.55;
  double perp_x = -sin_a * 6.5;
  double perp_y = -cos_a * 6.5;

  QPolygonF arrow;
  arrow << QPointF(tip_x, tip_y)
        << QPointF(cx + r_base * cos_a + perp_x, cy - r_base * sin_a + perp_y)
        << QPointF(cx + r_base * cos_a - perp_x, cy - r_base * sin_a - perp_y);

  p.setBrush(QColor(245, 158, 11));  // Vibrant Amber/Gold arrow
  p.setPen(QPen(QColor(251, 191, 36), 1.5));
  p.drawPolygon(arrow);

  // Needle shaft
  p.setPen(QPen(QColor(245, 158, 11), 3.0, Qt::SolidLine, Qt::RoundCap));
  p.drawLine(QPointF(cx, cy), QPointF(cx + r_base * cos_a, cy - r_base * sin_a));

  // Center Pivot Hub
  p.setBrush(QColor(56, 189, 248));
  p.setPen(QPen(QColor(255, 255, 255), 1.5));
  p.drawEllipse(QPointF(cx, cy), 5.0, 5.0);
}

void ClockDirectionWidget::mousePressEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton) {
    is_dragging_ = true;
    updateFromMouse(event->pos());
  }
}

void ClockDirectionWidget::mouseMoveEvent(QMouseEvent * event)
{
  if (is_dragging_ || (event->buttons() & Qt::LeftButton)) {
    updateFromMouse(event->pos());
  }
}

void ClockDirectionWidget::mouseReleaseEvent(QMouseEvent * event)
{
  if (event->button() == Qt::LeftButton) {
    is_dragging_ = false;
  }
}

void ClockDirectionWidget::updateFromMouse(const QPointF & pos)
{
  double cx = width() / 2.0;
  double cy = height() / 2.0;
  double dx = pos.x() - cx;
  double dy = cy - pos.y();  // Invert screen Y to match standard cartesian

  if (std::hypot(dx, dy) >= 6.0) {
    double rad = std::atan2(dy, dx);
    setAngleRadians(rad);
  }
}

}  // namespace nammy_navigation
