// Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
// Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
// Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
// Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
// License: Proprietary — All Rights Reserved (see LICENSE)

// ==============================================================================
// HOTEL SERVING ROBOT (NAMMY ROBOT) - 360° CLOCK DIRECTION WIDGET
// Author & Copyright: Naman Harshwal (namanharshwal@gmail.com)
// License: Proprietary - All Rights Reserved
// ==============================================================================

#ifndef NAMMY_NAVIGATION__CLOCK_DIRECTION_WIDGET_HPP_
#define NAMMY_NAVIGATION__CLOCK_DIRECTION_WIDGET_HPP_

#include <QWidget>
#include <QPainter>
#include <QMouseEvent>
#include <cmath>

namespace nammy_navigation
{

/**
 * @brief Interactive 360-degree Clock & Robot Heading Selector.
 *
 * Provides a circular analog clock dial with 12 hour markers (12, 1..11)
 * and cardinal orientations (N, E, S, W).
 * Allows dragging or clicking anywhere on the circle to set the exact
 * 360-degree heading direction for the robot front.
 *
 * Coordinate Convention (Aligned with RViz Top-Down Map View):
 * - 12 o'clock (Top)    = North / Map +Y (90°)
 * - 3 o'clock  (Right)  = East  / Map +X (0°)
 * - 6 o'clock  (Bottom) = South / Map -Y (270° / -90°)
 * - 9 o'clock  (Left)   = West  / Map -X (180°)
 */
class ClockDirectionWidget : public QWidget
{
  Q_OBJECT

public:
  explicit ClockDirectionWidget(QWidget * parent = nullptr);
  virtual ~ClockDirectionWidget() override = default;

  double getAngleRadians() const { return angle_rad_; }
  double getAngleDegrees() const;
  double getClockHour() const;

public Q_SLOTS:
  void setAngleRadians(double rad);
  void setAngleDegrees(double deg);
  void setClockHour(double hour);

Q_SIGNALS:
  void angleChanged(double rad, double deg, double clock_hour);

protected:
  void paintEvent(QPaintEvent * event) override;
  void mousePressEvent(QMouseEvent * event) override;
  void mouseMoveEvent(QMouseEvent * event) override;
  void mouseReleaseEvent(QMouseEvent * event) override;
  QSize sizeHint() const override { return QSize(140, 140); }
  QSize minimumSizeHint() const override { return QSize(110, 110); }

private:
  void updateFromMouse(const QPointF & pos);

  double angle_rad_{0.0};  // Radians in map frame: 0 = +X (East / 3 o'clock)
  bool is_dragging_{false};
};

}  // namespace nammy_navigation

#endif  // NAMMY_NAVIGATION__CLOCK_DIRECTION_WIDGET_HPP_
