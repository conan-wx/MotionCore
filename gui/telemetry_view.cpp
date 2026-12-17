#include "telemetry_view.hpp"

#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>

TelemetryView::TelemetryView(QWidget* parent) : QWidget(parent) {
    setMinimumSize(420, 300);
    setAutoFillBackground(true);
}

void TelemetryView::append(const GuiSnapshot& snapshot) {
    samples_.push_back({snapshot.time_s, snapshot.x_mm, snapshot.y_mm, snapshot.z_mm,
                        snapshot.vx_mm_s, snapshot.vy_mm_s, snapshot.vz_mm_s,
                        snapshot.ax_mm_s2, snapshot.ay_mm_s2, snapshot.az_mm_s2,
                        snapshot.following_error_mm,
                        std::hypot(snapshot.drive_x_n, std::hypot(snapshot.drive_y_n, snapshot.drive_z_n))});
    if (samples_.size() > 10000) samples_.remove(0, samples_.size() - 10000);
    update();
}

void TelemetryView::set_metric(const QString& metric) {
    metric_ = metric;
    update();
}

void TelemetryView::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor(24, 28, 34));
    painter.setRenderHint(QPainter::Antialiasing);
    const QRectF plot = rect().adjusted(48, 24, -24, -42);
    painter.setPen(QPen(QColor(100, 110, 120), 1));
    painter.drawRect(plot);
    painter.setPen(Qt::white);
    const bool velocity_metric = metric_.contains("velocity", Qt::CaseInsensitive);
    const bool acceleration_metric = metric_.contains("acceleration", Qt::CaseInsensitive);
    const bool error_metric = metric_.contains("error", Qt::CaseInsensitive);
    const bool drive_metric = metric_.contains("drive", Qt::CaseInsensitive);
    const QString title = velocity_metric ? "速度（mm/s）" :
                          acceleration_metric ? "加速度（mm/s²）" :
                          error_metric ? "跟随误差（mm）" :
                          drive_metric ? "合驱动力（N）" : "位置（mm）";
    painter.drawText(12, 18, title);
    if (samples_.size() < 2) return;
    double max_time = samples_.back().time;
    double min_time = samples_.front().time;
    if (max_time <= min_time) max_time = min_time + 1.0;
    auto value = [&](const Sample& s, int axis) {
        if (velocity_metric) return axis == 0 ? s.vx : (axis == 1 ? s.vy : s.vz);
        if (acceleration_metric) return axis == 0 ? s.ax : (axis == 1 ? s.ay : s.az);
        if (error_metric) return s.error;
        if (drive_metric) return s.drive;
        return axis == 0 ? s.x : (axis == 1 ? s.y : s.z);
    };
    double min_value = 0.0, max_value = 1.0;
    for (const auto& s : samples_) for (int axis = 0; axis < (error_metric || drive_metric ? 1 : 3); ++axis) {
        min_value = std::min(min_value, value(s, axis));
        max_value = std::max(max_value, value(s, axis));
    }
    if (std::abs(max_value - min_value) < 1e-9) max_value = min_value + 1.0;
    const auto map = [&](const Sample& s, double v) {
        const double x = plot.left() + (s.time - min_time) / (max_time - min_time) * plot.width();
        const double y = plot.bottom() - (v - min_value) / (max_value - min_value) * plot.height();
        return QPointF(x, y);
    };
    const QPen pens[] = {QPen(QColor(235, 90, 90), 2), QPen(QColor(90, 190, 255), 2),
                         QPen(QColor(100, 230, 130), 2)};
    const int count = (error_metric || drive_metric) ? 1 : 3;
    for (int tick = 0; tick <= 4; ++tick) {
        const double f = tick / 4.0;
        const double px = plot.left() + f * plot.width();
        const double py = plot.bottom() - f * plot.height();
        painter.setPen(QColor(56, 65, 74));
        painter.drawLine(QPointF(px, plot.top()), QPointF(px, plot.bottom()));
        painter.drawLine(QPointF(plot.left(), py), QPointF(plot.right(), py));
        painter.setPen(QColor(205, 214, 222));
        painter.drawText(QRectF(px - 22, plot.bottom(), 44, 17), Qt::AlignCenter,
                         QString::number(min_time + f * (max_time - min_time), 'g', 3));
        painter.drawText(QRectF(0, py - 9, plot.left() - 4, 18),
                         Qt::AlignRight | Qt::AlignVCenter,
                         QString::number(min_value + f * (max_value - min_value), 'g', 3));
    }
    for (int axis = 0; axis < count; ++axis) {
        if (count == 3) {
            const double x = plot.right() - 168 + 56 * axis;
            painter.setPen(pens[axis]);
            painter.drawLine(QPointF(x, 13), QPointF(x + 12, 13));
            painter.setPen(Qt::white);
            painter.drawText(QPointF(x + 17, 18), QString("%1 轴").arg(QChar::fromLatin1("XYZ"[axis])));
        }
        QPainterPath path(map(samples_.front(), value(samples_.front(), axis)));
        for (int i = 1; i < samples_.size(); ++i) path.lineTo(map(samples_[i], value(samples_[i], axis)));
        painter.setPen(pens[axis]); painter.drawPath(path);
    }
    painter.setPen(Qt::white);
    painter.drawText(QRectF(plot.left(), plot.bottom() + 16, plot.width(), 20),
                     Qt::AlignCenter, "时间（s）");
}

