#include "trajectory_view.hpp"

#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>

#include <algorithm>
#include <cmath>

TrajectoryView::TrajectoryView(QWidget* parent) : QWidget(parent) {
    setMinimumSize(420, 300);
    setAutoFillBackground(true);
}

void TrajectoryView::append(double x_ref, double y_ref, double x_actual, double y_actual) {
    reference_.push_back({x_ref, y_ref});
    actual_.push_back({x_actual, y_actual});
    if (reference_.size() > 10000) {
        reference_.remove(0, reference_.size() - 10000);
        actual_.remove(0, actual_.size() - 10000);
    }
    update();
}

void TrajectoryView::clear() {
    reference_.clear();
    actual_.clear();
    update();
}

void TrajectoryView::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor(24, 28, 34));
    painter.setRenderHint(QPainter::Antialiasing);
    const QRectF plot = rect().adjusted(48, 24, -24, -42);
    painter.setPen(QPen(QColor(100, 110, 120), 1));
    painter.drawRect(plot);
    painter.setPen(Qt::white);
    painter.drawText(12, 18, "水平面轨迹（mm）");
    painter.drawText(QRectF(plot.left(), plot.bottom() + 16, plot.width(), 20),
                     Qt::AlignCenter, "X 轴（mm）");
    painter.drawText(8, 38, "Y");
    if (reference_.isEmpty()) return;
    double min_x = 0.0, max_x = 1.0, min_y = 0.0, max_y = 1.0;
    auto grow = [&](const QVector<Point>& points) {
        for (const auto& point : points) {
            min_x = std::min(min_x, point.x); max_x = std::max(max_x, point.x);
            min_y = std::min(min_y, point.y); max_y = std::max(max_y, point.y);
        }
    };
    grow(reference_); grow(actual_);
    const double margin_x = std::max(1.0, (max_x - min_x) * .1);
    const double margin_y = std::max(1.0, (max_y - min_y) * .1);
    min_x -= margin_x; max_x += margin_x; min_y -= margin_y; max_y += margin_y;
    // The same screen distance must mean the same travel on either axis.
    const double scale = std::min(plot.width() / (max_x - min_x),
                                  plot.height() / (max_y - min_y));
    const auto map = [&](const Point& p) {
        return QPointF(plot.center().x() + (p.x - (min_x + max_x) / 2.0) * scale,
                       plot.center().y() - (p.y - (min_y + max_y) / 2.0) * scale);
    };
    const auto tick_unit = [](double desired) {
        const double power = std::pow(10.0, std::floor(std::log10(desired)));
        const double step = desired / power;
        return power * (step <= 1.0 ? 1.0 : step <= 2.0 ? 2.0 : step <= 5.0 ? 5.0 : 10.0);
    };
    const double tick = tick_unit(64.0 / scale);
    const double left = (min_x + max_x) / 2.0 - plot.width() / (2.0 * scale);
    const double right = left + plot.width() / scale;
    const double bottom = (min_y + max_y) / 2.0 - plot.height() / (2.0 * scale);
    const double top = bottom + plot.height() / scale;
    for (double x = std::ceil(left / tick) * tick; x <= right; x += tick) {
        const double px = map({x, 0.0}).x();
        painter.setPen(QColor(56, 65, 74));
        painter.drawLine(QPointF(px, plot.top()), QPointF(px, plot.bottom()));
        painter.setPen(QColor(205, 214, 222));
        painter.drawText(QRectF(px - 24, plot.bottom(), 48, 17), Qt::AlignCenter,
                         QString::number(x == 0.0 ? 0.0 : x, 'g', 3));
    }
    for (double y = std::ceil(bottom / tick) * tick; y <= top; y += tick) {
        const double py = map({0.0, y}).y();
        painter.setPen(QColor(56, 65, 74));
        painter.drawLine(QPointF(plot.left(), py), QPointF(plot.right(), py));
        painter.setPen(QColor(205, 214, 222));
        painter.drawText(QRectF(0, py - 9, plot.left() - 4, 18),
                         Qt::AlignRight | Qt::AlignVCenter,
                         QString::number(y == 0.0 ? 0.0 : y, 'g', 3));
    }
    auto draw = [&](const QVector<Point>& points, const QPen& pen) {
        if (points.size() < 2) return;
        QPainterPath path(map(points.front()));
        for (int i = 1; i < points.size(); ++i) path.lineTo(map(points[i]));
        painter.setPen(pen); painter.drawPath(path);
    };
    const QPen reference_pen(QColor(80, 180, 255), 3, Qt::DashLine);
    const QPen actual_pen(QColor(80, 230, 130), 1.5);
    draw(reference_, reference_pen);
    draw(actual_, actual_pen);
    for (int i = 0; i < 2; ++i) {
        const double x = plot.right() - 178 + 89 * i;
        painter.setPen(i == 0 ? reference_pen : actual_pen);
        painter.drawLine(QPointF(x, 13), QPointF(x + 17, 13));
        painter.setPen(Qt::white);
        painter.drawText(QPointF(x + 22, 18), i == 0 ? "参考轨迹" : "实际轨迹");
    }
}
