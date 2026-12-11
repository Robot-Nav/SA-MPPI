#include "rc_esdf.h"

#include <algorithm>
#include <cmath>
#include <limits>

#ifdef RC_ESDF_VISUALIZE
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
#endif

namespace
{
double cross(const Eigen::Vector2d& a, const Eigen::Vector2d& b)
{
    return a.x() * b.y() - a.y() * b.x();
}

bool segmentsIntersect(const Eigen::Vector2d& a, const Eigen::Vector2d& b,
                       const Eigen::Vector2d& c, const Eigen::Vector2d& d)
{
    if ((a.cwiseMax(b).array() < c.cwiseMin(d).array()).any() ||
        (c.cwiseMax(d).array() < a.cwiseMin(b).array()).any()) {
        return false;
    }
    const double c_side = cross(b - a, c - a);
    const double d_side = cross(b - a, d - a);
    const double a_side = cross(d - c, a - c);
    const double b_side = cross(d - c, b - c);
    return ((c_side <= 0 && d_side >= 0) || (d_side <= 0 && c_side >= 0)) &&
           ((a_side <= 0 && b_side >= 0) || (b_side <= 0 && a_side >= 0));
}
}

void RcEsdfMap::initialize(double width_m, double height_m, double resolution)
{
    width_m_ = width_m;
    height_m_ = height_m;
    resolution_ = resolution;
}

void RcEsdfMap::generateFromPolygon(const std::vector<Eigen::Vector2d>& polygon)
{
    edges_.clear();
    std::vector<Eigen::Vector2d> vertices;
    vertices.reserve(polygon.size());
    for (const auto& p : polygon) {
        if (!p.allFinite()) return;
        if (vertices.empty() || p != vertices.back()) vertices.push_back(p);
    }
    if (vertices.size() > 1 && vertices.front() == vertices.back()) vertices.pop_back();
    const size_t n = vertices.size();
    if (n < 3) return;

    double area = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const auto& a = vertices[i];
        const auto& b = vertices[(i + 1) % n];
        const Eigen::Vector2d incoming = a - vertices[(i + n - 1) % n];
        const Eigen::Vector2d outgoing = b - a;
        if (cross(incoming, outgoing) == 0.0 && incoming.dot(outgoing) < 0.0) return;
        area += cross(a - vertices.front(), b - vertices.front());
        for (size_t j = i + 2; j < n; ++j) {
            if (i == 0 && j == n - 1) continue;
            if (segmentsIntersect(a, b, vertices[j], vertices[(j + 1) % n])) return;
        }
    }
    if (!std::isfinite(area) || area == 0.0) return;
    const double winding = std::copysign(1.0, area);
    for (size_t i = 0; i < n; ++i) {
        const auto& a = vertices[i];
        const auto& b = vertices[(i + 1) % n];
        const Eigen::Vector2d delta = b - a;
        const double length_sq = delta.squaredNorm();
        if (!std::isfinite(length_sq) || length_sq == 0.0) {
            edges_.clear();
            return;
        }
        const Eigen::Vector2d normal =
            (winding / std::sqrt(length_sq)) * Eigen::Vector2d(delta.y(), -delta.x());
        edges_.push_back({a, b, delta, normal, 1.0 / length_sq});
    }
}

bool RcEsdfMap::query(const Eigen::Vector2d& p, double& dist, Eigen::Vector2d& grad) const
{
    dist = std::numeric_limits<double>::infinity();
    grad.setZero();
    if (!ready() || !p.allFinite()) return false;

    bool inside = false;
    double best_sq = std::numeric_limits<double>::infinity();
    Eigen::Vector2d offset = Eigen::Vector2d::Zero();
    Eigen::Vector2d normal = Eigen::Vector2d::Zero();
    for (const auto& edge : edges_) {
        const Eigen::Vector2d rel = p - edge.start;
        const double t = std::clamp(rel.dot(edge.delta) * edge.inv_length_sq, 0.0, 1.0);
        const Eigen::Vector2d diff = rel - t * edge.delta;
        const double distance_sq = diff.squaredNorm();
        if (distance_sq < best_sq) {
            best_sq = distance_sq;
            offset = diff;
            normal = edge.normal;
        }
        if ((edge.start.y() > p.y()) != (edge.end.y() > p.y()) &&
            rel.x() < (rel.y() / edge.delta.y()) * edge.delta.x()) {
            inside = !inside;
        }
    }
    if (!std::isfinite(best_sq)) return false;

    if (best_sq == 0.0) {
        dist = 0.0;
        grad = normal;
    } else {
        dist = (inside ? -1.0 : 1.0) * std::sqrt(best_sq);
        grad = offset / dist;
    }
    return true;
}

void RcEsdfMap::visualizeEsdf(const std::vector<Eigen::Vector2d>& footprint)
{
#ifdef RC_ESDF_VISUALIZE
    if (!ready() || !(resolution_ > 0.0)) return;
    const double columns = std::ceil(width_m_ / resolution_);
    const double rows = std::ceil(height_m_ / resolution_);
    if (!(columns >= 1 && columns <= 2048 && rows >= 1 && rows <= 2048)) return;

    const int cols = static_cast<int>(columns);
    const int height = static_cast<int>(rows);
    const int scale = std::clamp(1000 / std::max(cols, height), 1, 12);
    const Eigen::Vector2d origin(-width_m_ / 2.0, -height_m_ / 2.0);
    cv::Mat field(height, cols, CV_64F);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < cols; ++x) {
            Eigen::Vector2d grad;
            query(origin + resolution_ * Eigen::Vector2d(x + 0.5, height - y - 0.5),
                  field.at<double>(y, x), grad);
        }
    }

    double min_dist, max_dist;
    cv::minMaxLoc(field, &min_dist, &max_dist);
    cv::Mat colors(height, cols, CV_8UC3);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < cols; ++x) {
            const double dist = field.at<double>(y, x);
            const auto intensity = cv::saturate_cast<uchar>(
                255.0 * std::abs(dist) / std::max(1e-6, dist < 0 ? -min_dist : max_dist));
            colors.at<cv::Vec3b>(y, x) = dist < 0 ? cv::Vec3b(0, 0, intensity)
                                                  : cv::Vec3b(0, intensity, 0);
        }
    }

    cv::Mat image;
    cv::resize(colors, image, {}, scale, scale, cv::INTER_NEAREST);
    const auto toPixel = [&](const Eigen::Vector2d& p) {
        const Eigen::Vector2d cell = (p - origin) / resolution_;
        return cv::Point(cvRound(cell.x() * scale), cvRound((height - cell.y()) * scale));
    };

    for (size_t i = 0; i < footprint.size(); ++i) {
        cv::line(image, toPixel(footprint[i]), toPixel(footprint[(i + 1) % footprint.size()]),
                 cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    }

    const int stride = std::max(2, 24 / scale);
    for (int y = 0; y < height; y += stride) {
        for (int x = 0; x < cols; x += stride) {
            const Eigen::Vector2d p = origin + resolution_ * Eigen::Vector2d(x + 0.5, y + 0.5);
            double dist;
            Eigen::Vector2d grad;
            if (query(p, dist, grad)) {
                cv::arrowedLine(image, toPixel(p), toPixel(p + resolution_ * grad),
                                cv::Scalar(200, 200, 200), 1);
            }
        }
    }
    cv::imshow("RC-ESDF Normalized View", image);
    cv::waitKey(0);
#else
    (void)footprint;
#endif
}
