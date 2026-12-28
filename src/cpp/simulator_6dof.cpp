#include "simulator_6dof.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <ranges>
#include <variant>

namespace guidance {

Quadrotor6DoF::Quadrotor6DoF(
    Eigen::Vector3d init_pos,
    Eigen::Vector3d init_vel,
    Eigen::Matrix3d init_rot,
    double mass
) noexcept
    : mass_kg(mass),
      pos(std::move(init_pos)),
      vel(std::move(init_vel)),
      rot(std::move(init_rot)),
      thrust_actual(mass * gravity) {}

void Quadrotor6DoF::step(
    double thrust_des,
    const Eigen::Vector3d& omega_des_body,
    double dt,
    const std::optional<Eigen::Vector3d>& wind_accel
) noexcept {
    const double t_cmd = std::clamp(thrust_des, min_thrust, max_thrust);
    const double alpha_t = std::min(1.0, dt / std::max(tau_thrust, 1e-4));
    thrust_actual += alpha_t * (t_cmd - thrust_actual);

    const Eigen::Vector3d w_cmd = omega_des_body.cwiseMax(-max_rate).cwiseMin(max_rate);
    const double alpha_w = std::min(1.0, dt / std::max(tau_omega, 1e-4));
    omega_body += alpha_w * (w_cmd - omega_body);

    const auto [delta_rot, _] = so3_exp_and_left_jacobian(omega_body * dt);
    rot = rot * delta_rot;

    // SVD 직교정규화로 장기 적분 부동소수점 드리프트 방지
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(rot, Eigen::ComputeFullU | Eigen::ComputeFullV);
    rot = svd.matrixU() * svd.matrixV().transpose();

    const Eigen::Vector3d thrust_world = (thrust_actual / mass_kg) * rot.col(2);
    const double speed = vel.norm();
    const Eigen::Vector3d drag_acc = -(drag_coeff / mass_kg) * speed * vel;
    const Eigen::Vector3d grav_acc(0.0, 0.0, -gravity);
    const Eigen::Vector3d wind = wind_accel.value_or(Eigen::Vector3d::Zero());

    const Eigen::Vector3d total_acc = thrust_world + grav_acc + drag_acc + wind;
    vel += total_acc * dt;
    pos += vel * dt;
}

// --- SyntheticWorldRenderer ---

SyntheticWorldRenderer::SyntheticWorldRenderer(
    int width, int height, double fx, double fy, double cx, double cy,
    const std::optional<Eigen::Matrix3d>& cam_to_body_rot, unsigned int seed
)
    : width_(width), height_(height), fx_(fx), fy_(fy), cx_(cx), cy_(cy),
      R_c_b_(cam_to_body_rot.value_or(standard_cam_to_body())) {
    std::mt19937 gen(seed);
    std::uniform_real_distribution<double> dist_x(-30.0, 120.0);
    std::uniform_real_distribution<double> dist_y(-60.0, 60.0);
    constexpr std::array<double, 5> z_choices{0.0, 0.0, 0.0, 2.0, 5.0};
    std::uniform_int_distribution<size_t> dist_z(0, z_choices.size() - 1);
    std::uniform_int_distribution<int> dist_col(55, 194);

    landmarks_.reserve(180);
    landmark_colors_.reserve(180);
    for (int i = 0; i < 180; ++i) {
        landmarks_.emplace_back(dist_x(gen), dist_y(gen), z_choices[dist_z(gen)]);
        landmark_colors_.emplace_back(dist_col(gen), dist_col(gen), dist_col(gen));
    }
}

Eigen::Vector3d SyntheticWorldRenderer::world_to_camera(
    const Eigen::Vector3d& point_world,
    const Eigen::Vector3d& self_pos,
    const Eigen::Matrix3d& self_rot
) const noexcept {
    return R_c_b_.transpose() * self_rot.transpose() * (point_world - self_pos);
}

std::optional<Eigen::Vector3d> SyntheticWorldRenderer::project_point(
    const Eigen::Vector3d& point_world,
    const Eigen::Vector3d& self_pos,
    const Eigen::Matrix3d& self_rot
) const noexcept {
    const Eigen::Vector3d p_cam = world_to_camera(point_world, self_pos, self_rot);
    if (p_cam.z() <= 0.4) {
        return std::nullopt;
    }
    const double u = fx_ * (p_cam.x() / p_cam.z()) + cx_;
    const double v = fy_ * (p_cam.y() / p_cam.z()) + cy_;
    return Eigen::Vector3d(u, v, p_cam.z());
}

bool SyntheticWorldRenderer::is_occluded_by_pillar(
    const Eigen::Vector3d& self_pos,
    const Eigen::Vector3d& target_pos,
    const ObstaclePillar& pillar
) noexcept {
    const Eigen::Vector2d p0 = self_pos.head<2>();
    const Eigen::Vector2d p1 = target_pos.head<2>();
    const Eigen::Vector2d c(pillar.x, pillar.y);
    const Eigen::Vector2d d = p1 - p0;
    const double denom = d.squaredNorm();
    if (denom < 1e-9) {
        return false;
    }
    const double t = std::clamp((c - p0).dot(d) / denom, 0.0, 1.0);
    if (t <= 0.02 || t >= 0.98) {
        return false;
    }
    const Eigen::Vector2d closest = p0 + t * d;
    if ((closest - c).norm() > pillar.radius) {
        return false;
    }
    const double z_at_t = self_pos.z() + t * (target_pos.z() - self_pos.z());
    return pillar.z_min <= z_at_t && z_at_t <= pillar.z_max;
}

std::tuple<cv::Mat, std::vector<Detection2D>, bool> SyntheticWorldRenderer::render_and_detect(
    const Eigen::Vector3d& self_pos,
    const Eigen::Matrix3d& self_rot,
    const Eigen::Vector3d& target_pos,
    double target_real_width,
    std::span<const ObstaclePillar> obstacles,
    double pixel_noise_std,
    std::mt19937* rng
) const {
    const Eigen::Vector3d up_cam = R_c_b_.transpose() * self_rot.transpose() * Eigen::Vector3d::UnitZ();
    const double a_u = up_cam.x() / fx_;
    const double b_v = up_cam.y() / fy_;
    const double c_0 = up_cam.z() - a_u * cx_ - b_v * cy_;

    cv::Mat frame(height_, width_, CV_8UC3);
    const cv::Vec3b sky_bgr(205, 170, 125);
    const cv::Vec3b gnd_bgr(68, 92, 65);

    for (int v = 0; v < height_; ++v) {
        auto* row_ptr = frame.ptr<cv::Vec3b>(v);
        const double base = b_v * v + c_0;
        for (int u = 0; u < width_; ++u) {
            row_ptr[u] = ((a_u * u + base) > 0.0) ? sky_bgr : gnd_bgr;
        }
    }

    // 지면 투시 격자선
    for (int gx = -20; gx <= 100; gx += 10) {
        const auto p1 = project_point({static_cast<double>(gx), -50.0, 0.0}, self_pos, self_rot);
        const auto p2 = project_point({static_cast<double>(gx),  50.0, 0.0}, self_pos, self_rot);
        if (p1 && p2) {
            cv::line(frame, cv::Point(static_cast<int>(p1->x()), static_cast<int>(p1->y())),
                     cv::Point(static_cast<int>(p2->x()), static_cast<int>(p2->y())), cv::Scalar(86, 114, 82), 1);
        }
    }
    for (int gy = -50; gy <= 50; gy += 10) {
        const auto p1 = project_point({-20.0, static_cast<double>(gy), 0.0}, self_pos, self_rot);
        const auto p2 = project_point({100.0, static_cast<double>(gy), 0.0}, self_pos, self_rot);
        if (p1 && p2) {
            cv::line(frame, cv::Point(static_cast<int>(p1->x()), static_cast<int>(p1->y())),
                     cv::Point(static_cast<int>(p2->x()), static_cast<int>(p2->y())), cv::Scalar(86, 114, 82), 1);
        }
    }

    // 배경 랜드마크 렌더링 (Masked GMC 광학 흐름 특징점용)
    for (size_t i = 0; i < landmarks_.size(); ++i) {
        const auto proj = project_point(landmarks_[i], self_pos, self_rot);
        if (!proj) continue;
        const double u = proj->x(), v = proj->y(), z = proj->z();
        if (-30.0 <= u && u <= width_ + 30.0 && -30.0 <= v && v <= height_ + 30.0) {
            const int size = std::clamp(static_cast<int>(120.0 / std::max(z, 1.0)), 2, 18);
            cv::rectangle(frame, cv::Point(static_cast<int>(u - size), static_cast<int>(v - size)),
                          cv::Point(static_cast<int>(u + size), static_cast<int>(v + size)), landmark_colors_[i], -1);
        }
    }

    struct TargetDraw { Eigen::Vector3d proj; };
    struct PillarDraw { ObstaclePillar obs; Eigen::Vector3d proj; };
    struct DrawItem {
        double depth;
        std::variant<TargetDraw, PillarDraw> payload;
    };

    std::vector<DrawItem> draw_items;
    bool occluded = false;

    if (const auto tgt_proj = project_point(target_pos, self_pos, self_rot); tgt_proj.has_value()) {
        draw_items.push_back({tgt_proj->z(), TargetDraw{*tgt_proj}});
    }

    for (const auto& obs : obstacles) {
        if (is_occluded_by_pillar(self_pos, target_pos, obs)) {
            occluded = true;
        }
        const Eigen::Vector3d c_pt = obs.center_at_z(self_pos.z());
        if (const auto obs_proj = project_point(c_pt, self_pos, self_rot); obs_proj.has_value()) {
            draw_items.push_back({obs_proj->z(), PillarDraw{obs, *obs_proj}});
        }
    }

    // Painter's algorithm (원거리 -> 근거리 정렬)
    std::ranges::sort(draw_items, std::ranges::greater{}, &DrawItem::depth);

    std::vector<Detection2D> detections;
    std::normal_distribution<double> noise_dist(0.0, pixel_noise_std);

    for (const auto& item : draw_items) {
        if (const auto* p_draw = std::get_if<PillarDraw>(&item.payload)) {
            const double u_o = p_draw->proj.x();
            const double z_o = p_draw->proj.z();
            const int half_w = std::max(4, static_cast<int>(fx_ * p_draw->obs.radius / std::max(z_o, 0.5)));
            const auto top_proj = project_point({p_draw->obs.x, p_draw->obs.y, p_draw->obs.z_max}, self_pos, self_rot);
            const auto bot_proj = project_point({p_draw->obs.x, p_draw->obs.y, p_draw->obs.z_min}, self_pos, self_rot);
            const int y_top = top_proj ? static_cast<int>(top_proj->y()) : 0;
            const int y_bot = bot_proj ? static_cast<int>(bot_proj->y()) : height_ - 1;

            const int x1 = std::max(0, static_cast<int>(u_o - half_w));
            const int x2 = std::min(width_ - 1, static_cast<int>(u_o + half_w));
            const int y1 = std::max(0, std::min(y_top, y_bot));
            const int y2 = std::min(height_ - 1, std::max(y_top, y_bot));
            if (x2 > x1 && y2 > y1) {
                cv::rectangle(frame, cv::Point(x1, y1), cv::Point(x2, y2), p_draw->obs.color_bgr, -1);
                cv::rectangle(frame, cv::Point(x1, y1), cv::Point(x2, y2), cv::Scalar(30, 30, 50), 2);
            }
        } else if (const auto* t_draw = std::get_if<TargetDraw>(&item.payload)) {
            const double u_t = t_draw->proj.x();
            const double v_t = t_draw->proj.y();
            const double z_t = t_draw->proj.z();
            const double w_px = fx_ * target_real_width / std::max(z_t, 0.5);
            const double h_px = w_px * 0.65;

            if (0.0 <= u_t && u_t <= width_ && 0.0 <= v_t && v_t <= height_) {
                const int rad_x = std::max(3, static_cast<int>(w_px * 0.5));
                const int rad_y = std::max(2, static_cast<int>(h_px * 0.5));
                cv::ellipse(frame, cv::Point(static_cast<int>(u_t), static_cast<int>(v_t)),
                            cv::Size(rad_x, rad_y), 0, 0, 360, cv::Scalar(30, 220, 255), -1);
                cv::ellipse(frame, cv::Point(static_cast<int>(u_t), static_cast<int>(v_t)),
                            cv::Size(rad_x, rad_y), 0, 0, 360, cv::Scalar(0, 80, 200), 2);

                if (!occluded) {
                    const double nu = (rng != nullptr) ? noise_dist(*rng) : 0.0;
                    const double nv = (rng != nullptr) ? noise_dist(*rng) : 0.0;
                    const double nw = (rng != nullptr) ? noise_dist(*rng) * 0.5 : 0.0;
                    detections.push_back({
                        u_t + nu,
                        v_t + nv,
                        std::max(2.0, w_px + nw),
                        std::max(2.0, h_px),
                        0.94,
                        0
                    });
                }
            }
        }
    }

    return {frame, detections, occluded};
}

// --- SensorLatencyBuffer ---

SensorLatencyBuffer::SensorLatencyBuffer(int latency_steps) noexcept
    : latency_steps_(static_cast<size_t>(std::max(0, latency_steps))) {}

std::pair<cv::Mat, std::vector<Detection2D>> SensorLatencyBuffer::push_and_pop(
    cv::Mat frame_bgr,
    std::vector<Detection2D> detections
) {
    queue_.emplace_back(std::move(frame_bgr), std::move(detections));
    if (queue_.size() > latency_steps_) {
        auto item = std::move(queue_.front());
        queue_.pop_front();
        return item;
    }
    return {queue_.back().first, {}};
}

} // namespace guidance
