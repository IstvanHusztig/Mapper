#include "camera.h"

#include <Eigen/Geometry>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>

namespace
{
    constexpr float field_of_view_deg = 60.0f; // vertical
    constexpr float near_m = 0.01f;
    constexpr float far_m = 10000.0f;
    constexpr float ortho_depth_m = 100000.0f; // half the depth drawn in orthographic projection
    constexpr float transition_speed = 1.0f;   // higher is faster

    constexpr float radians(float degrees) { return degrees * 3.14159265358979f / 180.0f; }
}

namespace
{
    Eigen::Matrix3f rotation_of(const Camera::Pose &pose, bool lock_z)
    {
        const float about_x = lock_z ? -90.0f : pose.rotate_x_deg;
        return (Eigen::AngleAxisf(radians(about_x), Eigen::Vector3f::UnitX()) *
                Eigen::AngleAxisf(radians(pose.rotate_y_deg), Eigen::Vector3f::UnitZ()))
            .toRotationMatrix();
    }

    // the same view (c + t + R (p - c) for every point p) around another centre: t' = t + (I - R) (c - c')
    void move_center(Camera::Pose &pose, const Eigen::Vector3f &center, bool lock_z)
    {
        const Eigen::Vector3f shift = pose.rotation_center - center;
        pose.translation += shift - rotation_of(pose, lock_z) * shift;
        pose.rotation_center = center;
    }
}

Eigen::Matrix3f Camera::rotation() const
{
    return rotation_of(pose_, lock_z_);
}

Eigen::Matrix4f Camera::view() const
{
    Eigen::Affine3f view = Eigen::Affine3f::Identity();
    view.translate(pose_.rotation_center);
    view.translate(pose_.translation);
    view.rotate(rotation());
    view.translate(-pose_.rotation_center);
    return view.matrix();
}

Eigen::Matrix4f Camera::projection(float width, float height) const
{
    const float ratio = width / height;
    Eigen::Matrix4f projection = Eigen::Matrix4f::Zero();
    if (orthographic_)
    {
        projection(0, 0) = 1.0f / ortho_half_width_m_;
        projection(1, 1) = ratio / ortho_half_width_m_;
        projection(2, 2) = -1.0f / ortho_depth_m;
        projection(3, 3) = 1.0f;
    }
    else
    {
        const float focal = 1.0f / std::tan(radians(field_of_view_deg) / 2.0f);
        projection(0, 0) = focal / ratio;
        projection(1, 1) = focal;
        projection(2, 2) = (far_m + near_m) / (near_m - far_m);
        projection(2, 3) = 2.0f * far_m * near_m / (near_m - far_m);
        projection(3, 2) = -1.0f;
    }
    return projection;
}

void Camera::end_transition()
{
    if (!in_transition_)
        return;
    pose_.rotation_center = target_.rotation_center;
    in_transition_ = false;
}

void Camera::drag_rotate(float dx, float dy)
{
    if (orthographic_)
        return;
    pose_.rotate_x_deg += dy * 0.2f;
    pose_.rotate_y_deg += dx * 0.2f;
    end_transition();
}

void Camera::drag_shift(float dx, float dy)
{
    if (orthographic_)
        return;
    pose_.translation.x() += dx * 0.1f * mouse_sensitivity_;
    pose_.translation.y() -= dy * 0.1f * mouse_sensitivity_;
    end_transition();
}

void Camera::key_shift(float right, float up)
{
    pose_.translation.x() += right * 0.2f * mouse_sensitivity_;
    pose_.translation.y() += up * 0.2f * mouse_sensitivity_;
    end_transition();
}

void Camera::key_rotate(float right, float up)
{
    pose_.rotate_y_deg -= right * mouse_sensitivity_;
    pose_.rotate_x_deg -= up * mouse_sensitivity_;
    end_transition();
}

void Camera::zoom(float steps, bool fast)
{
    if (orthographic_)
        ortho_half_width_m_ = std::max(ortho_half_width_m_ * std::pow(steps > 0.0f ? 0.9f : 1.1f, std::abs(steps)), 0.1f);
    else
        pose_.translation.z() += steps * (fast ? 5.0f : 1.0f);

    mouse_sensitivity_ = std::abs(pose_.translation.z()) / 100.0f;
    in_transition_ = false;
}

void Camera::look(CameraView view)
{
    target_ = pose_;
    switch (view)
    {
    case CameraView::Front:
        target_.rotate_x_deg = -90.0f;
        target_.rotate_y_deg = 90.0f;
        break;
    case CameraView::Back:
        target_.rotate_x_deg = -90.0f;
        target_.rotate_y_deg = -90.0f;
        break;
    case CameraView::Left:
        target_.rotate_x_deg = -90.0f;
        target_.rotate_y_deg = 180.0f;
        break;
    case CameraView::Right:
        target_.rotate_x_deg = -90.0f;
        target_.rotate_y_deg = 0.0f;
        break;
    case CameraView::Top:
        target_.rotate_x_deg = 0.0f;
        target_.rotate_y_deg = 90.0f;
        break;
    case CameraView::Bottom:
        target_.rotate_x_deg = 180.0f;
        target_.rotate_y_deg = -90.0f;
        break;
    case CameraView::Isometric:
        target_.rotate_x_deg = -35.264f;
        target_.rotate_y_deg = 135.0f;
        break;
    case CameraView::Reset:
        target_.rotation_center = Eigen::Vector3f::Zero();
        target_.rotate_x_deg = 0.0f;
        target_.rotate_y_deg = 0.0f;
        target_.translation = Eigen::Vector3f(0.0f, 0.0f, -50.0f);
        mouse_sensitivity_ = std::abs(pose_.translation.z()) / 100.0f;
        ortho_half_width_m_ = 10.0f;
        break;
    }
    in_transition_ = true;
}

void Camera::look_from(const Eigen::Vector3f &direction)
{
    constexpr float degrees = 180.0f / 3.14159265358979f;
    // the turn closest to the present one that shows the same
    const auto nearest = [](float angle, float present) { return angle + 360.0f * std::round((present - angle) / 360.0f); };
    const Eigen::Vector3f from = direction.normalized();
    target_ = pose_;
    target_.rotate_x_deg = nearest(-std::acos(std::clamp(from.z(), -1.0f, 1.0f)) * degrees, pose_.rotate_x_deg);
    if (from.head<2>().norm() > 1e-4f) // straight from above or below: turned as it is
        target_.rotate_y_deg = nearest(std::atan2(-from.x(), -from.y()) * degrees, pose_.rotate_y_deg);
    in_transition_ = true;
}

void Camera::set_rotation_center(const Eigen::Vector3f &center)
{
    target_ = pose_;
    target_.rotation_center = center;
    target_.translation.x() = -center.x();
    target_.translation.y() = -center.y();
    in_transition_ = true;
}

void Camera::pivot_at(const Eigen::Vector3f &center)
{
    move_center(pose_, center, lock_z_);
    move_center(target_, center, lock_z_);
}

void Camera::go_to(const Eigen::Vector3f &point, float width, float height, float margin)
{
    const Eigen::Matrix4f view_now = view();
    const Eigen::Matrix4f projection_now = projection(width, height);
    const float distance = std::max(-(view_now * pose_.rotation_center.homogeneous()).z(), 1.0f);
    const Eigen::Vector4f eye = view_now * point.homogeneous();
    // where it is on the screen now; one behind the eye goes to the middle
    Eigen::Vector2f at = Eigen::Vector2f::Zero();
    const Eigen::Vector4f clip = projection_now * eye;
    if (clip.w() > 0.0f)
        at = Eigen::Vector2f(clip.x(), clip.y()) / clip.w();
    at = at.cwiseMax(-margin).cwiseMin(margin);
    // that spot at the kept distance: perspective scales with the depth, orthographic does not
    const float depth = orthographic_ ? 1.0f : distance;
    const Eigen::Vector3f wanted(at.x() * depth / projection_now(0, 0), at.y() * depth / projection_now(1, 1), -distance);
    target_ = pose_;
    target_.rotation_center = point;
    target_.translation = wanted - point; // the eye sees p at c + t + R (p - c), here p = c
    in_transition_ = true;
}

void Camera::update(float seconds)
{
    if (!in_transition_)
        return;

    // ease out: fast at first, slower towards the target
    const float t = 1.0f - std::pow(1.0f - std::min(seconds * transition_speed, 1.0f), 3.0f);

    // true once the value is within 0.01 of its target
    const auto approach = [t](float &value, float target) {
        if (std::abs(target - value) < 0.01f)
            return true;
        value += (target - value) * t;
        return false;
    };
    bool done = true;
    for (int axis = 0; axis < 3; axis++)
    {
        done &= approach(pose_.rotation_center[axis], target_.rotation_center[axis]);
        done &= approach(pose_.translation[axis], target_.translation[axis]);
    }
    done &= approach(pose_.rotate_x_deg, target_.rotate_x_deg);
    done &= approach(pose_.rotate_y_deg, target_.rotate_y_deg);

    if (done)
    {
        pose_ = target_; // exactly
        in_transition_ = false;
    }
}

Eigen::Vector3f Camera::ground_point(float x, float y, float width, float height) const
{
    const Eigen::Matrix4d unproject = (projection(width, height) * view()).cast<double>().inverse();
    const auto at_depth = [&](double z) {
        const Eigen::Vector4d p = unproject * Eigen::Vector4d(2.0 * x / width - 1.0, 1.0 - 2.0 * y / height, z, 1.0);
        return Eigen::Vector3d(p.head<3>() / p.w());
    };
    const Eigen::Vector3d near_point = at_depth(-1.0);
    const Eigen::Vector3d direction = at_depth(1.0) - near_point;
    if (std::abs(direction.z()) < 1e-4 * direction.norm())
        return near_point.cast<float>();
    return (near_point - direction * (near_point.z() / direction.z())).cast<float>();
}
