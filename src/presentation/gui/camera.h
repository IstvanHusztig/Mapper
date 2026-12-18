#pragma once

// The view's camera (presentation layer), without ImGui, GLFW or OpenGL: it turns around a rotation centre, has fixed
// views it moves to smoothly, and gives the view and projection matrices.

#include <Eigen/Core>

#include <optional>

// the fixed views
enum class CameraView
{
    Front,
    Back,
    Left,
    Right,
    Top,
    Bottom,
    Isometric,
    Reset
};

class Camera
{
public:
    // where the camera is: the map is turned by rotate_x and rotate_y around the rotation centre, then shifted in the
    // camera's axes (x right, y up, z towards the viewer)
    struct Pose
    {
        Eigen::Vector3f rotation_center = Eigen::Vector3f::Zero();
        float rotate_x_deg = -35.264f;
        float rotate_y_deg = 135.0f;
        Eigen::Vector3f translation = Eigen::Vector3f(0.0f, 0.0f, -50.0f);
    };

    // ---- matrices (OpenGL conventions: the camera looks along -z, clip space -1..1) ----
    Eigen::Matrix4f view() const;
    // the view's rotation alone (the compass)
    Eigen::Matrix3f rotation() const;
    Eigen::Matrix4f projection(float width, float height) const;

    // ---- the user's moves; each ends a transition ----
    // pixels the mouse was dragged; in orthographic projection dragging does nothing
    void drag_rotate(float dx, float dy);
    // The right button pressed on something this far away along the camera's axis (none: nothing there): the drag that
    // follows moves it with the mouse, pixel by pixel (the user, 2026-12-18: near the rotation point the view moved
    // slower than the mouse). Without one the rotation point's distance counts, at least least_grab_m.
    static constexpr float least_grab_m = 5.0f;
    void grab(std::optional<float> distance_m) { grabbed_m_ = distance_m; }
    // in a view of this height, in the mouse's pixels
    void drag_shift(float dx, float dy, float view_height);
    // the distance along the camera's axis of a depth of the drawn picture, 0 to 1 (perspective)
    static float distance_of_depth(float depth);
    // steps of the arrow keys, right and up positive
    void key_shift(float right, float up);
    void key_rotate(float right, float up);
    // wheel steps, positive towards the map; fast is five times as far
    void zoom(float steps, bool fast);

    // ---- moves the camera makes smoothly (update) ----
    void look(CameraView view);
    // as look, seen from this direction (in the map's axes), upright
    void look_from(const Eigen::Vector3f &direction);
    // a typed rotation point (Shift+R): the view moves to it, the point in the middle of the screen, smoothly; for a
    // point that may be off the screen (a pick on the screen uses pivot_at, which keeps the picture)
    void set_rotation_center(const Eigen::Vector3f &center);
    // the view turns around `center` from now on, and the picture stays where it is (the user, 2026-12-17: picking a
    // rotation point moved the map away); a transition under way goes on to its own target, turned around it too
    void pivot_at(const Eigen::Vector3f &center);
    // a place gone to (the user, 2026-12-17): it becomes the rotation centre, the view's direction and its distance from
    // the rotation centre are kept, and the view moves as little as possible: the place keeps its spot on the screen if
    // it is within `margin` of the middle (in clip units of a width x height view), else it goes to the nearest spot
    // that is; smoothly
    void go_to(const Eigen::Vector3f &point, float width, float height, float margin = 0.8f);
    // moves on by the seconds since the last frame
    void update(float seconds);
    bool in_transition() const { return in_transition_; }


    void toggle_orthographic() { orthographic_ = !orthographic_; }
    bool orthographic() const { return orthographic_; }
    // in orthographic projection, in a view of this width
    float metres_per_pixel(float width) const { return 2.0f * ortho_half_width_m_ / width; }
    // keeps the map's z axis vertical on the screen
    void set_lock_z(bool lock) { lock_z_ = lock; }
    bool lock_z() const { return lock_z_; }

    const Pose &pose() const { return pose_; }
    float mouse_sensitivity() const { return mouse_sensitivity_; }

private:
    void end_transition();

    Pose pose_;
    Pose target_; // of the transition
    bool in_transition_ = false;
    bool orthographic_ = false;
    bool lock_z_ = false;
    float ortho_half_width_m_ = 10.0f;
    float mouse_sensitivity_ = 1.0f;
    std::optional<float> grabbed_m_;
};
