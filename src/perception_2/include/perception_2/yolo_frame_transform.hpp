#pragma once

#include <cmath>

class YoloFrameTransform
{
public:
  YoloFrameTransform() = default;

  YoloFrameTransform(
    double cam_height,
    double cam_pitch,
    double cam_x,
    double cam_y,
    double cam_z)
  : cam_height_(cam_height),
    cam_pitch_(cam_pitch),
    cam_x_(cam_x),
    cam_y_(cam_y),
    cam_z_(cam_z)
  {
  }

  void optical_to_base(float Xo, float Yo, float Zo, float & Xb, float & Yb, float & Zb) const
  {
    const float rot_y = -Xo;
    const float rot_z = -Yo;
    const float rot_x = Zo;

    const float c = std::cos(cam_pitch_);
    const float s = std::sin(cam_pitch_);

    const float dx = rot_x * c + rot_z * s;
    const float dz_cam = -rot_x * s + rot_z * c;
    const float dy = rot_y;

    const float dz = dz_cam + static_cast<float>(cam_height_);

    Xb = dx + static_cast<float>(cam_x_);
    Yb = dy + static_cast<float>(cam_y_);
    Zb = dz + static_cast<float>(cam_z_ - cam_height_);
  }

private:
  double cam_height_{0.0};
  double cam_pitch_{0.0};
  double cam_x_{0.0};
  double cam_y_{0.0};
  double cam_z_{0.0};
};

class BaseLinkFilter
{
public:
  BaseLinkFilter() = default;

  BaseLinkFilter(
    bool enabled,
    bool use_z_filter,
    double min_x, double max_x,
    double min_y, double max_y,
    double min_z, double max_z)
  : enabled_(enabled),
    use_z_filter_(use_z_filter),
    min_x_(min_x), max_x_(max_x),
    min_y_(min_y), max_y_(max_y),
    min_z_(min_z), max_z_(max_z)
  {
  }

  bool passes(float Xb, float Yb, float Zb) const
  {
    if (!enabled_) {
      return true;
    }
    return (
      Xb >= static_cast<float>(min_x_) &&
      Xb <= static_cast<float>(max_x_) &&
      Yb >= static_cast<float>(min_y_) &&
      Yb <= static_cast<float>(max_y_) &&
      (!use_z_filter_ || (
        Zb >= static_cast<float>(min_z_) &&
        Zb <= static_cast<float>(max_z_))));
  }

private:
  bool enabled_{true};
  bool use_z_filter_{true};
  double min_x_{0.0};
  double max_x_{0.0};
  double min_y_{0.0};
  double max_y_{0.0};
  double min_z_{0.0};
  double max_z_{0.0};
};
