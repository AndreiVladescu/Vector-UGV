#include "vector_gait/gait.hpp"

#include <algorithm>
#include <cmath>

namespace vector
{

namespace
{
constexpr double kNeutralTolerance = 0.003;  // m
constexpr double kIdle = 1e-4;
// A step that would start later than this in its window is left for the next window.
constexpr double kLateStart = 0.5;

// Phase offsets per leg, in kLegNames order: L1 L2 L3 R1 R2 R3.
constexpr std::array<double, kLegs> kTripod = {0.0, 0.5, 0.0, 0.5, 0.0, 0.5};
constexpr std::array<double, kLegs> kRipple = {1.0 / 3, 2.0 / 3, 0.0, 5.0 / 6, 1.0 / 6, 0.5};
constexpr std::array<double, kLegs> kWave = {5.0 / 6, 4.0 / 6, 3.0 / 6, 2.0 / 6, 1.0 / 6, 0.0};

double frac(double x) {return x - std::floor(x);}

bool idle(const Twist2D & c)
{
  return std::abs(c.vx) < kIdle && std::abs(c.vy) < kIdle && std::abs(c.wz) < kIdle;
}

double step_toward(double from, double to, double max_step)
{
  return from + std::clamp(to - from, -max_step, max_step);
}

// Body velocity at a point p (walking frame): v + w x p.
void point_velocity(const Twist2D & c, const Vec3 & p, double & vx, double & vy)
{
  vx = c.vx - c.wz * p.y;
  vy = c.vy + c.wz * p.x;
}
}  // namespace

bool parse_gait(const std::string & name, GaitType & out)
{
  if (name == "tripod") {out = GaitType::Tripod; return true;}
  if (name == "ripple") {out = GaitType::Ripple; return true;}
  if (name == "wave") {out = GaitType::Wave; return true;}
  return false;
}

Gait::Gait(const LegGeometry & geometry, const std::array<LegMount, kLegs> & mounts, const GaitParams & params)
: geometry_(geometry), mounts_(mounts), params_(params)
{
  for (int i = 0; i < kLegs; ++i) {
    const auto & m = mounts_[i];
    neutral_[i] = {
      m.x + params_.reach * std::cos(m.yaw),
      m.y + params_.reach * std::sin(m.yaw),
      -params_.body_height};
    feet_[i] = neutral_[i];
    ground_z_[i] = -params_.body_height;
    solve(i);
  }
  set_type(params_.type);
}

void Gait::set_type(GaitType type)
{
  params_.type = type;
  switch (type) {
    case GaitType::Tripod: offset_ = kTripod; break;
    case GaitType::Ripple: offset_ = kRipple; break;
    case GaitType::Wave: offset_ = kWave; break;
  }
}

double Gait::period() const
{
  switch (params_.type) {
    case GaitType::Ripple: return params_.ripple_period;
    case GaitType::Wave: return params_.wave_period;
    default: return params_.period;
  }
}

void Gait::set_reach(double reach, bool step)
{
  params_.reach = reach;
  for (int i = 0; i < kLegs; ++i) {
    const auto & m = mounts_[i];
    neutral_[i].x = m.x + reach * std::cos(m.yaw);
    neutral_[i].y = m.y + reach * std::sin(m.yaw);
    if (!step) {
      feet_[i].x = neutral_[i].x;
      feet_[i].y = neutral_[i].y;
      solve(i);
    }
  }
  if (step) {
    standing_ = false;
  }
}

void Gait::jump_to_pose()
{
  pose_ = pose_target_;
  for (int i = 0; i < kLegs; ++i) {
    solve(i);
  }
}

double Gait::duty() const
{
  switch (params_.type) {
    case GaitType::Ripple: return 2.0 / 3;
    case GaitType::Wave: return 5.0 / 6;
    default: return 0.5;
  }
}

Twist2D Gait::limit(const Twist2D & cmd) const
{
  // Largest stride any leg would take for this command.
  const double stance_time = period() * duty();
  double worst = 0;
  for (const auto & n : neutral_) {
    double vx, vy;
    point_velocity(cmd, n, vx, vy);
    worst = std::max(worst, std::hypot(vx, vy) * stance_time);
  }
  if (worst <= params_.max_stride) {
    return cmd;
  }
  const double k = params_.max_stride / worst;
  return {cmd.vx * k, cmd.vy * k, cmd.wz * k};
}

Vec3 Gait::to_body(const Vec3 & p) const
{
  // p_body = R^T (p - t), R = Rz(yaw) Ry(pitch) Rx(roll)
  const double dx = p.x - pose_.x, dy = p.y - pose_.y, dz = p.z - pose_.z;
  const double cy = std::cos(pose_.yaw), sy = std::sin(pose_.yaw);
  const double cp = std::cos(pose_.pitch), sp = std::sin(pose_.pitch);
  const double cr = std::cos(pose_.roll), sr = std::sin(pose_.roll);
  // undo yaw
  const double x1 = cy * dx + sy * dy, y1 = -sy * dx + cy * dy, z1 = dz;
  // undo pitch
  const double x2 = cp * x1 - sp * z1, y2 = y1, z2 = sp * x1 + cp * z1;
  // undo roll
  return {x2, cr * y2 + sr * z2, -sr * y2 + cr * z2};
}

bool Gait::ramp_pose(double dt)
{
  const double lin = params_.pose_speed * dt, ang = params_.pose_turn * dt;
  const BodyPose before = pose_;
  BodyPose & p = pose_;
  const BodyPose & t = pose_target_;
  p.x = step_toward(p.x, t.x, lin);
  p.y = step_toward(p.y, t.y, lin);
  p.z = step_toward(p.z, t.z, lin);
  p.roll = step_toward(p.roll, t.roll, ang);
  p.pitch = step_toward(p.pitch, t.pitch, ang);
  p.yaw = step_toward(p.yaw, t.yaw, ang);
  return p.x != before.x || p.y != before.y || p.z != before.z ||
         p.roll != before.roll || p.pitch != before.pitch || p.yaw != before.yaw;
}

bool Gait::solve(int leg)
{
  const auto & lo = params_.limits.min;
  const auto & hi = params_.limits.max;
  auto angles = [&](double z) {
      return inverse(geometry_, to_leg(leg, to_body({feet_[leg].x, feet_[leg].y, z})));
    };
  auto fits = [&](const std::optional<JointAngles> & q) {
      return q && q->coxa >= lo.coxa && q->coxa <= hi.coxa && q->femur >= lo.femur && q->femur <= hi.femur &&
             q->tibia >= lo.tibia && q->tibia <= hi.tibia;
    };
  auto q = angles(feet_[leg].z);
  if (fits(q)) {
    joints_[leg] = *q;
    return true;
  }
  // A lifted foot folds the leg up: lift it less. The height that fits is found by halving
  // between the ground and where it should be, to 1/64 of the lift.
  double low = -params_.body_height, high = feet_[leg].z;
  if (swinging_[leg] && high > low) {
    if (auto down = angles(low); fits(down)) {
      for (int i = 0; i < 6; ++i) {
        const double mid = 0.5 * (low + high);
        if (auto m = angles(mid); fits(m)) {
          low = mid;
          down = m;
        } else {
          high = mid;
        }
      }
      feet_[leg].z = low;
      joints_[leg] = *down;
      return true;
    }
  }
  if (q) {
    joints_[leg] = {std::clamp(q->coxa, lo.coxa, hi.coxa), std::clamp(q->femur, lo.femur, hi.femur),
      std::clamp(q->tibia, lo.tibia, hi.tibia)};
  }
  return false;
}

Vec3 Gait::to_leg(int leg, const Vec3 & p) const
{
  const auto & m = mounts_[leg];
  const double dx = p.x - m.x, dy = p.y - m.y;
  const double c = std::cos(m.yaw), s = std::sin(m.yaw);
  return {c * dx + s * dy, -s * dx + c * dy, p.z};
}

bool Gait::update(const Twist2D & cmd_in, double dt)
{
  // Ramp toward the (stride-limited) command, so starts, stops and direction changes
  // happen over a few steps instead of in one.
  const Twist2D target = idle(cmd_in) ? Twist2D{} : limit(cmd_in);
  applied_.vx = step_toward(applied_.vx, target.vx, params_.accel * dt);
  applied_.vy = step_toward(applied_.vy, target.vy, params_.accel * dt);
  applied_.wz = step_toward(applied_.wz, target.wz, params_.turn_accel * dt);
  const bool is_idle = idle(target) && idle(applied_);

  const bool pose_moving = ramp_pose(dt);

  if (is_idle && standing_) {
    // Standing still: feet stay put, only the body pose may change.
    bool ok = true;
    if (pose_moving) {
      for (int i = 0; i < kLegs; ++i) {
        ok = solve(i) && ok;
      }
    }
    return ok;
  }
  standing_ = false;

  const double d = duty();
  const double stance_time = period() * d;
  phase_ = frac(phase_ + dt / period());

  bool ok = true;
  bool settled = is_idle;

  for (int i = 0; i < kLegs; ++i) {
    const double p = frac(phase_ + offset_[i]);
    Vec3 & f = feet_[i];
    const Vec3 & n = neutral_[i];
    const bool at_neutral = std::hypot(f.x - n.x, f.y - n.y) < kNeutralTolerance;
    const bool swing_window = p >= d;

    const double s = swing_window ? (p - d) / (1 - d) : 0.0;
    if (swing_window && !swinging_[i] && !skip_[i]) {
      // Start of a swing. If there's nowhere to go, keep the foot down.
      // Late in the window (a gait switch moved it) there's no time left for a full step.
      if ((is_idle && at_neutral) || s >= kLateStart) {
        skip_[i] = true;
      } else {
        swinging_[i] = true;
        touched_[i] = false;
        liftoff_[i] = f;
        swing_start_[i] = s;
      }
    } else if (swing_window && skip_[i] && !is_idle && s < kLateStart) {
      // Walking again while this leg sat out its step: take the step now in the time left,
      // instead of pushing on through the window and over-reaching.
      skip_[i] = false;
      swinging_[i] = true;
      touched_[i] = false;
      liftoff_[i] = f;
      swing_start_[i] = s;
    }
    if (!swing_window) {
      if (swinging_[i]) {
        ground_z_[i] = params_.touchdown ? f.z : -params_.body_height;
      }
      swinging_[i] = false;
      skip_[i] = false;
    }

    if (swinging_[i]) {
      // progress over the part of the window this step actually uses
      const double u = (s - swing_start_[i]) / (1 - swing_start_[i]);
      const double e = u * u * (3 - 2 * u);
      double vx, vy;
      point_velocity(applied_, n, vx, vy);
      const double tx = n.x + 0.5 * vx * stance_time;
      const double ty = n.y + 0.5 * vy * stance_time;
      if (params_.touchdown && touched_[i]) {  // on the ground already: move with it, don't slide
        point_velocity(applied_, f, vx, vy);
        f.x -= vx * dt;
        f.y -= vy * dt;
      } else {
        f.x = liftoff_[i].x + (tx - liftoff_[i].x) * e;
        f.y = liftoff_[i].y + (ty - liftoff_[i].y) * e;
      }
      const double h = -params_.body_height;
      if (!params_.touchdown) {
        f.z = h + params_.step_height * std::sin(M_PI * u);
      } else if (!touched_[i]) {
        // head back toward nominal ground, landing slowly (sin^2 has zero speed at the ends)
        // so contact stops the foot close to where it touched, then probe deeper at the end
        const double lift = std::sin(M_PI * u), k = std::clamp((u - 0.8) / 0.2, 0.0, 1.0);
        const double probe = params_.probe_depth * k * k * (3 - 2 * k);
        f.z = liftoff_[i].z + (h - liftoff_[i].z) * e + params_.step_height * lift * lift - probe;
        touched_[i] = contact_[i] && u > params_.touch_after;
      }
      settled = false;
    } else {
      double vx, vy;
      point_velocity(applied_, f, vx, vy);
      f.x -= vx * dt;
      f.y -= vy * dt;
      f.z = params_.touchdown ? ground_z_[i] : -params_.body_height;
      if (!at_neutral) {
        settled = false;
      }
    }

    ok = solve(i) && ok;
  }

  standing_ = settled;
  return ok;
}

}  // namespace vector
