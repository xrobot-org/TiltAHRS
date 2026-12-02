#pragma once

// 倾角校正的结构取自 BasicVQF（Daniel Laidig、Thomas Seel，"VQF: Highly accurate IMU
// orientation estimation with bias estimation and magnetic disturbance rejection"），
// 以 MIT 许可发布：
// The tilt-correction structure follows BasicVQF (Daniel Laidig, Thomas Seel, "VQF:
// Highly accurate IMU orientation estimation with bias estimation and magnetic
// disturbance rejection"), released under the MIT license:
//
//   Copyright (c) 2021 Daniel Laidig <laidig@control.tu-berlin.de>
//
//   Permission is hereby granted, free of charge, to any person obtaining a copy of this
//   software and associated documentation files (the "Software"), to deal in the Software
//   without restriction, including without limitation the rights to use, copy, modify,
//   merge, publish, distribute, sublicense, and/or sell copies of the Software, and to
//   permit persons to whom the Software is furnished to do so, subject to the following
//   conditions:
//
//   The above copyright notice and this permission notice shall be included in all copies
//   or substantial portions of the Software.
//
//   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
//   INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A
//   PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
//   HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF
//   CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE
//   OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace TiltAHRSDetail
{

/**
 * @brief 倾角滤波器配置参数。所有常量均在此参数化并做构造期校验。
 *        Tilt filter configuration parameters, validated on construction.
 */
struct TiltFilterConfig
{
  /// 加速度低通时间常数，单位 s（两级一阶低通各取 tau / 2）
  /// Time constant of the accelerometer low-pass in s (tau / 2 per stage)
  float tau = 3.0f;
  /// 加速度分块的样本数
  /// Samples per accelerometer block
  uint32_t accl_block = 20u;
  /// 平时倾角校正速率上限，单位 rad/s（默认约 0.5 deg/s）
  /// Normal inclination correction rate limit in rad/s (~0.5 deg/s)
  float max_rate = 0.008726646f;
  /// 判为接近量程的角速度模长门限，单位 rad/s（<= 0 时关闭饱和检测与恢复）
  /// Rate norm threshold treated as close to full scale in rad/s (<= 0 disables)
  float clip_rate = 0.0f;
  /// 允许恢复按误差加快的角速度模长门限，单位 rad/s（<= 0 时不开启快速恢复）
  /// Rate norm threshold allowing error-proportional fast recovery (<= 0 disables)
  float fast_rate = 0.0f;
  /// 恢复期间的校正速率上限，单位 rad/s（默认约 2 deg/s）
  /// Correction rate limit during recovery in rad/s (~2 deg/s)
  float recover_rate = 0.03490659f;
  /// 恢复期间的加速度低通时间常数，单位 s
  /// Time constant of the accelerometer low-pass during recovery in s
  float recover_tau = 0.5f;
  /// 恢复期间信任加速度的块均值角速度上限，单位 rad/s
  /// Block-mean rate below which acceleration is trusted during recovery in rad/s
  float recover_trust_rate = 5.0f;
  /// 快速恢复时间常数，校正速率为误差除以它，单位 s
  /// Time constant for fast recovery (rate = error / recover_fast_time) in s
  float recover_fast_time = 0.25f;
  /// 结束恢复的误差角 sin² 阈值（默认对应 0.5 deg）
  /// sin² of the inclination error threshold that ends recovery (~0.5 deg)
  float recover_end_sin2 = 7.6152e-5f;
  /// 结束恢复需要持续的时间，单位 s
  /// Duration the recovery end condition must hold in s
  float recover_end_time = 1.0f;
  /// 判静止用的加速度模长低通时间常数，单位 s
  /// Time constant of the magnitude low-pass in the rest test in s
  float rest_accl_tau = 0.2f;
  /// 判静止的模长偏离 1 g 门限，单位 g
  /// Magnitude deviation limit from 1 g in the rest test in g
  float rest_accl_limit = 0.05f;
  /// 判静止的块均值角速度门限，单位 rad/s
  /// Block-mean rate limit in the rest test in rad/s
  float rest_rate_limit = 0.05f;
  /// 判静止需要持续的时间，单位 s
  /// Duration the rest condition must hold in s
  float rest_time = 1.0f;
  /// 参与倾角校正的最小加速度模长，单位 g
  /// Minimum acceleration norm accepted for tilt correction in g
  float min_accl_norm = 0.1f;
  /// 参与倾角校正的最大加速度模长，单位 g（防止极大有限值导致块平方和溢出）
  /// Maximum acceleration norm accepted for tilt correction in g
  float max_accl_norm = 100.0f;
  /// 接受的最大采样间隔，单位 s；超过该值的样本将被跳过
  /// Maximum accepted sample interval in s; larger intervals are rejected
  float max_dt = 0.1f;

  /**
   * @brief 由陀螺仪满量程（dps）构造配置。当满量程 <= 0 时关闭饱和恢复状态机。
   *        Build a Config from gyroscope full-scale range in dps (<= 0 disables
   *        saturation recovery).
   */
  static TiltFilterConfig FromGyroFullScaleDps(float tau_s, float gyro_full_scale_dps,
                                               float rest_accl_lim = 0.05f)
  {
    TiltFilterConfig cfg;
    cfg.tau = tau_s;
    cfg.rest_accl_limit = rest_accl_lim;
    if (std::isfinite(gyro_full_scale_dps) && gyro_full_scale_dps > 0.0f)
    {
      constexpr float DEG2RAD = 3.14159265f / 180.0f;
      const float fs_rad = gyro_full_scale_dps * DEG2RAD;
      cfg.clip_rate = 0.86f * fs_rad;
      cfg.fast_rate = 0.98f * fs_rad;
    }
    return cfg;
  }
};

/**
 * @brief 倾角滤波器：陀螺仪积分出一个不校正的四元数 gq，加速度用 gq 转到近似惯性系后
 *        分块平均、低通，再用低通后的方向整步校正倾角四元数 aq；姿态为 aq * gq。
 *        Tilt filter: the gyroscope is integrated into an uncorrected quaternion gq, the
 *        acceleration is rotated by gq into an almost inertial frame, block-averaged and
 *        low-passed there, and the low-passed direction corrects the inclination
 *        quaternion aq; the attitude is aq * gq.
 */
class TiltFilter
{
 public:
  using Config = TiltFilterConfig;

  /**
   * @brief 使用完整配置构造滤波器并校验参数范围。
   *        Construct the filter with a validated Config.
   */
  explicit TiltFilter(const Config& cfg = Config{}) : cfg_(SanitizeConfig(cfg))
  {
    min_accl_norm_sq_ = cfg_.min_accl_norm * cfg_.min_accl_norm;
    max_accl_norm_sq_ = cfg_.max_accl_norm * cfg_.max_accl_norm;
  }

  /**
   * @brief 兼容接口：仅指定加速度低通时间常数（关闭饱和恢复），其余取默认。
   *        Convenience constructor setting only tau (saturation recovery disabled).
   */
  explicit TiltFilter(float tau) : TiltFilter(MakeTauConfig(tau)) {}

  /**
   * @brief 重置所有内部滤波器状态。
   *        Reset all internal filter states.
   */
  void Reset()
  {
    gq_[0] = 1.0f;
    gq_[1] = gq_[2] = gq_[3] = 0.0f;
    aq_[0] = 1.0f;
    aq_[1] = aq_[2] = aq_[3] = 0.0f;
    prev_out_[0] = 1.0f;
    prev_out_[1] = prev_out_[2] = prev_out_[3] = 0.0f;
    block_[0] = block_[1] = block_[2] = 0.0f;
    block_n_ = 0u;
    block_time_ = 0.0f;
    block_a2_ = 0.0f;
    block_gyro_[0] = block_gyro_[1] = block_gyro_[2] = 0.0f;
    block_gyro_n_ = 0u;
    lp1_[0] = lp1_[1] = lp1_[2] = 0.0f;
    lp2_[0] = lp2_[1] = lp2_[2] = 0.0f;
    init_n_ = 0.0f;
    init_time_ = 0.0f;
    aligned_ = false;
    clip_hit_ = false;
    fast_hit_ = false;
    clipped_ = false;
    recovering_ = false;
    recover_restart_ = false;
    recover_fast_ = false;
    recover_end_time_ = 0.0f;
    accl_lpf_ = 1.0f;
    rest_ = false;
    rest_entered_ = false;
    rest_time_ = 0.0f;
    rest_n_ = 0.0f;
    rest_sum_[0] = rest_sum_[1] = rest_sum_[2] = 0.0f;
  }

  /**
   * @brief 清除未满的加速度分块与静止累计状态，保留当前姿态、初始化进度与饱和锁存
   *        （clip_hit_/fast_hit_ 留待下一个有效加速度块结算或 Reset() 清除）。
   *        Clear partial accel block and rest accumulation while preserving attitude,
   *        init progress, and saturation latches until the next complete block.
   */
  void ClearRest()
  {
    block_[0] = block_[1] = block_[2] = 0.0f;
    block_n_ = 0u;
    block_time_ = 0.0f;
    block_a2_ = 0.0f;
    block_gyro_[0] = block_gyro_[1] = block_gyro_[2] = 0.0f;
    block_gyro_n_ = 0u;
    accl_lpf_ = 1.0f;
    rest_ = false;
    rest_entered_ = false;
    rest_time_ = 0.0f;
    rest_n_ = 0.0f;
    rest_sum_[0] = rest_sum_[1] = rest_sum_[2] = 0.0f;
  }

  /// 当前生效配置 / Active sanitized configuration.
  const Config& GetConfig() const { return cfg_; }

  /// 加速度低通时间常数 / Accelerometer low-pass time constant in s.
  float Tau() const { return cfg_.tau; }

  /// 是否已成功完成至少一次非退化的初始倾角对齐 / True once initial tilt aligned.
  bool Ready() const { return aligned_; }

  /// 是否已完成 tau 秒启动初始化期 / True once the startup init window completed.
  bool InitComplete() const { return aligned_ && init_time_ >= cfg_.tau; }

  /**
   * @brief 用一个样本更新。
   *        Update with one sample.
   *
   * @param gyro 已去零偏的角速度，单位 rad/s。
   *             Bias-compensated angular rate in rad/s.
   * @param accl 加速度，单位 g；模长超界或非有限值的样本不参与倾角校正。
   *             Acceleration in g; out-of-range or non-finite samples skip correction.
   * @param dt 采样间隔，单位 s；非有限、非正或超过 max_dt 时整帧跳过。
   *           Sample interval in s; non-finite, non-positive, or > max_dt is skipped.
   * @param raw_gyro 可选的原始未扣零偏角速度，用于旋转不变的饱和模长检测；为空时回退 gyro。
   *                 Optional uncalibrated gyro rate for rotation-invariant saturation
   *                 check; defaults to gyro.
   */
  void Update(const float gyro[3], const float accl[3], float dt,
              const float* raw_gyro = nullptr)
  {
    if (gyro == nullptr || accl == nullptr || !std::isfinite(dt) || dt <= 0.0f ||
        dt > cfg_.max_dt)
    {
      return;
    }

    const float rx = gyro[0] * dt;
    const float ry = gyro[1] * dt;
    const float rz = gyro[2] * dt;
    const float th2 = rx * rx + ry * ry + rz * rz;
    float q[4];
    const bool gyro_ok = std::isfinite(th2);
    if (gyro_ok)
    {
      if (cfg_.clip_rate > 0.0f)
      {
        const float* sat_g = (raw_gyro != nullptr) ? raw_gyro : gyro;
        const float sg2 =
            sat_g[0] * sat_g[0] + sat_g[1] * sat_g[1] + sat_g[2] * sat_g[2];
        if (std::isfinite(sg2))
        {
          // 旋转不变模长判断（或单轴均适用），避免安装旋转把单轴削顶均摊后漏检
          // Rotation-invariant norm check handles sensor mounting rotations cleanly
          if (sg2 >= cfg_.clip_rate * cfg_.clip_rate)
          {
            clip_hit_ = true;
            if (cfg_.fast_rate > 0.0f && sg2 >= cfg_.fast_rate * cfg_.fast_rate)
            {
              fast_hit_ = true;
            }
          }
        }
      }
      float step[4];
      if (th2 <= 0.04f)
      {
        const float s = 0.5f * (1.0f - th2 * (1.0f / 24.0f));
        step[0] = 1.0f - th2 * 0.125f;
        step[1] = s * rx;
        step[2] = s * ry;
        step[3] = s * rz;
      }
      else
      {
        const float th = std::sqrt(th2);
        const float half = 0.5f * th;
        const float s = std::sin(half) / th;
        step[0] = std::cos(half);
        step[1] = s * rx;
        step[2] = s * ry;
        step[3] = s * rz;
      }
      Mul(gq_, step, q);
      Normalize(q, gq_);
    }

    // 模长过小、过大或非有限值的加速度样本不参与，也不计入分块时间
    // Out-of-range or non-finite acceleration samples are skipped cleanly
    const float a2 = accl[0] * accl[0] + accl[1] * accl[1] + accl[2] * accl[2];
    if (std::isfinite(a2) && a2 >= min_accl_norm_sq_ && a2 <= max_accl_norm_sq_)
    {
      float e[3];
      Rotate(gq_, accl, e);
      block_[0] += e[0];
      block_[1] += e[1];
      block_[2] += e[2];
      block_n_++;
      block_time_ += dt;
      block_a2_ += a2;
      if (gyro_ok)
      {
        block_gyro_[0] += gyro[0];
        block_gyro_[1] += gyro[1];
        block_gyro_[2] += gyro[2];
        block_gyro_n_++;
      }
    }
    if (block_n_ < cfg_.accl_block)
    {
      return;
    }

    const float inv = 1.0f / static_cast<float>(block_n_);
    const float x[3] = {block_[0] * inv, block_[1] * inv, block_[2] * inv};
    const float ts = block_time_;
    const float accl_norm = std::sqrt(block_a2_ * inv);
    float rate2 = 1e30f;
    if (block_gyro_n_ > 0u)
    {
      const float ginv = 1.0f / static_cast<float>(block_gyro_n_);
      rate2 = (block_gyro_[0] * block_gyro_[0] + block_gyro_[1] * block_gyro_[1] +
               block_gyro_[2] * block_gyro_[2]) *
              ginv * ginv;
    }
    block_[0] = block_[1] = block_[2] = 0.0f;
    block_gyro_[0] = block_gyro_[1] = block_gyro_[2] = 0.0f;
    block_n_ = 0u;
    block_gyro_n_ = 0u;
    block_time_ = 0.0f;
    block_a2_ = 0.0f;

    bool clip_new = false;
    if (cfg_.clip_rate > 0.0f)
    {
      clip_new = clip_hit_;
      clipped_ = clipped_ || clip_new;
    }
    clip_hit_ = false;
    const bool fast_new = (cfg_.clip_rate > 0.0f && cfg_.fast_rate > 0.0f) && fast_hit_;
    fast_hit_ = false;

    // UpdateRest 放在 clip_new 更新之后，且含新饱和事件的块禁止消耗一次性的静止跳变机会
    // UpdateRest runs after clip_new; a clipped block never consumes the one-shot snap
    const bool full = UpdateRest(x, accl_norm, rate2, ts, !clip_new);

    const bool was_init = aligned_ && (init_time_ >= cfg_.tau);
    if (cfg_.clip_rate > 0.0f)
    {
      if (clip_new && was_init)
      {
        recovering_ = true;
        recover_restart_ = true;
        recover_fast_ = recover_fast_ || fast_new;
      }

      const bool trusted = rate2 < cfg_.recover_trust_rate * cfg_.recover_trust_rate;
      if (recover_restart_ && trusted)
      {
        recover_restart_ = false;
        for (int i = 0; i < 3; i++)
        {
          lp1_[i] = x[i];
          lp2_[i] = x[i];
        }
      }

      if (init_time_ < cfg_.tau)
      {
        init_n_ += 1.0f;
        init_time_ += ts;
        for (int i = 0; i < 3; i++)
        {
          lp1_[i] += (x[i] - lp1_[i]) / init_n_;
          lp2_[i] = lp1_[i];
        }
      }
      else if (!recovering_ || trusted)
      {
        const float k = ts / (0.5f * (recovering_ ? cfg_.recover_tau : cfg_.tau) + ts);
        for (int i = 0; i < 3; i++)
        {
          lp1_[i] += k * (x[i] - lp1_[i]);
          lp2_[i] += k * (lp1_[i] - lp2_[i]);
        }
      }
    }
    else
    {
      if (init_time_ < cfg_.tau)
      {
        init_n_ += 1.0f;
        init_time_ += ts;
        for (int i = 0; i < 3; i++)
        {
          lp1_[i] += (x[i] - lp1_[i]) / init_n_;
          lp2_[i] = lp1_[i];
        }
      }
      else
      {
        const float k = ts / (0.5f * cfg_.tau + ts);
        for (int i = 0; i < 3; i++)
        {
          lp1_[i] += k * (x[i] - lp1_[i]);
          lp2_[i] += k * (lp1_[i] - lp2_[i]);
        }
      }
    }

    float v[3];
    Rotate(aq_, lp2_, v);
    const float n2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if (!(n2 > 1e-12f) || !std::isfinite(n2))
    {
      return;
    }
    const float rn = 1.0f / std::sqrt(n2);
    const float vz = std::clamp(v[2] * rn, -1.0f, 1.0f);
    float corr[4];
    const float qw = std::sqrt(0.5f * (vz + 1.0f));
    if (qw > 1e-6f)
    {
      corr[0] = qw;
      corr[1] = 0.5f * v[1] * rn / qw;
      corr[2] = -0.5f * v[0] * rn / qw;
      corr[3] = 0.0f;
    }
    else
    {
      corr[0] = 0.0f;
      corr[1] = 1.0f;
      corr[2] = 0.0f;
      corr[3] = 0.0f;
    }

    // 首次有效对齐必须允许全步对齐（was_init == false），即使 tau < ts
    // The very first alignment applies without rate limit even if tau < ts
    if (was_init && !full)
    {
      const bool trusted = rate2 < cfg_.recover_trust_rate * cfg_.recover_trust_rate;
      const float s = std::sqrt(corr[1] * corr[1] + corr[2] * corr[2]);
      float limit = 0.5f * (recovering_ ? cfg_.recover_rate : cfg_.max_rate) * ts;
      if (recover_fast_ && trusted)
      {
        const float fast = s * ts / cfg_.recover_fast_time;
        if (fast > limit)
        {
          limit = fast < 1.0f ? fast : 1.0f;
        }
      }
      if (s > limit)
      {
        if (limit > 1.0f)
        {
          limit = 1.0f;
        }
        const float scale = limit / s;
        corr[0] = std::sqrt(1.0f - limit * limit);
        corr[1] *= scale;
        corr[2] *= scale;
      }
    }
    if (recovering_)
    {
      recover_end_time_ =
          (!clip_new && Angle2(v) < cfg_.recover_end_sin2) ? recover_end_time_ + ts : 0.0f;
      if (recover_end_time_ >= cfg_.recover_end_time)
      {
        recovering_ = false;
        recover_restart_ = false;
        recover_fast_ = false;
        recover_end_time_ = 0.0f;
      }
    }
    Mul(corr, aq_, q);
    Normalize(q, aq_);
    aligned_ = true;
  }

  /**
   * @brief 获取当前姿态 aq * gq，并与上一次输出保持同半球符号连续。
   *        Get current attitude aq * gq, preserving hemisphere sign continuity.
   */
  void Quaternion(float out[4]) const
  {
    float q[4];
    Mul(aq_, gq_, q);
    Normalize(q, out);
    const float dot = out[0] * prev_out_[0] + out[1] * prev_out_[1] +
                      out[2] * prev_out_[2] + out[3] * prev_out_[3];
    if (dot < 0.0f)
    {
      out[0] = -out[0];
      out[1] = -out[1];
      out[2] = -out[2];
      out[3] = -out[3];
    }
    prev_out_[0] = out[0];
    prev_out_[1] = out[1];
    prev_out_[2] = out[2];
    prev_out_[3] = out[3];
  }

  /// 是否判为静止 / Whether rest is detected.
  bool Rest() const { return rest_; }

  /// 上次一步校正之后角速度是否接近过量程 / Whether rate approached full scale.
  bool Clipped() const { return clipped_; }

  /// 是否处于饱和后的恢复状态 / Whether recovering after near-full-scale rate.
  bool Recovering() const { return recovering_; }

 private:
  static Config MakeTauConfig(float tau)
  {
    Config cfg;
    cfg.tau = tau;
    return cfg;
  }

  static float ValidPosFinite(float v, float fallback)
  {
    return (std::isfinite(v) && v > 0.0f) ? v : fallback;
  }

  static float ValidNonNegFinite(float v, float fallback)
  {
    return (std::isfinite(v) && v >= 0.0f) ? v : fallback;
  }

  static Config SanitizeConfig(Config cfg)
  {
    cfg.tau = ValidPosFinite(cfg.tau, 3.0f);
    if (cfg.accl_block == 0u)
    {
      cfg.accl_block = 1u;
    }
    cfg.max_rate = ValidNonNegFinite(cfg.max_rate, 0.008726646f);
    if (!std::isfinite(cfg.clip_rate) || cfg.clip_rate <= 0.0f)
    {
      cfg.clip_rate = 0.0f;
      cfg.fast_rate = 0.0f;
    }
    else if (!std::isfinite(cfg.fast_rate) || cfg.fast_rate <= 0.0f)
    {
      cfg.fast_rate = 0.0f;  // 明确保持关闭快速恢复 / Keep fast recovery disabled
    }
    else if (cfg.fast_rate < cfg.clip_rate)
    {
      cfg.fast_rate = cfg.clip_rate;
    }
    cfg.recover_rate = ValidPosFinite(cfg.recover_rate, 0.03490659f);
    cfg.recover_tau = ValidPosFinite(cfg.recover_tau, 0.5f);
    cfg.recover_trust_rate = ValidPosFinite(cfg.recover_trust_rate, 5.0f);
    cfg.recover_fast_time = ValidPosFinite(cfg.recover_fast_time, 0.25f);
    cfg.recover_end_sin2 = ValidPosFinite(cfg.recover_end_sin2, 7.6152e-5f);
    cfg.recover_end_time = ValidPosFinite(cfg.recover_end_time, 1.0f);
    cfg.rest_accl_tau = ValidPosFinite(cfg.rest_accl_tau, 0.2f);
    cfg.rest_accl_limit = ValidPosFinite(cfg.rest_accl_limit, 0.05f);
    cfg.rest_rate_limit = ValidPosFinite(cfg.rest_rate_limit, 0.05f);
    cfg.rest_time = ValidPosFinite(cfg.rest_time, 1.0f);
    cfg.min_accl_norm = std::min(ValidPosFinite(cfg.min_accl_norm, 0.1f), 100.0f);
    cfg.max_accl_norm = std::min(ValidPosFinite(cfg.max_accl_norm, 100.0f), 1000.0f);
    if (cfg.max_accl_norm < cfg.min_accl_norm)
    {
      cfg.max_accl_norm = std::min(cfg.min_accl_norm * 10.0f, 1000.0f);
    }
    cfg.max_dt = std::min(ValidPosFinite(cfg.max_dt, 0.1f), 10.0f);
    return cfg;
  }

  bool UpdateRest(const float x[3], float accl_norm, float rate2, float ts,
                  bool allow_snap)
  {
    accl_lpf_ += ts / (cfg_.rest_accl_tau + ts) * (accl_norm - accl_lpf_);
    const bool quiet = std::isfinite(accl_lpf_) &&
                       std::fabs(accl_lpf_ - 1.0f) < cfg_.rest_accl_limit &&
                       rate2 < cfg_.rest_rate_limit * cfg_.rest_rate_limit;
    if (!quiet)
    {
      rest_ = false;
      rest_entered_ = false;
      rest_time_ = 0.0f;
      rest_n_ = 0.0f;
      rest_sum_[0] = rest_sum_[1] = rest_sum_[2] = 0.0f;
      return false;
    }
    if (rest_entered_)
    {
      return false;
    }
    rest_time_ += ts;
    rest_n_ += 1.0f;
    rest_sum_[0] += x[0];
    rest_sum_[1] += x[1];
    rest_sum_[2] += x[2];
    if (rest_time_ < cfg_.rest_time)
    {
      return false;
    }
    rest_ = true;
    if (!allow_snap || init_time_ < cfg_.tau)
    {
      return false;
    }
    rest_entered_ = true;
    if (!clipped_ || rest_n_ <= 0.0f)
    {
      return false;
    }
    const float inv = 1.0f / rest_n_;
    const float m[3] = {rest_sum_[0] * inv, rest_sum_[1] * inv, rest_sum_[2] * inv};
    clipped_ = false;
    for (int i = 0; i < 3; i++)
    {
      lp1_[i] = m[i];
      lp2_[i] = m[i];
    }
    return true;
  }

  static float Angle2(const float r[3])
  {
    const float h2 = r[0] * r[0] + r[1] * r[1];
    const float n2 = h2 + r[2] * r[2];
    return (r[2] > 0.0f && n2 > 0.0f) ? h2 / n2 : 1.0f;
  }

  static void Mul(const float a[4], const float b[4], float out[4])
  {
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
  }

  static void Normalize(const float q[4], float out[4])
  {
    const float n2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (!(n2 > 1e-12f) || !std::isfinite(n2))
    {
      out[0] = 1.0f;
      out[1] = 0.0f;
      out[2] = 0.0f;
      out[3] = 0.0f;
      return;
    }
    const float r = 1.0f / std::sqrt(n2);
    out[0] = q[0] * r;
    out[1] = q[1] * r;
    out[2] = q[2] * r;
    out[3] = q[3] * r;
  }

  static void Rotate(const float q[4], const float v[3], float out[3])
  {
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    out[0] = (1.0f - 2.0f * (y * y + z * z)) * v[0] + 2.0f * (x * y - w * z) * v[1] +
             2.0f * (x * z + w * y) * v[2];
    out[1] = 2.0f * (x * y + w * z) * v[0] + (1.0f - 2.0f * (x * x + z * z)) * v[1] +
             2.0f * (y * z - w * x) * v[2];
    out[2] = 2.0f * (x * z - w * y) * v[0] + 2.0f * (y * z + w * x) * v[1] +
             (1.0f - 2.0f * (x * x + y * y)) * v[2];
  }

  Config cfg_;
  float min_accl_norm_sq_ = 0.01f;
  float max_accl_norm_sq_ = 10000.0f;
  float gq_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  float aq_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  mutable float prev_out_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  float block_[3] = {};
  uint32_t block_n_ = 0u;
  float block_time_ = 0.0f;
  float block_a2_ = 0.0f;
  float block_gyro_[3] = {};
  uint32_t block_gyro_n_ = 0u;
  float lp1_[3] = {};
  float lp2_[3] = {};
  float init_n_ = 0.0f;
  float init_time_ = 0.0f;
  bool aligned_ = false;
  bool clip_hit_ = false;
  bool fast_hit_ = false;
  bool clipped_ = false;
  bool recovering_ = false;
  bool recover_restart_ = false;
  bool recover_fast_ = false;
  float recover_end_time_ = 0.0f;
  float accl_lpf_ = 1.0f;
  bool rest_ = false;
  bool rest_entered_ = false;
  float rest_time_ = 0.0f;
  float rest_n_ = 0.0f;
  float rest_sum_[3] = {};
};

/**
 * @brief 静止在线零偏学习器（ZARU）：使用纯 float Welford 在线方差，同时检查
 *        |a|≈1g 均值及单样本块内振动幅度，避免近失重与高频振荡误触发静止学习。
 *        Zero Angular Rate Update (ZARU) bias estimator using float Welford online
 *        variance, |a|~1g mean check, and per-sample oscillation rejection.
 */
class ZaruEstimator
{
 public:
  static constexpr float STATIC_BLOCK_S = 0.05f;
  static constexpr uint32_t STATIC_WINDOW_BLOCKS = 20u;
  static constexpr float STATIC_GYRO_STD = 4e-3f;
  static constexpr float STATIC_ACCL_STD = 6e-3f;
  static constexpr float STATIC_ACCL_MEAN = 0.15f;
  static constexpr float STATIC_GYRO_MEAN = 5e-3f;
  static constexpr float STATIC_SAMPLE_DEV = 0.05f;
  static constexpr uint32_t STATIC_MIN_WINDOWS = 2u;
  static constexpr float ZARU_TAU = 60.0f;
  static constexpr float ZARU_FAST_TAU = 15.0f;
  static constexpr float ZARU_FAST_TIME = 60.0f;
  static constexpr float BIAS_LIMIT = 0.05f;

  explicit ZaruEstimator(bool enabled = true, float max_dt = 0.1f)
      : enabled_(enabled),
        max_dt_((std::isfinite(max_dt) && max_dt > 0.0f) ? max_dt : 0.1f)
  {
  }

  /// 开启或关闭学习（关闭时保留已学到的零偏，仅重置未完成窗口）
  /// Enable or disable learning (preserving already-learned bias on disable)
  void SetEnabled(bool enabled)
  {
    enabled_ = enabled;
    if (!enabled_)
    {
      static_ = false;
      static_windows_ = 0u;
      ResetWindow();
    }
  }

  bool Enabled() const { return enabled_; }
  bool Static() const { return static_; }

  void Bias(float out[3]) const
  {
    out[0] = online_bias_[0];
    out[1] = online_bias_[1];
    out[2] = online_bias_[2];
  }

  /// 完全重置（含已学零偏和统计窗口）
  /// Full reset (clears learned bias and statistics)
  void Reset()
  {
    online_bias_[0] = online_bias_[1] = online_bias_[2] = 0.0f;
    static_ = false;
    static_windows_ = 0u;
    learn_time_ = 0.0f;
    ResetWindow();
  }

  /// 仅重置静止判别状态与统计窗口，保留已学偏置
  /// Clear static qualification and unfinished accumulators, keeping learned bias
  void ResetStatic()
  {
    static_ = false;
    static_windows_ = 0u;
    ResetWindow();
  }

  /// 清空未完成的统计块与窗
  /// Reset the current block and window accumulators
  void ResetWindow()
  {
    for (int i = 0; i < 3; i++)
    {
      block_gyro_sum_[i] = 0.0f;
      win_gyro_mean_[i] = 0.0f;
      win_gyro_m2_[i] = 0.0f;
    }
    block_max_dev_ = 0.0f;
    win_max_dev_ = 0.0f;
    block_accl_sum_ = 0.0f;
    block_accl_max_dev_ = 0.0f;
    win_accl_mean_ = 0.0f;
    win_accl_m2_ = 0.0f;
    win_accl_max_dev_ = 0.0f;
    block_time_ = 0.0f;
    window_time_ = 0.0f;
    block_n_ = 0u;
    win_blocks_ = 0u;
  }

  /**
   * @brief 喂入一个样本更新静止状态与在线零偏。
   *        Update static detection and online bias from one sample.
   */
  void Update(const float gyro[3], const float accl[3], float dt, bool accl_fresh)
  {
    if (!enabled_)
    {
      return;
    }
    if (gyro == nullptr || accl == nullptr || !accl_fresh || !std::isfinite(dt) ||
        dt <= 0.0f || dt > max_dt_)
    {
      ResetStatic();
      return;
    }

    const float g2 = gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2];
    const float a2 = accl[0] * accl[0] + accl[1] * accl[1] + accl[2] * accl[2];
    if (!std::isfinite(g2) || !std::isfinite(a2) || !(a2 > 0.0f) || !(a2 <= 10000.0f))
    {
      ResetStatic();
      return;
    }

    for (int i = 0; i < 3; i++)
    {
      block_gyro_sum_[i] += gyro[i];
      const float dev = std::fabs(gyro[i] - online_bias_[i]);
      if (dev > block_max_dev_)
      {
        block_max_dev_ = dev;
      }
    }
    const float accl_err = std::sqrt(a2) - 1.0f;
    const float accl_abs_err = std::fabs(accl_err);
    if (accl_abs_err > block_accl_max_dev_)
    {
      block_accl_max_dev_ = accl_abs_err;
    }
    block_accl_sum_ += accl_err;
    block_n_++;
    block_time_ += dt;
    if (block_time_ < STATIC_BLOCK_S || block_n_ == 0u)
    {
      return;
    }

    const float inv = 1.0f / static_cast<float>(block_n_);
    win_blocks_++;
    const float invk = 1.0f / static_cast<float>(win_blocks_);
    for (int i = 0; i < 3; i++)
    {
      const float m = block_gyro_sum_[i] * inv;
      const float d1 = m - win_gyro_mean_[i];
      win_gyro_mean_[i] += d1 * invk;
      const float d2 = m - win_gyro_mean_[i];
      win_gyro_m2_[i] += d1 * d2;
      block_gyro_sum_[i] = 0.0f;
    }
    if (block_max_dev_ > win_max_dev_)
    {
      win_max_dev_ = block_max_dev_;
    }
    block_max_dev_ = 0.0f;

    if (block_accl_max_dev_ > win_accl_max_dev_)
    {
      win_accl_max_dev_ = block_accl_max_dev_;
    }
    block_accl_max_dev_ = 0.0f;

    const float am = block_accl_sum_ * inv;
    const float ad1 = am - win_accl_mean_;
    win_accl_mean_ += ad1 * invk;
    const float ad2 = am - win_accl_mean_;
    win_accl_m2_ += ad1 * ad2;

    block_accl_sum_ = 0.0f;
    block_n_ = 0u;
    window_time_ += block_time_;
    block_time_ = 0.0f;

    if (win_blocks_ < STATIC_WINDOW_BLOCKS)
    {
      return;
    }

    const float invw = 1.0f / static_cast<float>(win_blocks_);
    const float accl_var = (win_accl_m2_ > 0.0f) ? (win_accl_m2_ * invw) : 0.0f;
    bool still = (std::fabs(win_accl_mean_) < STATIC_ACCL_MEAN) &&
                 (win_accl_max_dev_ < STATIC_ACCL_MEAN) &&
                 (accl_var < STATIC_ACCL_STD * STATIC_ACCL_STD) &&
                 (win_max_dev_ < STATIC_SAMPLE_DEV);
    float mean[3];
    for (int i = 0; i < 3; i++)
    {
      mean[i] = win_gyro_mean_[i];
      const float gyro_var =
          (win_gyro_m2_[i] > 0.0f) ? (win_gyro_m2_[i] * invw) : 0.0f;
      still = still && (gyro_var < STATIC_GYRO_STD * STATIC_GYRO_STD) &&
              (std::fabs(mean[i] - online_bias_[i]) < STATIC_GYRO_MEAN);
      win_gyro_mean_[i] = 0.0f;
      win_gyro_m2_[i] = 0.0f;
    }

    const float tau = (learn_time_ < ZARU_FAST_TIME) ? ZARU_FAST_TAU : ZARU_TAU;
    const float gain = std::clamp(window_time_ / tau, 0.0f, 1.0f);
    static_windows_ = still ? (static_windows_ + 1u) : 0u;
    static_ = static_windows_ >= STATIC_MIN_WINDOWS;
    if (static_ && learn_time_ < ZARU_FAST_TIME)
    {
      learn_time_ += window_time_;
    }

    win_accl_mean_ = 0.0f;
    win_accl_m2_ = 0.0f;
    win_max_dev_ = 0.0f;
    win_accl_max_dev_ = 0.0f;
    win_blocks_ = 0u;
    window_time_ = 0.0f;

    if (static_)
    {
      for (int i = 0; i < 3; i++)
      {
        online_bias_[i] = std::clamp(online_bias_[i] + (mean[i] - online_bias_[i]) * gain,
                                     -BIAS_LIMIT, BIAS_LIMIT);
      }
    }
  }

 private:
  bool enabled_ = true;
  float max_dt_ = 0.1f;
  float online_bias_[3] = {};
  float block_gyro_sum_[3] = {};
  float win_gyro_mean_[3] = {};
  float win_gyro_m2_[3] = {};
  float block_max_dev_ = 0.0f;
  float win_max_dev_ = 0.0f;
  float block_accl_sum_ = 0.0f;
  float block_accl_max_dev_ = 0.0f;
  float win_accl_mean_ = 0.0f;
  float win_accl_m2_ = 0.0f;
  float win_accl_max_dev_ = 0.0f;
  float block_time_ = 0.0f;
  float window_time_ = 0.0f;
  uint32_t block_n_ = 0u;
  uint32_t win_blocks_ = 0u;
  uint32_t static_windows_ = 0u;
  bool static_ = false;
  float learn_time_ = 0.0f;
};

/**
 * @brief 采样周期估计器（用于诊断遥测）：首次更新仅建立时间起点；首个有效间隔
 *        直接初始化周期，后续有效间隔以 0.1 % IIR 平滑并拒绝非有限/非正/超限间隔。
 *        Sample period estimator (diagnostic telemetry): initializes directly from the
 *        first valid interval and applies 0.1% IIR with bounds checks.
 */
class SamplePeriod
{
 public:
  explicit SamplePeriod(float max_dt = 0.1f)
      : max_dt_((std::isfinite(max_dt) && max_dt > 0.0f) ? max_dt : 0.1f)
  {
  }

  /// 更新采样间隔 / Record one update interval in s.
  bool Update(float elapsed_s)
  {
    if (!started_)
    {
      started_ = true;
      return false;
    }
    if (!std::isfinite(elapsed_s) || elapsed_s <= 0.0f || elapsed_s > max_dt_)
    {
      return false;
    }
    if (!initialized_)
    {
      dt_ = elapsed_s;
      initialized_ = true;
    }
    else
    {
      dt_ = elapsed_s * 0.001f + dt_ * 0.999f;
    }
    return true;
  }

  void Reset()
  {
    dt_ = 0.0f;
    started_ = false;
    initialized_ = false;
  }

  bool Initialized() const { return initialized_; }
  float Dt() const { return dt_; }

 private:
  float max_dt_ = 0.1f;
  float dt_ = 0.0f;
  bool started_ = false;
  bool initialized_ = false;
};

/**
 * @brief 把两个 [-π, π] 内角度的差折回 [-π, π]。
 *        Wrap the difference of two angles in [-π, π] back into [-π, π].
 */
inline float WrapAngleDiff(float diff)
{
  constexpr float PI = 3.14159265f;
  if (diff > PI)
  {
    return diff - 2.0f * PI;
  }
  if (diff < -PI)
  {
    return diff + 2.0f * PI;
  }
  return diff;
}

}  // namespace TiltAHRSDetail
