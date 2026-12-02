// Host unit test for TiltAHRSDetail::TiltFilter (TiltFilter.hpp).
// 主机单元测试：TiltAHRSDetail::TiltFilter（TiltFilter.hpp）。
//
// Built-in checks (no arguments):
// 内置检查（不带参数）：
//   1. Still and tilted 30 deg about x: the attitude converges to the accelerometer tilt.
//      静止、绕 x 倾斜 30°：姿态收敛到加速度计给出的倾角。
//   2. Constant rotation about z with the board level: the tilt stays level and the yaw
//      follows the integrated rate.
//      水平放置、绕 z 匀速转：倾角保持水平，航向跟随积分。
//   3. A wrong initial tilt (accelerometer direction changed after start-up) is corrected
//      at the rate limit, and no output is NaN.
//      启动后加速度方向突变（初始倾角错误）：按速率上限校正，输出没有 NaN。
//   4. Correction limits: rate limit, recovery after a rate close to full scale, rest
//      entry (no step without a clip, also under a steady acceleration), the rest window,
//      a rest that began during start-up.
//      校正限制：速率上限、角速度接近量程后的恢复、进入静止时的动作（没有接近量程时不一步
//      校正，匀加速时也一样）、静止的判定范围、启动期间开始的静止。
//   5. At 1 kHz a block is 20 ms: rate limits and durations stay in seconds.
//      1 kHz 时分块为 20 ms：速率上限和各段时间仍按秒计。
//   6. Sample period and angle difference: the first update leaves the period unchanged,
//      and a yaw difference across ±180° comes back as the short way round.
//      采样周期和角度差：第一次更新不改变周期，跨过 ±180° 的航向差按短的方向算。
//
// Replay mode: `tilt_filter_test <in.bin> <out.bin>` reads float32 records
// (dt, then gx gy gz ax ay az per sample) and writes float32 w x y z per sample, for the
// comparison with the Python reference outside this repository.
// 回放模式：读 float32 记录（先 dt，再每样本 gx gy gz ax ay az），每样本写 float32 w x y
// z，用于和仓库外的 Python 参考实现对比。
//
// Build: g++ -std=c++17 -O2 -Wall -Wextra -I.. tilt_filter_test.cpp -o tilt_filter_test

#include <cmath>
#include <cstdio>
#include <vector>

#include "TiltFilter.hpp"

using TiltAHRSDetail::TiltFilter;

// 一个加速度分块（20 个 0.5 ms 样本）内的校正上限，单位度
// Correction limit in degrees within one accelerometer block (20 samples of 0.5 ms)
static constexpr TiltFilter::Config kDefaultCfg{};
static constexpr float MAX_DEG_PER_BLOCK = kDefaultCfg.max_rate * 57.29578f * 0.01f;
static constexpr float RECOVER_DEG_PER_BLOCK =
    kDefaultCfg.recover_rate * 57.29578f * 0.01f;
static TiltFilter::Config FullScaleCfg(float tau)
{
  auto cfg = TiltFilter::Config::FromGyroFullScaleDps(tau, 2000.0f, 0.02f);
  cfg.clip_rate = 30.0f;
  cfg.fast_rate = 34.5f;
  return cfg;
}

static int failures = 0;

static void Check(bool ok, const char* what)
{
  if (!ok)
  {
    std::printf("FAIL: %s\n", what);
    failures++;
  }
}

static float TiltDeg(const float q[4])
{
  // angle between the body z axis in the earth frame and earth z
  const float zz = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
  return std::acos(std::fmax(-1.0f, std::fmin(1.0f, zz))) * 57.29578f;
}

// 小角度下的倾角；acos 在接近 1 时分辨率只有约 0.03°
// Tilt at small angles; acos has a resolution of only about 0.03 deg close to 1
static float SmallTiltDeg(const float q[4])
{
  return 2.0f * std::sqrt(q[1] * q[1] + q[2] * q[2]) * 57.29578f;
}

static float RollDeg(const float q[4])
{
  return std::atan2(2.0f * (q[0] * q[1] + q[2] * q[3]),
                    1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])) *
         57.29578f;
}

static float YawDeg(const float q[4])
{
  return std::atan2(2.0f * (q[0] * q[3] + q[1] * q[2]),
                    1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) *
         57.29578f;
}

// tau_acc 为 6 s 时，平放静止到启动结束之后，再用陀螺仪造出 deg 度绕 x 的误差，补齐到块边
// 界。
// With a tau_acc of 6 s: level and still until after start-up, then a gyro-made error of
// deg about x, padded to a block boundary.
static void MakeError(TiltFilter& f, float deg, float dt)
{
  const float g0[3] = {0.0f, 0.0f, 0.0f};
  const float g1[3] = {0.5f, 0.0f, 0.0f};
  const float a[3] = {0.0f, 0.0f, 1.0f};
  for (int i = 0; i < 14000; i++)
  {
    f.Update(g0, a, dt);
  }
  const int n = static_cast<int>(deg / (0.5f * 57.29578f * dt) + 0.5f);
  for (int i = 0; i < n; i++)
  {
    f.Update(g1, a, dt);
  }
  for (int i = 0; i < (20 - n % 20) % 20; i++)
  {
    f.Update(g0, a, dt);
  }
}

static float ErrorDeg(const TiltFilter& f)
{
  float q[4];
  f.Quaternion(q);
  return std::fabs(RollDeg(q));
}

static float TiltDeg2(const TiltFilter& f)
{
  float q[4];
  f.Quaternion(q);
  return TiltDeg(q);
}

static int Replay(const char* in_path, const char* out_path)
{
  FILE* fi = std::fopen(in_path, "rb");
  FILE* fo = std::fopen(out_path, "wb");
  if (fi == nullptr || fo == nullptr)
  {
    std::printf("cannot open files\n");
    return 2;
  }
  float dt = 0.0f;
  if (std::fread(&dt, sizeof(dt), 1, fi) != 1)
  {
    return 2;
  }
  TiltFilter f(FullScaleCfg(6.0f));
  float rec[6];
  while (std::fread(rec, sizeof(float), 6, fi) == 6)
  {
    f.Update(rec, rec + 3, dt);
    float q[4];
    f.Quaternion(q);
    std::fwrite(q, sizeof(float), 4, fo);
  }
  std::fclose(fi);
  std::fclose(fo);
  return 0;
}

int main(int argc, char** argv)
{
  if (argc == 3)
  {
    return Replay(argv[1], argv[2]);
  }
  const float dt = 0.0005f;
  {
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, std::sin(0.5235988f), std::cos(0.5235988f)};
    float q[4] = {};
    for (int i = 0; i < 20000; i++)
    {
      f.Update(g, a, dt);
    }
    f.Quaternion(q);
    Check(std::fabs(RollDeg(q) - 30.0f) < 0.01f, "still 30 deg tilt converges");
  }
  {
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 1.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    float q[4] = {};
    const int n = 20000;  // 10 s at 1 rad/s
    for (int i = 0; i < n; i++)
    {
      f.Update(g, a, dt);
    }
    f.Quaternion(q);
    const float expect = std::remainder(10.0f * 57.29578f, 360.0f);
    Check(TiltDeg(q) < 0.01f, "level during z rotation");
    Check(std::fabs(std::remainder(YawDeg(q) - expect, 360.0f)) < 0.05f,
          "yaw follows gyro");
  }
  {
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, std::sin(0.3490659f), std::cos(0.3490659f)};
    float q[4] = {};
    bool finite = true;
    float at_25 = 0.0f;
    for (int i = 0; i < 110000; i++)
    {
      f.Update(g, i < 10000 ? a0 : a1, dt);
      f.Quaternion(q);
      finite = finite && std::isfinite(q[0]) && std::isfinite(q[1]) &&
               std::isfinite(q[2]) && std::isfinite(q[3]);
      if (i == 50000)
      {
        at_25 = RollDeg(q);
      }
    }
    Check(at_25 > 9.0f && at_25 < 10.3f, "20 deg error is half corrected after 20 s");
    Check(finite, "no NaN");
    Check(std::fabs(RollDeg(q) - 20.0f) < 0.1f,
          "20 deg error corrected at the rate limit");
  }
  {
    // one NaN/Inf sample of each kind must not poison the state
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, std::sin(0.1745329f), std::cos(0.1745329f)};
    const float nan = std::nanf("");
    const float bad_a[3] = {nan, 0.0f, 1.0f};
    const float bad_g[3] = {INFINITY, 0.0f, 0.0f};
    float q[4] = {};
    bool finite = true;
    for (int i = 0; i < 30000; i++)
    {
      f.Update(i == 12000 ? bad_g : g, i == 11000 ? bad_a : a, dt);
      f.Quaternion(q);
      finite = finite && std::isfinite(q[0]) && std::isfinite(q[1]);
    }
    Check(finite, "NaN/Inf samples are skipped");
    Check(std::fabs(RollDeg(q) - 10.0f) < 0.05f, "attitude intact after NaN/Inf samples");
  }
  {
    // 10 s of zero accel, then real accel: init must span tau of real data, not jump
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float z[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, std::sin(0.5235988f), std::cos(0.5235988f)};
    float q[4] = {};
    for (int i = 0; i < 20000; i++)
    {
      f.Update(g, z, dt);
    }
    float last = 0.0f;
    for (int i = 0; i < 20000; i++)
    {
      f.Update(g, a, dt);
      f.Quaternion(q);
      last = RollDeg(q);
    }
    Check(std::fabs(last - 30.0f) < 0.05f, "converges after an accel dropout");
  }
  {
    // the time of an accel dropout does not count towards init: the running mean is still
    // open
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float z[3] = {0.0f, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, std::sin(0.3490659f), std::cos(0.3490659f)};
    float q[4] = {};
    for (int i = 0; i < 20000; i++)
    {
      f.Update(g, z, dt);
    }
    for (int i = 0; i < 2000; i++)
    {
      f.Update(g, a0, dt);
    }
    for (int i = 0; i < 1000; i++)
    {
      f.Update(g, a1, dt);
    }
    f.Quaternion(q);
    Check(RollDeg(q) > 5.0f && RollDeg(q) < 8.0f, "dropout time does not end init");
  }
  {
    // accel along -z (upside down) and a tilted board rotating about earth z
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float down[3] = {0.0f, 0.0f, -1.0f};
    float q[4] = {};
    for (int i = 0; i < 20000; i++)
    {
      f.Update(g, down, dt);
    }
    f.Quaternion(q);
    Check(TiltDeg(q) > 179.9f, "upside down");
  }
  {
    TiltFilter f(FullScaleCfg(3.0f));
    const float r = 0.3490659f;  // 20 deg roll about x
    const float a[3] = {0.0f, std::sin(r), std::cos(r)};
    // earth-z rotation of 0.5 rad/s seen in a body rolled by r about x
    const float g[3] = {0.0f, 0.5f * std::sin(r), 0.5f * std::cos(r)};
    float q[4] = {};
    for (int i = 0; i < 40000; i++)
    {
      f.Update(g, a, dt);
    }
    f.Quaternion(q);
    Check(std::fabs(TiltDeg(q) - 20.0f) < 0.05f,
          "tilt kept while rotating about earth z");
  }
  {
    // accel direction jumps 10 deg during rest: no action at rest, only the rate limit
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, std::sin(0.1745329f), std::cos(0.1745329f)};
    float q[4] = {};
    for (int i = 0; i < 10000; i++)  // 5 s
    {
      f.Update(g, a0, dt);
    }
    Check(f.Rest(), "rest detected while still");
    float max_step = 0.0f;
    float last = 0.0f;
    float at_4 = 0.0f;
    for (int i = 0; i < 60000; i++)  // 30 s
    {
      f.Update(g, a1, dt);
      f.Quaternion(q);
      max_step = std::fmax(max_step, std::fabs(RollDeg(q) - last));
      last = RollDeg(q);
      if (i == 8000)
      {
        at_4 = last;
      }
    }
    Check(at_4 > 1.5f && at_4 < 2.05f, "rate limit is 0.5 deg/s");
    Check(max_step < 1.1f * MAX_DEG_PER_BLOCK,
          "one block corrects at most the rate limit");
    Check(std::fabs(last - 10.0f) < 0.1f, "corrected at the rate limit");
  }
  {
    // an error of 10 deg without a clip: rest entry does not step, the rate limit applies
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float g1[3] = {0.1f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    float q[4] = {};
    for (int i = 0; i < 10000; i++)
    {
      f.Update(g0, a, dt);
    }
    for (int i = 0; i < 3491; i++)  // 10 deg
    {
      f.Update(g1, a, dt);
    }
    Check(!f.Rest(), "rotating is not rest");
    f.Quaternion(q);
    float last = RollDeg(q);
    float max_step = 0.0f;
    for (int i = 0; i < 4000; i++)  // 2 s, rest entry at about 1 s
    {
      f.Update(g0, a, dt);
      f.Quaternion(q);
      max_step = std::fmax(max_step, std::fabs(RollDeg(q) - last));
      last = RollDeg(q);
    }
    Check(f.Rest(), "rest after the rest time");
    Check(max_step < 1.1f * MAX_DEG_PER_BLOCK,
          "error above 5 deg does not step at rest entry");
    Check(std::fabs(last) > 8.0f, "error above 5 deg stays limited after rest entry");
  }
  {
    // a steady 0.1 g after a turn passes the rest test; it must not pull the tilt at once
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float gz[3] = {0.0f, 0.0f, 0.5f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.1f, 0.0f, 1.0f};  // 5.7 deg apparent tilt, 5 mg above 1 g
    float q[4] = {};
    for (int i = 0; i < 10000; i++)
    {
      f.Update(g0, a0, dt);
    }
    for (int i = 0; i < 1200; i++)  // 0.6 s turn about z
    {
      f.Update(gz, a0, dt);
    }
    f.Quaternion(q);
    const float start = SmallTiltDeg(q);
    float peak = 0.0f;
    for (int i = 0; i < 6000; i++)  // 3 s of steady acceleration, rest entry at about 1 s
    {
      f.Update(g0, a1, dt);
      f.Quaternion(q);
      peak = std::fmax(peak, std::fabs(SmallTiltDeg(q) - start));
    }
    Check(f.Rest(), "steady 0.1 g passes the rest test");
    Check(peak < 1.6f, "steady 0.1 g after a turn is followed at the rate limit only");
  }
  {
    // the magnitude part of the rest test: 15 mg off 1 g is rest, 25 mg is not
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float near_low[3] = {0.0f, 0.0f, 0.985f};
    const float near_high[3] = {0.0f, 0.0f, 1.015f};
    const float far_low[3] = {0.0f, 0.0f, 0.975f};
    TiltFilter f0(FullScaleCfg(3.0f));
    TiltFilter f1(FullScaleCfg(3.0f));
    TiltFilter f2(FullScaleCfg(3.0f));
    for (int i = 0; i < 10000; i++)
    {
      f0.Update(g0, near_low, dt);
      f1.Update(g0, near_high, dt);
      f2.Update(g0, far_low, dt);
    }
    Check(f0.Rest() && f1.Rest(), "15 mg off 1 g is rest");
    Check(!f2.Rest(), "25 mg off 1 g is not rest");
  }
  {
    // an error below 5 deg without a clip: rest entry does nothing
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float g1[3] = {0.1f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    float q[4] = {};
    for (int i = 0; i < 10000; i++)
    {
      f.Update(g0, a, dt);
    }
    for (int i = 0; i < 1396; i++)  // 4 deg
    {
      f.Update(g1, a, dt);
    }
    f.Quaternion(q);
    float last = RollDeg(q);
    float max_step = 0.0f;
    for (int i = 0; i < 4000; i++)  // 2 s, rest entry at about 1 s
    {
      f.Update(g0, a, dt);
      f.Quaternion(q);
      max_step = std::fmax(max_step, std::fabs(RollDeg(q) - last));
      last = RollDeg(q);
    }
    Check(f.Rest(), "at rest after a small error");
    Check(max_step < 1.1f * MAX_DEG_PER_BLOCK,
          "error below 5 deg does not step at rest entry");
    Check(std::fabs(last) > 2.0f, "error below 5 deg stays limited after rest entry");
  }
  {
    // smooth accel during rest is limited like motion
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, 0.1f,
                         1.0f};  // 5 mg above 1 g, stays inside the rest limit
    float q[4] = {};
    for (int i = 0; i < 10000; i++)
    {
      f.Update(g, a0, dt);
    }
    float peak = 0.0f;
    for (int i = 0; i < 4000; i++)  // 2 s
    {
      f.Update(g, a1, dt);
      f.Quaternion(q);
      peak = std::fmax(peak, std::fabs(RollDeg(q)));
    }
    Check(f.Rest(), "smooth 0.1 g stays inside the rest test");
    Check(peak < 1.05f, "smooth accel during rest is not followed quickly");
  }
  {
    // never at rest: the error is still corrected at the rate limit
    TiltFilter f(FullScaleCfg(3.0f));
    const float gp[3] = {0.1f, 0.0f, 0.0f};
    const float gn[3] = {-0.1f, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, std::sin(0.1745329f), std::cos(0.1745329f)};
    float q[4] = {};
    for (int i = 0; i < 80000; i++)  // 40 s
    {
      f.Update(((i / 40) % 2 == 0) ? gp : gn, i < 10000 ? a0 : a1, dt);
    }
    f.Quaternion(q);
    Check(!f.Rest(), "alternating rate is not rest");
    Check(std::fabs(RollDeg(q) - 10.0f) < 0.5f, "corrected without rest");
  }
  {
    // a rate close to full scale: recovery, then full correction at the first rest entry
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float below[3] = {0.0f, 29.9f, 0.0f};
    const float above[3] = {0.0f, 0.0f, -30.0f};
    const float g1[3] = {0.1f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    float q[4] = {};
    for (int i = 0; i < 10000; i++)
    {
      f.Update(g0, a, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      f.Update(i == 5 ? below : g0, a, dt);
    }
    Check(!f.Clipped() && !f.Recovering(), "below the limit is not a trigger");
    TiltFilter h(FullScaleCfg(3.0f));
    for (int i = 0; i < 10000; i++)
    {
      h.Update(g0, a, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      h.Update(i == 5 ? above : g0, a, dt);
    }
    Check(h.Clipped() && h.Recovering(), "a negative rate at the limit is a trigger");
    for (int i = 0; i < 1900; i++)  // 0.95 s
    {
      h.Update(g0, a, dt);
    }
    Check(h.Recovering(), "recovery lasts 1 s even without an error");
    for (int i = 0; i < 300; i++)  // 0.15 s
    {
      h.Update(g0, a, dt);
    }
    Check(!h.Recovering(), "recovery ends after 1 s without an error");
    for (int i = 0; i < 3491; i++)  // 10 deg of gyro-made error
    {
      h.Update(g1, a, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      h.Update(i == 5 ? above : g0, a, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      h.Update(g0, a, dt);
    }
    Check(h.Recovering(), "recovery lasts while the error is large");
    h.Quaternion(q);
    const float start = RollDeg(q);
    float last = start;
    float max_step = 0.0f;
    for (int i = 0; i < 1800; i++)  // 0.9 s, before the rest time
    {
      h.Update(g0, a, dt);
      h.Quaternion(q);
      max_step = std::fmax(max_step, std::fabs(RollDeg(q) - last));
      last = RollDeg(q);
    }
    Check(max_step < 1.1f * RECOVER_DEG_PER_BLOCK, "one block recovers at most 2 deg/s");
    Check(std::fabs(start - last) > 1.2f && std::fabs(start - last) < 1.85f,
          "recovery limit is 2 deg/s");
    Check(h.Recovering() && h.Clipped(),
          "still recovering and flagged before the rest entry");
    for (int i = 0; i < 400; i++)  // 0.2 s
    {
      h.Update(g0, a, dt);
    }
    h.Quaternion(q);
    Check(h.Rest() && !h.Clipped(), "rest entry clears the flag");
    Check(std::fabs(RollDeg(q)) < 0.1f, "corrected at the rest entry after a trigger");
    for (int i = 0; i < 2200; i++)  // 1.1 s
    {
      h.Update(g0, a, dt);
    }
    Check(!h.Recovering(), "recovery ended");
  }
  {
    // the low-pass is fast during recovery: with the fast limit the attitude follows a
    // new direction within a fraction of a second, long before tau_acc would
    TiltFilter f(FullScaleCfg(6.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float hit[3] = {FullScaleCfg(6.0f).fast_rate, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, std::sin(0.4014257f), std::cos(0.4014257f)};  // 23 deg
    for (int i = 0; i < 14000; i++)
    {
      f.Update(g0, a0, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      f.Update(i == 5 ? hit : g0, a0, dt);
    }
    Check(f.Recovering(), "recovering after the trigger");
    for (int i = 0; i < 800; i++)  // 0.4 s
    {
      f.Update(g0, a1, dt);
    }
    const float e = ErrorDeg(f);
    Check(e > 2.0f && e < 14.0f, "low-pass is fast during recovery");
  }
  {
    // a trigger makes a rest entry correct in full even below 5 deg
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float g1[3] = {0.1f, 0.0f, 0.0f};
    const float gn[3] = {-0.1f, 0.0f, 0.0f};
    const float hit[3] = {0.0f, 0.0f, 30.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    float q[4] = {};
    for (int i = 0; i < 10000; i++)
    {
      f.Update(g0, a, dt);
    }
    for (int i = 0; i < 2400; i++)  // 1.2 s, not at rest
    {
      f.Update(i == 5 ? hit : (((i / 40) % 2 == 0) ? g1 : gn), a, dt);
    }
    Check(f.Clipped() && !f.Recovering(), "flag set, recovery over, before the error");
    for (int i = 0; i < 1396; i++)  // 4 deg
    {
      f.Update(g1, a, dt);
    }
    for (int i = 0; i < 1800; i++)  // 0.9 s, the normal limit corrects at most 0.45 deg
    {
      f.Update(g0, a, dt);
    }
    f.Quaternion(q);
    Check(std::fabs(RollDeg(q)) > 3.0f, "not corrected before the rest entry");
    for (int i = 0; i < 400; i++)  // 0.2 s
    {
      f.Update(g0, a, dt);
    }
    f.Quaternion(q);
    Check(f.Rest() && !f.Clipped(), "rest entry after a trigger");
    Check(std::fabs(RollDeg(q)) < 0.1f, "error below 5 deg corrected after a trigger");
  }
  {
    // a second trigger during recovery restarts the low-pass from the current
    // acceleration
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float g1[3] = {0.1f, 0.0f, 0.0f};
    const float hit[3] = {0.0f, 0.0f, 30.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, std::sin(0.5235988f), std::cos(0.5235988f)};  // 30 deg
    TiltFilter f(FullScaleCfg(3.0f));
    TiltFilter h(FullScaleCfg(3.0f));
    float q[4] = {};
    for (TiltFilter* p : {&f, &h})
    {
      for (int i = 0; i < 10000; i++)
      {
        p->Update(g0, a0, dt);
      }
      for (int i = 0; i < 3491; i++)  // 10 deg
      {
        p->Update(g1, a0, dt);
      }
      for (int i = 0; i < 20 - 3491 % 20; i++)
      {
        p->Update(g0, a0, dt);
      }
      for (int i = 0; i < 20; i++)
      {
        p->Update(i == 5 ? hit : g0, a0, dt);
      }
    }
    Check(f.Recovering() && h.Recovering(), "both recovering");
    for (int i = 0; i < 40;
         i++)  // the new direction, with a second trigger in one filter
    {
      f.Update(i == 5 ? hit : g0, a1, dt);
      h.Update(g0, a1, dt);
    }
    for (int i = 0; i < 200; i++)  // 0.1 s
    {
      f.Update(g0, a1, dt);
      h.Update(g0, a1, dt);
    }
    f.Quaternion(q);
    const float with_second = RollDeg(q);
    h.Quaternion(q);
    Check(with_second > RollDeg(q) + 0.1f, "second trigger restarts the low-pass");
  }
  {
    // near 180 deg with the rate limit active: moves at the limit, no NaN
    TiltFilter f(FullScaleCfg(3.0f));
    const float gp[3] = {0.1f, 0.0f, 0.0f};
    const float gn[3] = {-0.1f, 0.0f, 0.0f};
    const float up[3] = {0.0f, 0.0f, 1.0f};
    const float down[3] = {0.0f, 0.0f, -1.0f};
    float q[4] = {};
    bool finite = true;
    for (int i = 0; i < 50000; i++)  // 25 s
    {
      f.Update(((i / 40) % 2 == 0) ? gp : gn, i < 10000 ? up : down, dt);
      f.Quaternion(q);
      finite = finite && std::isfinite(q[0]) && std::isfinite(q[1]) &&
               std::isfinite(q[2]) && std::isfinite(q[3]);
    }
    Check(finite, "no NaN near a 180 deg correction");
    Check(TiltDeg(q) > 8.0f && TiltDeg(q) < 11.0f,
          "180 deg error is corrected at the limit");
  }
  {
    // the rate part of the rest test
    const float slow[3] = {0.0f, 0.0f, 0.04f};
    const float fast[3] = {0.0f, 0.0f, 0.06f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    TiltFilter f0(FullScaleCfg(3.0f));
    TiltFilter f1(FullScaleCfg(3.0f));
    for (int i = 0; i < 10000; i++)
    {
      f0.Update(slow, a, dt);
      f1.Update(fast, a, dt);
    }
    Check(f0.Rest(), "0.04 rad/s is rest");
    Check(!f1.Rest(), "0.06 rad/s is not rest");
  }
  {
    // recovery ends once the error is small even without rest, and the flag stays
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float hit[3] = {FullScaleCfg(6.0f).clip_rate, 0.0f, 0.0f};
    const float gp[3] = {0.1f, 0.0f, 0.0f};
    const float gn[3] = {-0.1f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    for (int i = 0; i < 10000; i++)
    {
      f.Update(g0, a, dt);
    }
    f.Update(hit, a, dt);
    for (int i = 0; i < 20000; i++)  // 10 s of alternating rate
    {
      f.Update(((i / 40) % 2 == 0) ? gp : gn, a, dt);
    }
    Check(!f.Recovering(), "recovery ends when the error is small");
    Check(f.Clipped(), "flag stays without a rest entry");
  }
  {
    // a trigger during init: flag only, no recovery
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float hit[3] = {FullScaleCfg(6.0f).clip_rate, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    for (int i = 0; i < 2000; i++)  // 1 s
    {
      f.Update(i == 100 ? hit : g0, a, dt);
      if (i == 100 + 19)
      {
        Check(f.Clipped() && !f.Recovering(), "a trigger during init sets the flag only");
      }
    }
    for (int i = 0; i < 3900; i++)  // 2.95 s in all, rest began during init
    {
      f.Update(g0, a, dt);
    }
    Check(f.Rest() && f.Clipped(), "no entry before the end of init");
    for (int i = 0; i < 200; i++)
    {
      f.Update(g0, a, dt);
    }
    Check(f.Rest() && !f.Clipped(), "a rest begun during init enters at the end of init");
  }
  {
    // moving across the end of init: flag only, the next rest entry clears it
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float hit[3] = {FullScaleCfg(6.0f).clip_rate, 0.0f, 0.0f};
    const float gp[3] = {0.1f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    for (int i = 0; i < 6400; i++)  // 3.2 s, moving across the end of init
    {
      f.Update(i == 100 ? hit : gp, a, dt);
    }
    Check(f.Clipped() && !f.Recovering(), "moving across the end of init: flag only");
    for (int i = 0; i < 2400; i++)  // 1.2 s
    {
      f.Update(g0, a, dt);
    }
    Check(f.Rest() && !f.Clipped(), "first rest entry after init clears the flag");
  }
  {
    // boot, acceleration in the first second, then still: no step at the end of init, the
    // error is corrected at the rate limit
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, 0.3f, 1.0f};
    float q[4] = {};
    for (int i = 0; i < 2400; i++)  // 1.2 s, 16.7 deg and 1.04 g, not at rest
    {
      f.Update(g0, a1, dt);
    }
    for (int i = 0; i < 3500; i++)  // to 2.95 s
    {
      f.Update(g0, a0, dt);
    }
    f.Quaternion(q);
    Check(f.Rest() && std::fabs(RollDeg(q)) > 5.0f, "init mean holds the acceleration");
    for (int i = 0; i < 200; i++)  // past the end of init
    {
      f.Update(g0, a0, dt);
    }
    f.Quaternion(q);
    Check(std::fabs(RollDeg(q)) > 5.0f, "boot error does not step at the end of init");
    for (int i = 0; i < 60000; i++)  // 30 s
    {
      f.Update(g0, a0, dt);
    }
    f.Quaternion(q);
    Check(std::fabs(RollDeg(q)) < 0.1f, "boot error corrected at the rate limit");
  }
  {
    // the same below 5 deg: no action at the end of init, only the rate limit
    TiltFilter f(FullScaleCfg(3.0f));
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a0[3] = {0.0f, 0.0f, 1.0f};
    const float a1[3] = {0.0f, 0.3f, 1.0f};
    float q[4] = {};
    for (int i = 0; i < 1000; i++)  // 0.5 s
    {
      f.Update(g0, a1, dt);
    }
    for (int i = 0; i < 5100; i++)  // to 3.05 s, past the end of init
    {
      f.Update(g0, a0, dt);
    }
    f.Quaternion(q);
    float last = RollDeg(q);
    const float start = last;
    float max_step = 0.0f;
    for (int i = 0; i < 2000; i++)  // 1 s
    {
      f.Update(g0, a0, dt);
      f.Quaternion(q);
      max_step = std::fmax(max_step, std::fabs(RollDeg(q) - last));
      last = RollDeg(q);
    }
    Check(start > 2.0f && start < 5.0f, "boot error below 5 deg before the end of init");
    Check(max_step < 1.1f * MAX_DEG_PER_BLOCK, "boot error below 5 deg does not step");
    Check(std::fabs(last) > 1.5f, "boot error below 5 deg stays limited");
  }
  {
    // the fast limit needs FAST_RATE on any axis of either sign, and scales with the
    // error
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float below[3] = {0.0f, 34.4f, 0.0f};
    const float at_x[3] = {34.5f, 0.0f, 0.0f};
    const float at_y[3] = {0.0f, -34.5f, 0.0f};
    const float at_z[3] = {0.0f, 0.0f, 34.5f};
    TiltFilter slow(FullScaleCfg(6.0f));
    MakeError(slow, 35.0f, dt);
    const float e0 = ErrorDeg(slow);
    for (int i = 0; i < 20; i++)
    {
      slow.Update(i == 5 ? below : g0, a, dt);
    }
    Check(slow.Recovering(), "34.4 rad/s is a trigger");
    for (int i = 0; i < 1800; i++)  // 0.9 s, before the rest entry
    {
      slow.Update(g0, a, dt);
    }
    const float drop = e0 - ErrorDeg(slow);
    Check(drop > 1.2f && drop < 2.3f, "below FAST_RATE the recovery stays at 2 deg/s");
    for (const float* hit : {at_x, at_y, at_z})
    {
      TiltFilter f(FullScaleCfg(6.0f));
      MakeError(f, 35.0f, dt);
      const float e1 = ErrorDeg(f);
      float last = e1;
      float max_step = 0.0f;
      float at_quarter = 0.0f;
      for (int i = 0; i < 500; i++)  // 0.25 s
      {
        f.Update(i == 5 ? hit : g0, a, dt);
        const float e = ErrorDeg(f);
        max_step = std::fmax(max_step, last - e);
        last = e;
      }
      at_quarter = last;
      Check(max_step < 0.05f * e1, "one block corrects at most about 4 % of the error");
      Check(at_quarter > 0.3f * e1 && at_quarter < 0.45f * e1, "error / 0.25 s");
      for (int i = 0; i < 1300; i++)  // 0.65 s more, before the rest entry
      {
        f.Update(g0, a, dt);
      }
      Check(ErrorDeg(f) < 2.0f, "35 deg closes within about 1 s without rest");
      Check(f.Clipped() && !f.Rest(), "still before the rest entry");
    }
  }
  {
    // the fast limit lasts until the recovery ends: a later trigger below FAST_RATE keeps
    // it
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float at[3] = {0.0f, 0.0f, 34.5f};
    const float below[3] = {0.0f, 0.0f, 31.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    MakeError(f, 35.0f, dt);
    const float e0 = ErrorDeg(f);
    for (int i = 0; i < 1000; i++)  // 0.5 s
    {
      f.Update(i == 5 ? at : (i == 105 ? below : g0), a, dt);
    }
    Check(ErrorDeg(f) < 0.25f * e0,
          "a later trigger below FAST_RATE keeps the fast limit");
  }
  {
    // a trigger below FAST_RATE first, FAST_RATE later in the same recovery: fast from
    // then on
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float at[3] = {0.0f, 0.0f, 34.5f};
    const float below[3] = {0.0f, 0.0f, 31.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    MakeError(f, 35.0f, dt);
    for (int i = 0; i < 400; i++)  // 0.2 s
    {
      f.Update(i == 5 ? below : g0, a, dt);
    }
    const float e0 = ErrorDeg(f);
    for (int i = 0; i < 500; i++)  // 0.25 s
    {
      f.Update(i == 5 ? at : g0, a, dt);
    }
    Check(ErrorDeg(f) < 0.45f * e0,
          "FAST_RATE later in a recovery enables the fast limit");
  }
  {
    // trust uses the block mean: a spike in every block does not stop the fast recovery
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float at[3] = {0.0f, 0.0f, 34.5f};
    const float spike[3] = {0.0f, 0.0f, 20.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    MakeError(f, 35.0f, dt);
    const float e0 = ErrorDeg(f);
    for (int i = 0; i < 500; i++)  // 0.25 s, block mean 1 rad/s
    {
      f.Update(i == 5 ? at : (i % 20 == 5 ? spike : g0), a, dt);
    }
    Check(ErrorDeg(f) < 0.5f * e0, "a spike does not make a block untrusted");
  }
  {
    // no valid gyroscope sample in a block during recovery: not trusted, no NaN
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float at[3] = {0.0f, 0.0f, 34.5f};
    const float bad[3] = {std::nanf(""), 0.0f, 0.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    MakeError(f, 35.0f, dt);
    for (int i = 0; i < 40; i++)
    {
      f.Update(i == 5 ? at : g0, a, dt);
    }
    const float e0 = TiltDeg2(f);
    for (int i = 0; i < 400; i++)  // 0.2 s of invalid gyroscope samples
    {
      f.Update(bad, a, dt);
    }
    const float e1 = TiltDeg2(f);
    Check(std::isfinite(e1) && e0 - e1 > 0.2f && e0 - e1 < 0.6f,
          "no valid gyroscope sample: 2 deg/s, no NaN");
    for (int i = 0; i < 2000; i++)  // 1 s
    {
      f.Update(g0, a, dt);
    }
    Check(TiltDeg2(f) < 0.1f * e0, "recovery goes on after invalid gyroscope samples");
  }
  {
    // an accelerometer dropout during recovery does not count towards its end
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float z[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float hit[3] = {0.0f, 0.0f, 30.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    for (int i = 0; i < 14000; i++)
    {
      f.Update(g0, a, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      f.Update(i == 5 ? hit : g0, a, dt);
    }
    for (int i = 0; i < 4000; i++)  // 2 s of dropout
    {
      f.Update(g0, z, dt);
    }
    Check(f.Recovering(), "dropout time does not end the recovery");
    for (int i = 0; i < 2200; i++)  // 1.1 s
    {
      f.Update(g0, a, dt);
    }
    Check(!f.Recovering(), "recovery ends after 1 s of real blocks");
  }
  {
    // low sample rates, the block time is close to or above the fast correction time;
    // near 180 deg, where rounding can make the half-angle sine exceed 1
    for (const float low_dt : {0.005f, 0.0095f, 0.01f, 0.012f, 0.02f})
    {
      const int n3 = static_cast<int>(3.5f / low_dt);
      const float g0[3] = {0.0f, 0.0f, 0.0f};
      const float up[3] = {0.0f, 0.0f, 1.0f};
      const float at[3] = {0.0f, 0.0f, 34.5f};
      bool finite = true;
      for (const float e : {0.0f, 1e-4f, 3e-4f, 5e-4f, 1e-3f, 2e-3f, 5e-3f})
      {
        const float down[3] = {e, e * 0.5f, -1.0f};
        TiltFilter f(FullScaleCfg(3.0f));
        for (int i = 0; i < n3; i++)
        {
          f.Update(g0, up, low_dt);
        }
        for (int i = 0; i < 400; i++)
        {
          float q[4];
          f.Update(i == 5 ? at : g0, down, low_dt);
          f.Quaternion(q);
          finite = finite && std::isfinite(q[0]) && std::isfinite(q[1]) &&
                   std::isfinite(q[2]) && std::isfinite(q[3]);
        }
      }
      Check(finite, "no NaN at low sample rates near 180 deg");
    }
    // and the fast limit still closes a 20 deg error at 200 Hz
    const float low = 0.005f;
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float g1[3] = {0.5f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float at[3] = {0.0f, 0.0f, 34.5f};
    TiltFilter f(FullScaleCfg(3.0f));
    for (int i = 0; i < 800; i++)
    {
      f.Update(g0, a, low);
    }
    for (int i = 0; i < 140; i++)  // 20 deg
    {
      f.Update(g1, a, low);
    }
    const float e0 = ErrorDeg(f);
    for (int i = 0; i < 160; i++)  // 0.8 s
    {
      f.Update(i == 5 ? at : g0, a, low);
    }
    Check(e0 > 15.0f && ErrorDeg(f) < 2.0f, "fast limit at 200 Hz");
  }
  {
    // the fast limit belongs to one recovery: the next one starts at 2 deg/s
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float gp[3] = {0.0f, 0.0f, 0.1f};
    const float gn[3] = {0.0f, 0.0f, -0.1f};
    const float g1[3] = {0.5f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float at[3] = {0.0f, 0.0f, 34.5f};
    const float below[3] = {0.0f, 0.0f, 31.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    for (int i = 0; i < 14000; i++)
    {
      f.Update(g0, a, dt);
    }
    for (int i = 0; i < 2400; i++)  // 1.2 s, not at rest, recovery over
    {
      f.Update(i == 5 ? at : (((i / 40) % 2 == 0) ? gp : gn), a, dt);
    }
    Check(!f.Recovering(), "first recovery over");
    for (int i = 0; i < 1400; i++)  // 20 deg
    {
      f.Update(g1, a, dt);
    }
    const float e0 = ErrorDeg(f);
    for (int i = 0; i < 1000; i++)  // 0.5 s
    {
      f.Update(i == 5 ? below : g0, a, dt);
    }
    const float drop = e0 - ErrorDeg(f);
    Check(drop > 0.5f && drop < 1.3f, "the next recovery starts at 2 deg/s");
  }
  {
    // the same for a rate at FAST_RATE during init
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float g1[3] = {0.5f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float at[3] = {0.0f, 0.0f, 34.5f};
    const float below[3] = {0.0f, 0.0f, 31.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    for (int i = 0; i < 14000; i++)
    {
      f.Update(i == 2005 ? at : g0, a, dt);
    }
    for (int i = 0; i < 1400; i++)  // 20 deg
    {
      f.Update(g1, a, dt);
    }
    const float e0 = ErrorDeg(f);
    for (int i = 0; i < 1000; i++)  // 0.5 s
    {
      f.Update(i == 5 ? below : g0, a, dt);
    }
    const float drop = e0 - ErrorDeg(f);
    Check(drop > 0.5f && drop < 1.3f, "FAST_RATE during init does not count for later");
  }
  {
    // at a small error the fast limit does not drop below 2 deg/s
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float hit[3] = {0.0f, 0.0f, FullScaleCfg(6.0f).fast_rate};
    TiltFilter f(FullScaleCfg(6.0f));
    MakeError(f, 0.3f, dt);
    const float e0 = ErrorDeg(f);
    for (int i = 0; i < 200; i++)  // 0.1 s
    {
      f.Update(i == 5 ? hit : g0, a, dt);
    }
    Check(e0 - ErrorDeg(f) > 0.15f, "the floor of the fast limit is 2 deg/s");
  }
  {
    // above the trust rate: no restart, low-pass held, even with a direction that stays
    // off vertical in the inertial frame; below it: restart from the current acceleration
    const float t = 0.3490659f;  // 20 deg in the inertial frame
    const float dx = std::sin(t), dz = std::cos(t);
    for (const float rate : {34.5f, 6.0f, 5.1f})
    {
      TiltFilter f(FullScaleCfg(6.0f));
      const float g0[3] = {0.0f, 0.0f, 0.0f};
      const float a0[3] = {0.0f, 0.0f, 1.0f};
      const float hit[3] = {0.0f, 0.0f, FullScaleCfg(6.0f).fast_rate};
      for (int i = 0; i < 14000; i++)
      {
        f.Update(g0, a0, dt);
      }
      // the body spins about z while the acceleration is fixed in the inertial frame
      float th = 0.0f;
      float a1[3] = {dx, 0.0f, dz};
      const float spin[3] = {0.0f, 0.0f, rate};
      for (int i = 0; i < 1800; i++)  // 0.9 s
      {
        f.Update(i == 5 ? hit : spin, a1, dt);
        th += rate * dt;
        a1[0] = std::cos(th) * dx;
        a1[1] = -std::sin(th) * dx;
      }
      Check(f.Recovering(), "recovering while spinning");
      Check(TiltDeg2(f) < 0.1f, "low-pass held and no restart above the trust rate");
      // the first trusted block restarts: with the fast limit it closes 4 % per block at
      // once
      const float slow[3] = {0.0f, 0.0f, 4.9f};
      for (int i = 0; i < 100; i++)  // 0.05 s
      {
        f.Update(slow, a1, dt);
        th += 4.9f * dt;
        a1[0] = std::cos(th) * dx;
        a1[1] = -std::sin(th) * dx;
      }
      const float e = TiltDeg2(f);
      Check(e > 2.5f && e < 5.0f, "first trusted block restarts the low-pass");
    }
  }
  {
    // the fast limit does not apply to an untrusted block, 2 deg/s does
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float hit[3] = {FullScaleCfg(6.0f).fast_rate, 0.0f, 0.0f};
    const float spin[3] = {0.0f, 0.0f, 6.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    MakeError(f, 35.0f, dt);
    for (int i = 0; i < 40; i++)  // 2 blocks trusted, restart done, some error closed
    {
      f.Update(i == 5 ? hit : g0, a, dt);
    }
    const float e0 = TiltDeg2(f);
    float last = e0;
    float max_step = 0.0f;
    for (int i = 0; i < 1000; i++)  // 0.5 s
    {
      f.Update(spin, a, dt);
      const float e = TiltDeg2(f);
      max_step = std::fmax(max_step, std::fabs(last - e));
      last = e;
    }
    Check(max_step < 1.2f * RECOVER_DEG_PER_BLOCK,
          "untrusted block is limited to 2 deg/s");
    Check(e0 - last > 0.7f && e0 - last < 1.1f,
          "untrusted blocks still correct at 2 deg/s");
    Check(f.Recovering(), "still recovering");
  }
  {
    // the end needs 1 s in a row: a new trigger or an error above 0.5 deg starts it again
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float gp[3] = {0.1f, 0.0f, 0.0f};
    const float gn[3] = {-0.1f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float hit[3] = {0.0f, 0.0f, FullScaleCfg(6.0f).clip_rate};
    TiltFilter f(FullScaleCfg(6.0f));
    for (int i = 0; i < 14000; i++)
    {
      f.Update(g0, a, dt);
    }
    auto wiggle = [&](TiltFilter& p, int i, const float* extra)
    {
      const float* g = extra != nullptr ? extra : (((i / 40) % 2 == 0) ? gp : gn);
      p.Update(g, a, dt);
    };
    for (int i = 0; i < 1600; i++)  // 0.8 s
    {
      wiggle(f, i, i == 5 ? hit : nullptr);
    }
    for (int i = 1600; i < 3200; i++)  // 0.8 s more, a new trigger at the start
    {
      wiggle(f, i, i == 1605 ? hit : nullptr);
    }
    Check(f.Recovering(), "a new trigger restarts the 1 s");
    for (int i = 3200; i < 3800; i++)  // past 1 s after the last trigger
    {
      wiggle(f, i, nullptr);
    }
    Check(!f.Recovering(), "ends 1 s after the last trigger");

    TiltFilter h(FullScaleCfg(6.0f));
    for (int i = 0; i < 14000; i++)
    {
      h.Update(g0, a, dt);
    }
    for (int i = 0; i < 1200; i++)  // 0.6 s
    {
      wiggle(h, i, i == 5 ? hit : nullptr);
    }
    const float big[3] = {1.0f, 0.0f, 0.0f};
    for (int i = 0; i < 300; i++)  // 8.6 deg in 0.15 s
    {
      h.Update(big, a, dt);
    }
    for (int i = 0; i < 1000; i++)  // 0.5 s, error still above 0.5 deg at 2 deg/s
    {
      h.Update(g0, a, dt);
    }
    Check(h.Recovering(), "an error above 0.5 deg restarts the 1 s");
  }
  {
    // recovery ending while untrusted drops the pending restart and the fast limit
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float gp[3] = {0.0f, 0.0f, 0.1f};
    const float gn[3] = {0.0f, 0.0f, -0.1f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float t = 0.3490659f;
    const float a1[3] = {0.0f, std::sin(t), std::cos(t)};
    const float hit[3] = {0.0f, 0.0f, FullScaleCfg(6.0f).fast_rate};
    const float spin[3] = {0.0f, 0.0f, 6.0f};
    TiltFilter f(FullScaleCfg(6.0f));
    for (int i = 0; i < 14000; i++)
    {
      f.Update(g0, a, dt);
    }
    for (int i = 0; i < 2400; i++)  // 1.2 s
    {
      f.Update(i == 5 ? hit : spin, a, dt);
    }
    Check(!f.Recovering(), "recovery can end while untrusted");
    for (int i = 0; i < 20; i++)  // one trusted block off vertical, then back
    {
      f.Update(gp, a1, dt);
    }
    float q[4] = {};
    for (int i = 0; i < 2000; i++)  // 1 s, not at rest
    {
      f.Update(((i / 40) % 2 == 0) ? gp : gn, a, dt);
    }
    f.Quaternion(q);
    Check(SmallTiltDeg(q) < 0.1f, "no restart after the recovery ended");
    float last = SmallTiltDeg(q);
    float max_step = 0.0f;
    for (int i = 0; i < 4000; i++)  // 2 s, a real change of direction
    {
      f.Update(((i / 40) % 2 == 0) ? gp : gn, a1, dt);
      f.Quaternion(q);
      max_step = std::fmax(max_step, std::fabs(SmallTiltDeg(q) - last));
      last = SmallTiltDeg(q);
    }
    Check(max_step < 1.2f * MAX_DEG_PER_BLOCK, "normal limit after the recovery ended");
  }
  {
    // no limit during init: a 30 deg tilt is taken from the first block
    TiltFilter f(FullScaleCfg(3.0f));
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, std::sin(0.5235988f), std::cos(0.5235988f)};
    float q[4] = {};
    for (int i = 0; i < 20; i++)
    {
      f.Update(g, a, dt);
    }
    f.Quaternion(q);
    Check(std::fabs(RollDeg(q) - 30.0f) < 0.01f, "no limit during init");
  }
  {
    // the rest test on the magnitude: 0.997 g passes, 1.03 g does not
    const float g[3] = {0.0f, 0.0f, 0.0f};
    const float near[3] = {0.0f, 0.0f, 0.997f};
    const float far[3] = {0.0f, 0.0f, 1.03f};
    TiltFilter f0(FullScaleCfg(3.0f));
    TiltFilter f1(FullScaleCfg(3.0f));
    for (int i = 0; i < 10000; i++)
    {
      f0.Update(g, near, dt);
      f1.Update(g, far, dt);
    }
    Check(f0.Rest(), "0.997 g is rest");
    Check(!f1.Rest(), "1.03 g is not rest");
  }
  {
    // 1 kHz 时分块为 20 ms，速率上限和各段时间仍按秒计
    // At 1 kHz a block is 20 ms; rate limits and durations stay in seconds
    const float dt1k = 0.001f;
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float level[3] = {0.0f, 0.0f, 1.0f};
    const float tilted[3] = {0.0f, std::sin(0.3490659f), std::cos(0.3490659f)};
    const float spin[3] = {0.0f, 0.0f, 31.0f};
    float q[4] = {};
    TiltFilter limit(FullScaleCfg(3.0f));
    for (int i = 0; i < 900; i++)
    {
      limit.Update(g0, level, dt1k);
    }
    Check(!limit.Rest(), "1 kHz: no rest before 1 s");
    for (int i = 0; i < 200; i++)
    {
      limit.Update(g0, level, dt1k);
    }
    Check(limit.Rest(), "1 kHz: rest after 1 s");
    for (int i = 0; i < 3900; i++)
    {
      limit.Update(g0, level, dt1k);
    }
    for (int i = 0; i < 20000; i++)
    {
      limit.Update(g0, tilted, dt1k);
    }
    limit.Quaternion(q);
    Check(RollDeg(q) > 9.0f && RollDeg(q) < 10.3f,
          "1 kHz: 20 deg error is half corrected after 20 s");

    TiltFilter recover(FullScaleCfg(3.0f));
    for (int i = 0; i < 4000; i++)
    {
      recover.Update(g0, level, dt1k);
    }
    for (int i = 0; i < 20; i++)
    {
      recover.Update(spin, level, dt1k);
    }
    Check(recover.Recovering(), "1 kHz: recovery starts");
    for (int i = 0; i < 900; i++)
    {
      recover.Update(g0, level, dt1k);
    }
    Check(recover.Recovering(), "1 kHz: recovery still running after 0.9 s");
    for (int i = 0; i < 200; i++)
    {
      recover.Update(g0, level, dt1k);
    }
    Check(!recover.Recovering(), "1 kHz: recovery ends after 1 s");
  }
  {
    // 第一次更新的时间差是开机以来的时间，不能进入周期
    // The first update's difference is the time since boot and must not enter the period
    TiltAHRSDetail::SamplePeriod period;
    Check(!period.Initialized() && period.Dt() == 0.0f,
          "sample period starts uninitialized");
    Check(!period.Update(2.0f) && !period.Initialized(),
          "first update skips boot gap");
    Check(period.Update(0.001f) && period.Initialized(),
          "first valid interval initializes period directly");
    Check(std::fabs(period.Dt() - 0.001f) < 1e-8f,
          "initialized sample period matches first interval (1 kHz)");
    Check(!period.Update(-0.001f) && !period.Update(std::nanf("")) && !period.Update(0.5f),
          "invalid or oversized dt rejected by SamplePeriod");
    for (int i = 0; i < 10000; i++)
    {
      period.Update(0.0005f);
    }
    Check(std::fabs(period.Dt() - 0.0005f) < 1e-6f,
          "sample period converges via IIR to new rate");

    const float deg = 0.0174532925f;
    const float pi = 3.14159265f;
    Check(std::fabs(TiltAHRSDetail::WrapAngleDiff(10.0f * deg) - 10.0f * deg) < 1e-6f,
          "a small positive difference stays");
    Check(std::fabs(TiltAHRSDetail::WrapAngleDiff(-10.0f * deg) + 10.0f * deg) < 1e-6f,
          "a small negative difference stays");
    Check(std::fabs(TiltAHRSDetail::WrapAngleDiff(-358.0f * deg) - 2.0f * deg) < 1e-5f,
          "yaw from +179 to -179 deg is +2 deg");
    Check(std::fabs(TiltAHRSDetail::WrapAngleDiff(358.0f * deg) + 2.0f * deg) < 1e-5f,
          "yaw from -179 to +179 deg is -2 deg");
    Check(TiltAHRSDetail::WrapAngleDiff(pi) == pi, "+180 deg stays");
    Check(TiltAHRSDetail::WrapAngleDiff(-pi) == -pi, "-180 deg stays");
  }
  {
    // 满量程参数化与禁用语义
    // Gyro full-scale parameterization & disable semantics
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a[3] = {0.0f, 0.0f, 1.0f};
    const float spin35[3] = {35.0f, 0.0f, 0.0f};
    const float spin16[3] = {16.0f, 0.0f, 0.0f};

    TiltFilter disabled(TiltFilter::Config::FromGyroFullScaleDps(3.0f, 0.0f));
    for (int i = 0; i < 8000; i++)
    {
      disabled.Update(g0, a, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      disabled.Update(i == 5 ? spin35 : g0, a, dt);
    }
    Check(!disabled.Clipped() && !disabled.Recovering(),
          "full_scale_dps=0 disables saturation recovery");

    TiltFilter fs1000(TiltFilter::Config::FromGyroFullScaleDps(3.0f, 1000.0f));
    TiltFilter fs2000(TiltFilter::Config::FromGyroFullScaleDps(3.0f, 2000.0f));
    for (int i = 0; i < 8000; i++)
    {
      fs1000.Update(g0, a, dt);
      fs2000.Update(g0, a, dt);
    }
    for (int i = 0; i < 20; i++)
    {
      fs1000.Update(i == 5 ? spin16 : g0, a, dt);
      fs2000.Update(i == 5 ? spin16 : g0, a, dt);
    }
    Check(fs1000.Clipped() && fs1000.Recovering(),
          "1000 dps config triggers recovery at 16 rad/s");
    Check(!fs2000.Clipped() && !fs2000.Recovering(),
          "2000 dps config does not trigger recovery at 16 rad/s");

    // raw_gyro triggers saturation even when bias-corrected gyro falls slightly below clip
    auto raw_cfg = TiltFilter::Config::FromGyroFullScaleDps(3.0f, 2000.0f);
    TiltFilter raw_test(raw_cfg);
    for (int i = 0; i < 8000; i++)
    {
      raw_test.Update(g0, a, dt);
    }
    const float corr_sub[3] = {raw_cfg.clip_rate - 0.5f, 0.0f, 0.0f};
    const float raw_over[3] = {raw_cfg.clip_rate + 0.5f, 0.0f, 0.0f};
    for (int i = 0; i < 20; i++)
    {
      raw_test.Update(i == 5 ? corr_sub : g0, a, dt, i == 5 ? raw_over : g0);
    }
    Check(raw_test.Clipped() && raw_test.Recovering(),
          "raw_gyro triggers saturation even if bias-corrected gyro is below limit");
  }
  {
    // 默认 0.05 g 静止门限与构造/输入边界保护
    // Default 0.05 g rest limit and invalid param/dt/accl guards
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float a96[3] = {0.0f, 0.0f, 0.96f};
    const float a106[3] = {0.0f, 0.0f, 1.06f};
    TiltFilter rest_ok;
    TiltFilter rest_no;
    for (int i = 0; i < 4000; i++)
    {
      rest_ok.Update(g0, a96, dt);
      rest_no.Update(g0, a106, dt);
    }
    Check(rest_ok.Rest(), "default 0.05 g threshold accepts 0.96 g as rest");
    Check(!rest_no.Rest(), "default 0.05 g threshold rejects 1.06 g");

    TiltFilter::Config bad_cfg;
    bad_cfg.tau = -2.0f;
    bad_cfg.accl_block = 0u;
    bad_cfg.rest_accl_limit = std::nanf("");
    TiltFilter sanitized(bad_cfg);
    Check(sanitized.Tau() == 3.0f && sanitized.GetConfig().accl_block == 1u &&
              std::isfinite(sanitized.GetConfig().rest_accl_limit),
          "SanitizeConfig repairs invalid tau/block/rest limits");

    const float level[3] = {0.0f, 0.0f, 1.0f};
    const float tiny[3] = {0.0f, 0.0f, 0.05f};
    sanitized.Update(g0, level, -0.001f);
    sanitized.Update(g0, level, 0.0f);
    sanitized.Update(g0, level, std::nanf(""));
    sanitized.Update(g0, level, 0.5f);  // > max_dt
    Check(!sanitized.Ready(), "invalid dt frames do not advance filter");

    sanitized.Update(g0, tiny, dt);
    Check(!sanitized.Ready(), "near-zero accel (< min_accl_norm) is rejected");

    for (int i = 0; i < 10; i++)
    {
      sanitized.Update(g0, level, dt);
    }
    Check(sanitized.Ready(), "valid sample advances accl_block=1 filter");
    sanitized.Reset();
    Check(!sanitized.Ready() && !sanitized.Rest() && !sanitized.Clipped(),
          "Reset clears Ready/Rest/Clipped");
  }
  {
    // ZaruEstimator: Welford 方差在固定偏置与慢温漂下收敛，且拒绝慢转与过期加速度
    // ZaruEstimator: Welford variance under DC bias & drift, slow rotation & stale accel
    const float dt1k = 0.001f;
    const float level[3] = {0.0f, 0.0f, 1.0f};
    const float dc_gyro[3] = {0.004f, -0.002f, 0.0015f};
    TiltAHRSDetail::ZaruEstimator zaru(true);
    for (int i = 0; i < 6000; i++)
    {
      zaru.Update(dc_gyro, level, dt1k, true);
    }
    float bias[3] = {};
    zaru.Bias(bias);
    Check(zaru.Static(), "ZARU detects rest under 4 mrad/s residual bias (Welford)");
    Check(bias[0] > 0.0005f && bias[0] <= dc_gyro[0] + 1e-5f,
          "ZARU learns residual DC bias without Welford variance cancellation");

    // Track slow drift smoothly within STATIC_GYRO_MEAN up to BIAS_LIMIT clamp
    for (int step = 0; step < 30; step++)
    {
      const float drift[3] = {0.002f * static_cast<float>(step + 2), 0.0f, 0.0f};
      for (int i = 0; i < 40000; i++)
      {
        zaru.Update(drift, level, dt1k, true);
      }
    }
    zaru.Bias(bias);
    Check(std::fabs(bias[0] - TiltAHRSDetail::ZaruEstimator::BIAS_LIMIT) < 1e-6f,
          "ZARU tracks slow drift and clamps at BIAS_LIMIT");

    zaru.SetEnabled(false);
    float frozen_bias[3] = {};
    zaru.Bias(frozen_bias);
    const float other[3] = {-0.03f, 0.0f, 0.0f};
    for (int i = 0; i < 4000; i++)
    {
      zaru.Update(other, level, dt1k, true);
    }
    zaru.Bias(bias);
    Check(!zaru.Static() && bias[0] == frozen_bias[0],
          "SetEnabled(false) freezes learned bias and clears static");

    // Stale accelerometer must block static detection
    TiltAHRSDetail::ZaruEstimator stale_zaru(true);
    const float zero_g[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 3000; i++)
    {
      stale_zaru.Update(zero_g, level, dt1k, false);
    }
    Check(!stale_zaru.Static(), "stale accelerometer prevents ZARU static");

    // Slow constant rotation above STATIC_GYRO_MEAN must not be learned as bias
    TiltAHRSDetail::ZaruEstimator rot_zaru(true);
    const float slow_rot[3] = {0.0f, 0.0f, 0.008f};
    for (int i = 0; i < 5000; i++)
    {
      rot_zaru.Update(slow_rot, level, dt1k, true);
    }
    rot_zaru.Bias(bias);
    Check(!rot_zaru.Static() && std::fabs(bias[2]) < 1e-6f,
          "slow constant rotation (> STATIC_GYRO_MEAN) not learned as bias");

    // Near-zero gravity (0.01 g) must not trigger static bias learning
    TiltAHRSDetail::ZaruEstimator lowg_zaru(true);
    const float lowg[3] = {0.0f, 0.0f, 0.01f};
    for (int i = 0; i < 5000; i++)
    {
      lowg_zaru.Update(dc_gyro, lowg, dt1k, true);
    }
    Check(!lowg_zaru.Static(), "0.01 g near-free-fall does not pass ZARU static");

    // Intra-block +/- oscillation that cancels in the block mean must be rejected
    TiltAHRSDetail::ZaruEstimator osc_zaru(true);
    for (int i = 0; i < 5000; i++)
    {
      const float g_osc[3] = {(i % 2 == 0) ? 0.104f : -0.096f, 0.0f, 0.0f};
      osc_zaru.Update(g_osc, level, dt1k, true);
    }
    Check(!osc_zaru.Static(), "intra-block gyro oscillation does not pass ZARU static");
  }
  {
    // Court R2 回归用例：45 度旋转饱和模长、fast_rate=0 禁用、同块饱和禁止静止跳变、
    // tau < block_time 首次无损对齐、超大 5e18f g 不污染静止低通
    // Court R2 regressions: rotated full-scale norm, fast_rate=0, same-block clip snap
    // guard, tau < block_time first align, and huge 5e18f accel rejection
    const float g0[3] = {0.0f, 0.0f, 0.0f};
    const float level[3] = {0.0f, 0.0f, 1.0f};

    // Rotated 45 deg saturation check: {24, 24, 0} has norm ~33.94 > 30.02 rad/s
    auto cfg_rot = TiltFilter::Config::FromGyroFullScaleDps(3.0f, 2000.0f, 0.05f);
    TiltFilter rot_sat(cfg_rot);
    for (int i = 0; i < 8000; i++)
    {
      rot_sat.Update(g0, level, dt);
    }
    const float diag_clip[3] = {24.0f, 24.0f, 0.0f};
    for (int i = 0; i < 20; i++)
    {
      rot_sat.Update(i == 5 ? diag_clip : g0, level, dt);
    }
    Check(rot_sat.Clipped() && rot_sat.Recovering(),
          "rotated 2-axis saturation detected via rotation-invariant norm");

    // fast_rate <= 0 keeps fast escalation disabled (stays 0)
    auto no_fast_cfg = TiltFilter::Config::FromGyroFullScaleDps(3.0f, 2000.0f, 0.05f);
    no_fast_cfg.fast_rate = 0.0f;
    TiltFilter no_fast(no_fast_cfg);
    Check(no_fast.GetConfig().clip_rate > 29.0f && no_fast.GetConfig().fast_rate == 0.0f,
          "fast_rate=0 stays disabled after SanitizeConfig");

    // tau < block_time: first block aligns at once without rate limit
    TiltFilter tiny_tau(0.01f);
    const float tilted30[3] = {0.0f, std::sin(0.5235988f), std::cos(0.5235988f)};
    for (int i = 0; i < 20; i++)
    {
      tiny_tau.Update(g0, tilted30, 0.001f);
    }
    float q_tiny[4] = {};
    tiny_tau.Quaternion(q_tiny);
    Check(tiny_tau.Ready() && std::fabs(RollDeg(q_tiny) - 30.0f) < 0.05f,
          "tau < block_time aligns full 30 deg on first block");

    // Zero-net inertial accel on first block must not mark Ready
    TiltFilter cancel_blk(3.0f);
    const float up[3] = {0.0f, 0.0f, 1.0f};
    const float down[3] = {0.0f, 0.0f, -1.0f};
    for (int i = 0; i < 20; i++)
    {
      cancel_blk.Update(g0, i < 10 ? up : down, 0.001f);
    }
    Check(!cancel_blk.Ready(), "zero-net first block does not mark Ready");

    // Huge 5e18f g samples must not poison accl_lpf_ into Inf/NaN
    TiltFilter huge_a(3.0f);
    const float huge[3] = {5e18f, 0.0f, 0.0f};
    for (int i = 0; i < 40; i++)
    {
      huge_a.Update(g0, huge, 0.001f);
    }
    for (int i = 0; i < 4000; i++)
    {
      huge_a.Update(g0, level, 0.001f);
    }
    Check(huge_a.Rest(), "5e18 g samples rejected without poisoning Rest()");

    // Custom extreme min/max_accl_norm must clamp safely <= 100/1000 g
    TiltFilter::Config extreme_cfg;
    extreme_cfg.min_accl_norm = 1e18f;
    extreme_cfg.max_accl_norm = 1e19f;
    TiltFilter extreme_a(extreme_cfg);
    Check(extreme_a.GetConfig().min_accl_norm <= 100.0f &&
              extreme_a.GetConfig().max_accl_norm <= 1000.0f,
          "extreme min/max accl_norm clamped safely");

    TiltFilter::Config extreme_max_cfg;
    extreme_max_cfg.max_accl_norm = 1e19f;
    TiltFilter extreme_max_a(extreme_max_cfg);
    for (int i = 0; i < 40; i++)
    {
      extreme_max_a.Update(g0, huge, 0.001f);
    }
    for (int i = 0; i < 4000; i++)
    {
      extreme_max_a.Update(g0, level, 0.001f);
    }
    Check(extreme_max_a.Rest(),
          "5e18 g still rejected even when caller sets max_accl_norm=1e19");

    // Extreme max_dt must clamp <= 10 s and ClearRest preserves Ready while clearing Rest
    TiltFilter::Config huge_dt_cfg;
    huge_dt_cfg.max_dt = 1e38f;
    TiltFilter huge_dt(huge_dt_cfg);
    Check(huge_dt.GetConfig().max_dt <= 10.0f, "extreme max_dt clamped <= 10 s");
    for (int i = 0; i < 25; i++)
    {
      huge_dt.Update(g0, level, 1e37f);
    }
    Check(!huge_dt.Ready(), "1e37 s dt skipped without overflowing block_time");
    for (int i = 0; i < 4000; i++)
    {
      huge_dt.Update(g0, level, 0.001f);
    }
    Check(huge_dt.Ready() && huge_dt.Rest(),
          "valid samples recover normally after extreme dt skip");
    huge_dt.ClearRest();
    Check(huge_dt.Ready() && !huge_dt.Rest(),
          "ClearRest clears Rest() while keeping attitude Ready()");

    // Alternating 0.75 g / 1.25 g accel vibration must not pass ZaruEstimator static
    TiltAHRSDetail::ZaruEstimator alt_accl_zaru(true);
    const float dc_small[3] = {0.004f, 0.0f, 0.0f};
    for (int i = 0; i < 6000; i++)
    {
      const float a_alt[3] = {0.0f, 0.0f, (i % 2 == 0) ? 0.75f : 1.25f};
      alt_accl_zaru.Update(dc_small, a_alt, 0.001f, true);
    }
    Check(!alt_accl_zaru.Static(),
          "0.75/1.25 g alternating accel vibration rejected by ZARU");

    // ResetStatic clears static_ and static_windows_ so 2 full windows are required again
    TiltAHRSDetail::ZaruEstimator rst_zaru(true);
    for (int i = 0; i < 6000; i++)
    {
      rst_zaru.Update(dc_small, level, 0.001f, true);
    }
    Check(rst_zaru.Static(), "ZARU becomes static before ResetStatic");
    rst_zaru.ResetStatic();
    Check(!rst_zaru.Static(), "ResetStatic clears static qualification");
    for (int i = 0; i < 1100; i++)  // 1 window only -> still not static
    {
      rst_zaru.Update(dc_small, level, 0.001f, true);
    }
    Check(!rst_zaru.Static(), "1 window after ResetStatic is insufficient");
    for (int i = 0; i < 1200; i++)  // 2nd window -> static again
    {
      rst_zaru.Update(dc_small, level, 0.001f, true);
    }
    Check(rst_zaru.Static(), "2 windows after ResetStatic restores static qualification");

    // Same-block +/- clip must NOT consume the one-shot rest snap
    auto clip_snap_cfg = TiltFilter::Config::FromGyroFullScaleDps(1.0f, 2000.0f, 0.05f);
    TiltFilter clip_snap(clip_snap_cfg);
    const float tilted10[3] = {0.0f, std::sin(0.1745329f), std::cos(0.1745329f)};
    for (int i = 0; i < 4000; i++)
    {
      clip_snap.Update(g0, level, dt);
    }
    // Cause clipped_ then leave rest for one block
    const float spin_x[3] = {clip_snap_cfg.clip_rate + 1.0f, 0.0f, 0.0f};
    clip_snap.Update(spin_x, level, dt);
    for (int i = 0; i < 2000; i++)
    {
      clip_snap.Update(g0, level, dt);
    }
    clip_snap.Reset();
    for (int i = 0; i < 3000; i++)
    {
      clip_snap.Update(g0, tilted10, 0.001f);
    }
    // Wait until clipped_ is armed, rest_time is 0.99 s, then hit +/- clip in same block
    // where rest_time crosses 1.0 s with zero-mean gyro rate.
    TiltFilter same_blk(TiltFilter::Config::FromGyroFullScaleDps(1.0f, 2000.0f, 0.05f));
    for (int i = 0; i < 1500; i++)
    {
      same_blk.Update(g0, level, 0.001f);
    }
    // Induce ~9.7 deg tilt error aligned to block boundary, then arm clipped_ cleanly
    const float g_tilt[3] = {0.5f, 0.0f, 0.0f};
    for (int i = 0; i < 340; i++)
    {
      same_blk.Update(g_tilt, level, 0.001f);
    }
    const float clip_pos[3] = {32.0f, 0.0f, 0.0f};
    const float clip_neg[3] = {-32.0f, 0.0f, 0.0f};
    for (int i = 0; i < 20; i++)
    {
      same_blk.Update(i == 0 ? clip_pos : g0, level, 0.001f);
    }
    // Feed 50 clean blocks (1000 samples -> 0.99999964f < 1.0 s) so Rest() is still false
    for (int i = 0; i < 1000; i++)
    {
      same_blk.Update(g0, level, 0.001f);
    }
    Check(!same_blk.Rest(), "50 clean 20ms float blocks remain just under 1.0 s");
    // Block 51 crosses rest_time >= 1.0 s WITH cancelling +/- clip (mean rate == 0)
    for (int i = 0; i < 20; i++)
    {
      same_blk.Update(i == 2 ? clip_pos : (i == 3 ? clip_neg : g0), level, 0.001f);
    }
    float q_sb[4] = {};
    same_blk.Quaternion(q_sb);
    // Rest() flips true on block 51, yet clip occurred in this block so snap must NOT fire
    Check(same_blk.Rest() && same_blk.Clipped() && std::fabs(RollDeg(q_sb)) > 5.0f,
          "same-block cancelling clip crosses rest_time without consuming snap");
    // Next clean quiet block must consume the one-shot snap and correct error at once
    for (int i = 0; i < 20; i++)
    {
      same_blk.Update(g0, level, 0.001f);
    }
    same_blk.Quaternion(q_sb);
    Check(!same_blk.Clipped() && std::fabs(RollDeg(q_sb)) < 0.2f,
          "next clean rest block executes postponed one-shot snap");

    // P1-1 regression: saturation during !accl_fresh / ClearRest() outage must stay
    // latched across subsequent ClearRest() calls until the next valid accel block.
    TiltFilter sat_outage(TiltFilter::Config::FromGyroFullScaleDps(1.0f, 2000.0f, 0.05f));
    for (int i = 0; i < 1100; i++)
    {
      sat_outage.Update(g0, level, 0.001f);
    }
    Check(sat_outage.InitComplete(), "sat_outage finished init before accel dropout");
    const float sat_34_9[3] = {34.9f, 0.0f, 0.0f};
    const float low_rate[3] = {0.1f, 0.0f, 0.0f};
    const float zero_a[3] = {0.0f, 0.0f, 0.0f};
    sat_outage.ClearRest();
    for (int i = 0; i < 10; i++)  // 10 ms * 34.9 rad/s = ~20 deg roll + triggers fast_hit_
    {
      sat_outage.Update(sat_34_9, zero_a, 0.001f);
    }
    for (int i = 0; i < 20; i++)
    {
      sat_outage.ClearRest();
      sat_outage.Update(low_rate, zero_a, 0.001f);
    }
    for (int i = 0; i < 20; i++)
    {
      sat_outage.Update(g0, level, 0.001f);
    }
    Check(sat_outage.Clipped() && sat_outage.Recovering(),
          "saturation during accel outage survives ClearRest and triggers recovery");
    // Feed 700 ms (< 1.0 s rest_time): fast_hit_ must bring 20 deg error < 2 deg while
    // slow recover_rate (2 deg/s) alone would leave > 15 deg.
    for (int i = 0; i < 700; i++)
    {
      sat_outage.Update(g0, level, 0.001f);
    }
    float q_so[4] = {};
    sat_outage.Quaternion(q_so);
    Check(!sat_outage.Rest() && std::fabs(RollDeg(q_so)) < 2.0f,
          "fast_hit_ survives ClearRest outage and rapidly recovers 20 deg error");
  }
  std::printf(failures == 0 ? "PASS\n" : "%d FAILED\n", failures);
  return failures == 0 ? 0 : 1;
}
