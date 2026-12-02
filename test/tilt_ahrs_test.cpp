// Host integration test for TiltAHRS (TiltAHRS.hpp) against LibXR Linux backend.

#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>
#include <new>
#include <thread>
#include <vector>

#include "TiltAHRS.hpp"
#include "libxr.hpp"

static int g_failures = 0;

static void Check(bool ok, const char* msg)
{
  if (!ok)
  {
    std::printf("FAIL: %s\n", msg);
    g_failures++;
  }
}

static bool WaitForSamples(const TiltAHRS& ahrs, uint32_t target_count, int timeout_ms)
{
  for (int elapsed = 0; elapsed < timeout_ms; elapsed += 2)
  {
    if (ahrs.GetSnapshot().sample_count >= target_count)
    {
      return true;
    }
    LibXR::Thread::Sleep(2);
  }
  return ahrs.GetSnapshot().sample_count >= target_count;
}

static bool WaitForSampleStep(LibXR::Topic& topic, Eigen::Matrix<float, 3, 1> msg,
                              LibXR::MicrosecondTimestamp ts, TiltAHRS& ahrs,
                              uint32_t expected_min_count)
{
  topic.Publish(msg, ts);
  return WaitForSamples(ahrs, expected_min_count, 50);
}

static LibXR::Quaternion<float> EulerZYXToQuat(float roll, float pitch, float yaw)
{
  const float cr = std::cos(0.5f * roll);
  const float sr = std::sin(0.5f * roll);
  const float cp = std::cos(0.5f * pitch);
  const float sp = std::sin(0.5f * pitch);
  const float cy = std::cos(0.5f * yaw);
  const float sy = std::sin(0.5f * yaw);
  LibXR::Quaternion<float> q;
  q.w() = cr * cp * cy + sr * sp * sy;
  q.x() = sr * cp * cy - cr * sp * sy;
  q.y() = cr * sp * cy + sr * cp * sy;
  q.z() = cr * cp * sy - sr * sp * cy;
  return q;
}

static float QuatAbsDot(const LibXR::Quaternion<float>& a,
                        const LibXR::Quaternion<float>& b)
{
  return std::fabs(a.w() * b.w() + a.x() * b.x() + a.y() * b.y() + a.z() * b.z());
}

int main()
{
  LibXR::PlatformInit();

  LibXR::RamFS ramfs("ramfs");

  auto gyro_topic = LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>("imu_gyro");
  auto accl_topic = LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>("imu_accl");

  LibXR::Quaternion<float> latest_quat;
  LibXR::MicrosecondTimestamp last_rx_quat_ts = 0u;
  int quat_count = 0;
  int euler_count = 0;
  int corr_count = 0;

  TiltAHRS::Param param{};
  param.tau_acc = 1.0f;
  param.gyro_full_scale_dps = 1000.0f;
  param.enable_zaru = true;
  param.rest_accl_limit = 0.05f;
  param.gyro_topic_name = "imu_gyro";
  param.accl_topic_name = "imu_accl";
  param.quaternion_topic_name = "ahrs_quaternion";
  param.euler_topic_name = "ahrs_euler";
  param.gyro_corr_topic_name = "ahrs_gyro_corr";
  param.task_stack_depth = 8192u;

  uint64_t t_us = 1000000ULL;
  {
    TiltAHRS ahrs(ramfs, param);

    auto quat_sub = LibXR::Topic::ASyncSubscriber<LibXR::Quaternion<float>>(
        "ahrs_quaternion");
    auto euler_sub =
        LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>("ahrs_euler");
    auto corr_sub =
        LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>("ahrs_gyro_corr");
    quat_sub.StartWaiting();
    euler_sub.StartWaiting();
    corr_sub.StartWaiting();

    LibXR::Thread::Sleep(30);

    // 1. Feed 600 samples at 1 kHz with 30 deg roll tilt and 800/1000 Hz accel skip.
    const float roll = 30.0f * static_cast<float>(LibXR::PI / 180.0);
    Eigen::Matrix<float, 3, 1> gyro_msg(0.01f, 0.0f, 0.0f);
    Eigen::Matrix<float, 3, 1> accl_msg(0.0f, std::sin(roll), std::cos(roll));

    const uint64_t t_start_us = t_us;
    for (int i = 0; i < 600; i++)
    {
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      if ((i % 5) != 4)
      {
        accl_topic.Publish(accl_msg, ts);
      }
      gyro_topic.Publish(gyro_msg, ts);
      LibXR::Thread::Sleep(1);
      if (quat_sub.Available())
      {
        latest_quat = quat_sub.GetData();
        last_rx_quat_ts = quat_sub.GetTimestamp();
        quat_sub.StartWaiting();
        quat_count++;
      }
      if (euler_sub.Available())
      {
        (void)euler_sub.GetData();
        euler_sub.StartWaiting();
        euler_count++;
      }
      if (corr_sub.Available())
      {
        (void)corr_sub.GetData();
        corr_sub.StartWaiting();
        corr_count++;
      }
      t_us += 1000ULL;
    }

    LibXR::Thread::Sleep(30);
    while (quat_sub.Available())
    {
      latest_quat = quat_sub.GetData();
      last_rx_quat_ts = quat_sub.GetTimestamp();
      quat_sub.StartWaiting();
      quat_count++;
    }

    const auto snap = ahrs.GetSnapshot();
    Check(snap.ready, "AHRS becomes ready before 3 s hard mute would expire");
    Check(snap.sample_count >= 100u, "worker processes streaming gyro samples");
    Check(quat_count > 100 && euler_count > 100, "quaternion and euler published");
    Check(corr_count >= 5, "optional gyro_corr topic published at decimated rate");
    Check(static_cast<uint64_t>(last_rx_quat_ts) >= t_start_us &&
              static_cast<uint64_t>(last_rx_quat_ts) < t_us,
          "published topic carries valid IMU timestamp");
    Check(snap.accl_fresh, "accl stays fresh across 800/1000 Hz mismatch");
    Check(std::fabs(snap.euler.Roll() * TiltAHRS::RAD2DEG - 30.0f) < 1.0f,
          "estimated roll matches tilted accel without huge drift");
    Check(std::isfinite(latest_quat.w()) && std::isfinite(latest_quat.x()),
          "published quaternion is finite");

    // 2. +/-90 deg pitch with +90 deg yaw must NOT reset and Euler must remain
    // attitude-equivalent to the published quaternion across gimbal lock.
    ahrs.RequestReset();
    LibXR::Thread::Sleep(160);
    Eigen::Matrix<float, 3, 1> gyro_zero = Eigen::Matrix<float, 3, 1>::Zero();
    Eigen::Matrix<float, 3, 1> accl_init(0.0f, 0.0f, 1.0f);
    uint32_t expected_gl = 0u;
    for (int i = 0; i < 25; i++)
    {
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_init, ts);
      if (i == 0)
      {
        gyro_topic.Publish(gyro_zero, ts);
        LibXR::Thread::Sleep(5);
      }
      else
      {
        expected_gl++;
        WaitForSampleStep(gyro_topic, gyro_zero, ts, ahrs, expected_gl);
      }
      t_us += 1000ULL;
    }
    const float rate_90_200ms = 7.8539816f;  // 0.2 s * 7.8539816 = pi/2 rad (+90 deg)
    Eigen::Matrix<float, 3, 1> gyro_yaw90(0.0f, 0.0f, rate_90_200ms);
    for (int i = 0; i < 200; i++)
    {
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_init, ts);
      expected_gl++;
      WaitForSampleStep(gyro_topic, gyro_yaw90, ts, ahrs, expected_gl);
      t_us += 1000ULL;
    }
    Eigen::Matrix<float, 3, 1> gyro_pitch_up(0.0f, rate_90_200ms, 0.0f);
    for (int i = 0; i < 200; i++)
    {
      const float th = static_cast<float>(i + 1) * 0.001f * rate_90_200ms;
      Eigen::Matrix<float, 3, 1> a_th(-std::sin(th), 0.0f, std::cos(th));
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(a_th, ts);
      expected_gl++;
      WaitForSampleStep(gyro_topic, gyro_pitch_up, ts, ahrs, expected_gl);
      t_us += 1000ULL;
    }
    Eigen::Matrix<float, 3, 1> accl_90(-1.0f, 0.0f, 0.0f);
    for (int i = 0; i < 25; i++)
    {
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_90, ts);
      expected_gl++;
      WaitForSampleStep(gyro_topic, gyro_zero, ts, ahrs, expected_gl);
      t_us += 1000ULL;
    }
    const auto snap_90 = ahrs.GetSnapshot();
    const float dot_90 = QuatAbsDot(
        snap_90.quaternion,
        EulerZYXToQuat(snap_90.euler.Roll(), snap_90.euler.Pitch(),
                       snap_90.euler.Yaw()));
    Check(snap_90.ready && snap_90.nan_resets == 0u &&
              std::isfinite(snap_90.euler.Pitch()) &&
              std::fabs(snap_90.euler.Pitch() * TiltAHRS::RAD2DEG - 90.0f) < 1.5f &&
              dot_90 > 0.999f,
          "+90 deg pitch with +90 deg yaw stays finite and Euler/quat equivalent");

    Eigen::Matrix<float, 3, 1> gyro_pitch_dn(0.0f, -rate_90_200ms, 0.0f);
    for (int i = 0; i < 400; i++)
    {
      const float th =
          1.5707963f - static_cast<float>(i + 1) * 0.001f * rate_90_200ms;
      Eigen::Matrix<float, 3, 1> a_th(-std::sin(th), 0.0f, std::cos(th));
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(a_th, ts);
      expected_gl++;
      WaitForSampleStep(gyro_topic, gyro_pitch_dn, ts, ahrs, expected_gl);
      t_us += 1000ULL;
    }
    Eigen::Matrix<float, 3, 1> accl_n90(1.0f, 0.0f, 0.0f);
    for (int i = 0; i < 25; i++)
    {
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_n90, ts);
      expected_gl++;
      WaitForSampleStep(gyro_topic, gyro_zero, ts, ahrs, expected_gl);
      t_us += 1000ULL;
    }
    const auto snap_n90 = ahrs.GetSnapshot();
    const float dot_n90 = QuatAbsDot(
        snap_n90.quaternion,
        EulerZYXToQuat(snap_n90.euler.Roll(), snap_n90.euler.Pitch(),
                       snap_n90.euler.Yaw()));
    Check(snap_n90.ready && snap_n90.nan_resets == 0u &&
              std::isfinite(snap_n90.euler.Pitch()) &&
              std::fabs(snap_n90.euler.Pitch() * TiltAHRS::RAD2DEG + 90.0f) < 1.5f &&
              dot_n90 > 0.999f,
          "-90 deg pitch with +90 deg yaw stays finite and Euler/quat equivalent");

    // 3. Out-of-order gyro frame must be dropped WITHOUT changing sample_count or
    // last_time_, and 2 ms frames must integrate actual elapsed dt.
    ahrs.RequestReset();
    LibXR::Thread::Sleep(160);
    Eigen::Matrix<float, 3, 1> accl_level(0.0f, 0.0f, 1.0f);
    uint32_t expected_cnt = 0u;
    for (int i = 0; i < 40; i++)
    {
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_level, ts);
      gyro_topic.Publish(gyro_zero, ts);
      if (i > 0)
      {
        expected_cnt++;
        WaitForSamples(ahrs, expected_cnt, 50);
      }
      else
      {
        LibXR::Thread::Sleep(2);
      }
      t_us += 1000ULL;
    }
    const uint64_t anchor_us = t_us - 1000ULL;
    const uint32_t before_ooo = ahrs.GetSnapshot().sample_count;
    // Out-of-order frame 1 ms earlier with huge yaw rate must be rejected without changing
    // sample_count or yaw
    Eigen::Matrix<float, 3, 1> gyro_bad(0.0f, 0.0f, 10.0f);
    gyro_topic.Publish(gyro_bad, LibXR::MicrosecondTimestamp(anchor_us - 1000ULL));
    LibXR::Thread::Sleep(10);
    Check(ahrs.GetSnapshot().sample_count == before_ooo &&
              std::fabs(ahrs.GetSnapshot().euler.Yaw()) < 1e-4f,
          "out-of-order gyro frame rejected without integrating or shifting timebase");

    Eigen::Matrix<float, 3, 1> gyro_yaw(0.0f, 0.0f, 1.0f);
    t_us = anchor_us;
    uint32_t step_target = before_ooo;
    for (int i = 0; i < 200; i++)  // 200 * 2 ms = 0.400 s -> +0.4 rad (~22.92 deg)
    {
      t_us += 2000ULL;
      step_target++;
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_level, ts);
      WaitForSampleStep(gyro_topic, gyro_yaw, ts, ahrs, step_target);
    }
    const float yaw_deg = ahrs.GetSnapshot().euler.Yaw() * TiltAHRS::RAD2DEG;
    const float expected_yaw_deg = 0.4f * TiltAHRS::RAD2DEG;
    Check(std::fabs(yaw_deg - expected_yaw_deg) < 0.5f,
          "2 ms dropped frames integrate exact elapsed dt after OOO rejection");

    // 4. 49 ms old accl on arrival expires deterministically after 2 ms step (> 50 ms).
    t_us += 200000ULL;  // long stall resets accl cache
    gyro_topic.Publish(gyro_zero, LibXR::MicrosecondTimestamp(t_us));
    LibXR::Thread::Sleep(5);
    const uint32_t base_cnt = ahrs.GetSnapshot().sample_count;
    t_us += 1000ULL;
    const auto old_49ms = LibXR::MicrosecondTimestamp(t_us - 49000ULL);
    accl_topic.Publish(accl_level, old_49ms);
    Check(WaitForSampleStep(gyro_topic, gyro_zero, LibXR::MicrosecondTimestamp(t_us), ahrs,
                            base_cnt + 1u),
          "49 ms old accl sample processed");
    Check(ahrs.GetSnapshot().accl_fresh, "49 ms old accl initially fresh");
    t_us += 2000ULL;
    Check(WaitForSampleStep(gyro_topic, gyro_zero, LibXR::MicrosecondTimestamp(t_us), ahrs,
                            base_cnt + 2u),
          "2 ms follow-up gyro sample processed");
    Check(!ahrs.GetSnapshot().accl_fresh && !ahrs.GetSnapshot().rest,
          "49 ms + 2 ms accl expires past 50 ms and clears Rest()");

    // 5. Runtime stall detection via OnMonitor() triggers reset on repeated stalls.
    LibXR::Thread::Sleep(1100);
    ahrs.OnMonitor();
    LibXR::Thread::Sleep(160);
    Check(!ahrs.GetSnapshot().ready && !ahrs.GetSnapshot().has_gyro,
          "first OnMonitor timeout resets stalled AHRS state");
    // Feed again, stall again (while stall_warned_ may still clear), verify 2nd reset
    for (int i = 0; i < 30; i++)
    {
      t_us += 1000ULL;
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_level, ts);
      gyro_topic.Publish(gyro_zero, ts);
      LibXR::Thread::Sleep(1);
    }
    Check(ahrs.GetSnapshot().has_gyro, "resumed samples restore has_gyro");
    LibXR::Thread::Sleep(1100);
    ahrs.OnMonitor();
    LibXR::Thread::Sleep(160);
    Check(!ahrs.GetSnapshot().ready && !ahrs.GetSnapshot().has_gyro,
          "repeated OnMonitor timeout triggers reset cleanly");

    // 6. RamFS CLI + active duplicate instance guard (must NOT steal 'ahrs').
    for (int i = 0; i < 30; i++)
    {
      t_us += 1000ULL;
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_level, ts);
      gyro_topic.Publish(gyro_zero, ts);
      LibXR::Thread::Sleep(1);
    }

    TiltAHRS::Param param_dup{};
    param_dup.quaternion_topic_name = "ahrs_quat_dup";
    param_dup.euler_topic_name = "ahrs_euler_dup";
    param_dup.gyro_corr_topic_name = "ahrs_quaternion";  // cross-instance collision -> warn+disable
    param_dup.task_stack_depth = 8192u;
    TiltAHRS ahrs_dup(ramfs, param_dup);
    ahrs_dup.RequestReset();
    LibXR::Thread::Sleep(160);

    // Qualify ZARU static=true before testing rapid zaru off->on window clear.
    ahrs.RequestReset();
    LibXR::Thread::Sleep(160);
    uint32_t zcnt = 0u;
    for (int i = 0; i < 2300; i++)
    {
      const auto ts = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_level, ts);
      if (i == 0)
      {
        gyro_topic.Publish(gyro_zero, ts);
        LibXR::Thread::Sleep(5);
      }
      else
      {
        zcnt++;
        WaitForSampleStep(gyro_topic, gyro_zero, ts, ahrs, zcnt);
      }
      t_us += 1000ULL;
    }
    Check(ahrs.GetSnapshot().zaru_static && ahrs.GetSnapshot().rest,
          "ZARU reaches static and TiltFilter reaches rest before off->on test");

    auto* file = ramfs.FindFile("ahrs");
    Check(file != nullptr, "RamFS file ahrs registered");
    if (file != nullptr)
    {
      char arg0[] = "ahrs";
      char arg_status[] = "status";
      char arg_zaru[] = "zaru";
      char arg_off[] = "off";
      char arg_on[] = "on";
      char arg_bad[] = "bogus";
      char arg_show[] = "show";
      char arg_bad_int[] = "10abc";
      char arg_int[] = "20";
      char arg_reset[] = "reset";

      // Duplicate instance must not steal active owner: 'status' still sees ahrs samples > 0
      char* cmd_status[] = {arg0, arg_status};
      Check(file->Run(2, cmd_status) == 0 && ahrs.GetSnapshot().sample_count > 0u,
            "second active TiltAHRS does not hijack 'ahrs' binding");

      // Rapid zaru off -> on immediately while zaru_static == true must clear static_
      // and static_windows_ (requiring 2 full windows to re-qualify).
      char* cmd_zaru_off[] = {arg0, arg_zaru, arg_off};
      char* cmd_zaru_on[] = {arg0, arg_zaru, arg_on};
      Check(file->Run(3, cmd_zaru_off) == 0, "ahrs zaru off succeeds");
      Check(file->Run(3, cmd_zaru_on) == 0, "rapid ahrs zaru on succeeds");
      LibXR::Thread::Sleep(160);
      Check(ahrs.GetSnapshot().zaru_enabled && !ahrs.GetSnapshot().zaru_static,
            "rapid zaru off->on clears static qualification and restores enabled");

      for (int i = 0; i < 1100; i++)
      {
        t_us += 1000ULL;
        const auto ts = LibXR::MicrosecondTimestamp(t_us);
        accl_topic.Publish(accl_level, ts);
        zcnt++;
        WaitForSampleStep(gyro_topic, gyro_zero, ts, ahrs, zcnt);
      }
      Check(!ahrs.GetSnapshot().zaru_static,
            "1 stationary window after rapid zaru off->on is insufficient");

      for (int i = 0; i < 1200; i++)
      {
        t_us += 1000ULL;
        const auto ts = LibXR::MicrosecondTimestamp(t_us);
        accl_topic.Publish(accl_level, ts);
        zcnt++;
        WaitForSampleStep(gyro_topic, gyro_zero, ts, ahrs, zcnt);
      }
      Check(ahrs.GetSnapshot().zaru_static && ahrs.GetSnapshot().rest,
            "2 stationary windows after rapid zaru off->on re-qualifies static & rest");

      // Verify stale accel clears Rest() starting from Rest() == true.
      for (int i = 0; i < 6; i++)
      {
        t_us += 10000ULL;  // +60 ms gyro-only -> exceeds 50 ms ACCL_STALE_TIMEOUT_S
        zcnt++;
        WaitForSampleStep(gyro_topic, gyro_zero, LibXR::MicrosecondTimestamp(t_us), ahrs,
                          zcnt);
      }
      Check(!ahrs.GetSnapshot().accl_fresh && !ahrs.GetSnapshot().rest,
            "gyro-only stall past 50 ms clears Rest() even when previously resting");

      // Re-establish Rest() == true AND zaru_static == true (2 windows), then verify
      // long gyro stall (> MAX_DT_S) clears both.
      for (int i = 0; i < 2300; i++)
      {
        t_us += 1000ULL;
        const auto ts = LibXR::MicrosecondTimestamp(t_us);
        accl_topic.Publish(accl_level, ts);
        zcnt++;
        WaitForSampleStep(gyro_topic, gyro_zero, ts, ahrs, zcnt);
      }
      Check(ahrs.GetSnapshot().rest && ahrs.GetSnapshot().zaru_static,
            "Rest() and ZARU static both re-established before long-stall test");
      t_us += 200000ULL;  // 200 ms > MAX_DT_S (100 ms) long stall resync
      const uint32_t pre_stall_cnt = ahrs.GetSnapshot().sample_count;
      const auto ts_resync = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_level, ts_resync);
      gyro_topic.Publish(gyro_zero, ts_resync);
      LibXR::Thread::Sleep(10);
      t_us += 1000ULL;
      const auto ts_after_stall = LibXR::MicrosecondTimestamp(t_us);
      accl_topic.Publish(accl_level, ts_after_stall);
      Check(WaitForSampleStep(gyro_topic, gyro_zero, ts_after_stall, ahrs,
                              pre_stall_cnt + 1u),
            "post-stall sample processed cleanly");
      Check(!ahrs.GetSnapshot().rest && !ahrs.GetSnapshot().zaru_static,
            "long gyro stall > MAX_DT_S clears both Rest() and ZARU static");

      char* cmd_zaru_bad[] = {arg0, arg_zaru, arg_bad};
      Check(file->Run(3, cmd_zaru_bad) == -1, "ahrs zaru bogus rejected");

      char* cmd_show_bad[] = {arg0, arg_show, arg_bad_int, arg_int};
      Check(file->Run(4, cmd_show_bad) == -1, "ahrs show with trailing alpha rejected");

      char* cmd_unknown[] = {arg0, arg_bad};
      Check(file->Run(2, cmd_unknown) == -1, "unknown command rejected");

      char* cmd_reset[] = {arg0, arg_reset};
      Check(file->Run(2, cmd_reset) == 0, "ahrs reset succeeds");
      LibXR::Thread::Sleep(160);
      Check(!ahrs.GetSnapshot().ready && ahrs.GetSnapshot().sample_count == 0u,
            "reset clears filter state");
    }
    ahrs_dup.Stop();

    // 7. Reentrant synchronous callback Stop() + concurrent external Stop() deadlock check.
    // Run on a dedicated instance/topics so stop_cb never remains on default topics.
    {
      LibXR::RamFS ramfs_reent("reent");
      TiltAHRS::Param param_reent{};
      param_reent.quaternion_topic_name = "ahrs_quat_stop";
      param_reent.euler_topic_name = "ahrs_euler_stop";
      param_reent.task_stack_depth = 8192u;
      TiltAHRS ahrs_reent(ramfs_reent, param_reent);

      for (int i = 0; i < 30; i++)
      {
        t_us += 1000ULL;
        const auto ts = LibXR::MicrosecondTimestamp(t_us);
        accl_topic.Publish(accl_level, ts);
        gyro_topic.Publish(gyro_zero, ts);
        LibXR::Thread::Sleep(1);
      }

      struct ReentrantCtx
      {
        TiltAHRS* ahrs = nullptr;
        std::atomic<bool> in_callback{false};
        std::atomic<bool> stopper_entered{false};
        std::atomic<bool> called{false};
      } rctx{&ahrs_reent};
      auto stop_cb = LibXR::Topic::Callback::Create(
          [](bool, ReentrantCtx* ctx, const LibXR::Quaternion<float>&)
          {
            if (!ctx->in_callback.exchange(true, std::memory_order_acq_rel))
            {
              // Wait until external stopper thread has signaled entry into Stop()
              // (plus brief yield for join_lock_/Join()) before reentrant Stop().
              for (int k = 0;
                   k < 100 && !ctx->stopper_entered.load(std::memory_order_acquire);
                   ++k)
              {
                LibXR::Thread::Sleep(1);
              }
              LibXR::Thread::Sleep(10);
              ctx->called.store(true, std::memory_order_release);
              ctx->ahrs->Stop();
            }
          },
          &rctx);
      LibXR::Topic::CreateTopic<LibXR::Quaternion<float>>("ahrs_quat_stop")
          .RegisterCallback(stop_cb);

      std::thread stopper1([&] {
        for (int k = 0; k < 500 && !rctx.in_callback.load(std::memory_order_acquire); ++k)
        {
          LibXR::Thread::Sleep(1);
        }
        rctx.stopper_entered.store(true, std::memory_order_release);
        ahrs_reent.Stop();
      });
      for (int i = 0; i < 40 && !rctx.in_callback.load(std::memory_order_acquire); i++)
      {
        t_us += 1000ULL;
        const auto ts = LibXR::MicrosecondTimestamp(t_us);
        accl_topic.Publish(accl_level, ts);
        gyro_topic.Publish(gyro_zero, ts);
        LibXR::Thread::Sleep(2);
      }
      std::thread stopper2([&] { ahrs_reent.Stop(); });
      stopper1.join();
      stopper2.join();
      Check(rctx.called.load(std::memory_order_acquire),
            "reentrant Stop() + concurrent external Stop() completed without deadlock");
    }

    ahrs.Stop();
    // Stopped worker rejects both reset and zaru off/on
    if (file != nullptr)
    {
      char arg0[] = "ahrs";
      char arg_reset[] = "reset";
      char arg_zaru[] = "zaru";
      char arg_off[] = "off";
      char* cmd_reset[] = {arg0, arg_reset};
      char* cmd_zaru_off[] = {arg0, arg_zaru, arg_off};
      Check(file->Run(2, cmd_reset) == -1, "stopped TiltAHRS rejects ahrs reset");
      Check(file->Run(3, cmd_zaru_off) == -1, "stopped TiltAHRS rejects ahrs zaru");
    }
  }

  // 8. Post-destruction RamFS safety & re-binding a new TiltAHRS instance on same RamFS.
  auto* file_after = ramfs.FindFile("ahrs");
  Check(file_after != nullptr, "persistent RamFS node survives cleanly");
  if (file_after != nullptr)
  {
    char arg0[] = "ahrs";
    char arg_status[] = "status";
    char* cmd_status[] = {arg0, arg_status};
    Check(file_after->Run(2, cmd_status) == -1,
          "post-destruction RamFS call safely returns error instead of UAF");
  }

  // Default output topics must now be released and reusable, and destruction from a
  // different new thread after Stop() must not false-trigger worker_id_ check.
  Eigen::Matrix<float, 3, 1> accl_level(0.0f, 0.0f, 1.0f);
  Eigen::Matrix<float, 3, 1> gyro_zero = Eigen::Matrix<float, 3, 1>::Zero();
  auto quat_sub2 =
      LibXR::Topic::ASyncSubscriber<LibXR::Quaternion<float>>("ahrs_quaternion");
  quat_sub2.StartWaiting();
  TiltAHRS::Param param2{};
  param2.gyro_corr_topic_name = "ahrs_quaternion";  // intra-instance collision -> warn+disable
  param2.task_stack_depth = 8192u;
  auto ahrs2 = std::make_unique<TiltAHRS>(ramfs, param2);
  if (file_after != nullptr)
  {
    char arg0[] = "ahrs";
    char arg_status[] = "status";
    char* cmd_status[] = {arg0, arg_status};
    Check(file_after->Run(2, cmd_status) == 0,
          "new TiltAHRS instance cleanly re-binds existing RamFS command & default topics");
  }
  for (int i = 0; i < 30; i++)
  {
    t_us += 1000ULL;
    const auto ts = LibXR::MicrosecondTimestamp(t_us);
    accl_topic.Publish(accl_level, ts);
    gyro_topic.Publish(gyro_zero, ts);
    LibXR::Thread::Sleep(1);
  }
  WaitForSamples(*ahrs2, 20u, 200);
  Check(ahrs2->GetSnapshot().ready && quat_sub2.Available(),
        "reused default output topic actually publishes new instance quaternions");
  ahrs2->Stop();
  std::thread destroyer([&] { ahrs2.reset(); });
  destroyer.join();

  // Existing foreign topic for gyro_corr + existing RamFS Dir 'ahrs' must both guard cleanly.
  auto foreign_corr_topic =
      LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>("foreign_corr");
  auto foreign_sub =
      LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>(foreign_corr_topic);
  foreign_sub.StartWaiting();
  LibXR::RamFS fs_occupied("occupied");
  auto occupied_dir = LibXR::RamFS::CreateDir("ahrs");
  fs_occupied.Add(occupied_dir);
  TiltAHRS::Param param_occ{};
  param_occ.gyro_corr_topic_name = "foreign_corr";
  param_occ.task_stack_depth = 8192u;
  TiltAHRS ahrs_occ(fs_occupied, param_occ);
  for (int i = 0; i < 45; i++)
  {
    t_us += 1000ULL;
    const auto ts = LibXR::MicrosecondTimestamp(t_us);
    accl_topic.Publish(accl_level, ts);
    gyro_topic.Publish(gyro_zero, ts);
    LibXR::Thread::Sleep(1);
  }
  WaitForSamples(ahrs_occ, 35u, 200);
  Check(fs_occupied.FindDir("ahrs") != nullptr && fs_occupied.FindFile("ahrs") == nullptr &&
            !foreign_sub.Available(),
        "occupied RamFS Dir 'ahrs' preserved & foreign gyro_corr suppresses publishing");
  ahrs_occ.Stop();

  // Same-address RamFS placement-new reconstruction must re-register 'ahrs' cleanly.
  alignas(LibXR::RamFS) unsigned char fs_buf[sizeof(LibXR::RamFS)];
  auto* rfs = new (fs_buf) LibXR::RamFS("reuse");
  {
    TiltAHRS::Param param_reuse{};
    param_reuse.quaternion_topic_name = "ahrs_quat_reuse1";
    param_reuse.euler_topic_name = "ahrs_euler_reuse1";
    param_reuse.task_stack_depth = 8192u;
    TiltAHRS a1(*rfs, param_reuse);
    Check(rfs->FindFile("ahrs") != nullptr, "first RamFS gets 'ahrs' node");
    a1.Stop();
  }
  rfs->~RamFS();
  rfs = new (fs_buf) LibXR::RamFS("reuse2");
  {
    TiltAHRS::Param param_reuse2{};
    param_reuse2.quaternion_topic_name = "ahrs_quat_reuse2";
    param_reuse2.euler_topic_name = "ahrs_euler_reuse2";
    param_reuse2.task_stack_depth = 8192u;
    TiltAHRS a2(*rfs, param_reuse2);
    Check(rfs->FindFile("ahrs") != nullptr,
          "reconstructed same-address RamFS re-registers 'ahrs' node");
    a2.Stop();
  }
  rfs->~RamFS();

  std::printf(g_failures == 0 ? "PASS\n" : "%d FAILED\n", g_failures);
  return g_failures == 0 ? 0 : 1;
}
