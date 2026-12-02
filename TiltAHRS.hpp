#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 姿态和航向参考系统（AHRS）模块：陀螺仪积分、惯性系加速度低通校正倾角（BasicVQF 结构）与静止在线零偏学习（ZARU） / Attitude and Heading Reference System (AHRS) Module with gyroscope integration, inertial-frame accelerometer tilt correction (BasicVQF structure) and online static bias learning (ZARU)
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <type_traits>

#include "TiltFilter.hpp"
#include "crc.hpp"
#include "libxr.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "ramfs.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

namespace TiltAHRSDetail
{
/// 全局注册互斥量（命名空间作用域，规避 -fno-threadsafe-statics 下函数内局部静态竞态）
/// Namespace-scope registry mutex avoiding -fno-threadsafe-statics local-static races
inline LibXR::Mutex g_registry_mutex;
}  // namespace TiltAHRSDetail

/**
 * @brief 姿态解算模块：在独立高优先级线程中订阅陀螺仪与加速度计 Topic，使用
 *        BasicVQF 倾角滤波器（可选满量程饱和恢复）和 Welford 静止零偏学习（ZARU），
 *        透传 IMU 时间戳发布四元数、欧拉角及可选的陀螺仪总修正量。
 *        Attitude estimation module: runs in a dedicated high-priority thread, pairs
 *        gyroscope integration with BasicVQF inertial tilt correction (configurable
 *        full-scale recovery) and Welford ZARU bias learning, and publishes attitude
 *        with IMU timestamp passthrough.
 *
 * @note 同一 `RamFS` 上仅允许活跃一个 `TiltAHRS` 控制 `ahrs` 命令；不同实例的输出
 *       Topic 名称应保持唯一且长度不超过 `TOPIC_NAME_LEN - 1` 字节。在 FreeRTOS /
 *       ThreadX 等无 `Thread::Join()` 的嵌入式平台，`TiltAHRS` 实例须具有静态生命期。
 */
class TiltAHRS
{
 public:
  /// 弧度转角度，float，避免运行时的 double 运算
  /// Radians to degrees as float, avoiding runtime double arithmetic
  static constexpr float RAD2DEG = static_cast<float>(180.0 / LibXR::PI);

  /// 每 CORR_DECIMATION 次更新发布一次陀螺仪总修正量
  /// Publish total gyroscope correction every CORR_DECIMATION updates
  static constexpr uint32_t CORR_DECIMATION = 20u;

  /// 加速度计样本陈旧超时阈值，单位 s；超过后停止参与倾角校正和 ZARU
  /// Accelerometer sample staleness timeout in s
  static constexpr float ACCL_STALE_TIMEOUT_S = 0.05f;

  /// 最大接受采样间隔，单位 s
  /// Maximum accepted inter-sample interval in s
  static constexpr float MAX_DT_S = 0.1f;

  /// 输入断流监控告警阈值，单位 s
  /// Input stall warning threshold for OnMonitor in s
  static constexpr float MONITOR_STALL_S = 1.0f;

  /// 接收 Topic 名称的最大缓冲区长度
  /// Fixed buffer size for copied Topic names
  static constexpr size_t TOPIC_NAME_LEN = 64u;

  /**
   * @brief 构造参数。
   *        Construction parameters.
   */
  struct Param
  {
    float tau_acc = 3.0f;             ///< 加速度低通时间常数，单位 s / Accel LPF tau in s
    float gyro_full_scale_dps = 2000.0f;  ///< 陀螺仪满量程 dps（<= 0 关闭饱和恢复）
    bool enable_zaru = true;          ///< 是否开启静止零偏学习 / Enable ZARU
    float rest_accl_limit = 0.05f;    ///< 静止判定 | |a|-1 | 门限 / Rest |a|-1 threshold (g)
    const char* gyro_topic_name = "imu_gyro";
    const char* accl_topic_name = "imu_accl";
    const char* quaternion_topic_name = "ahrs_quaternion";
    const char* euler_topic_name = "ahrs_euler";
    const char* gyro_corr_topic_name = "";  ///< 为空时不创建发布该 Topic / Empty disables
    uint32_t task_stack_depth = 2048u;
  };

  /**
   * @brief 线程安全的只读诊断快照。
   *        Thread-safe diagnostic snapshot.
   */
  struct Snapshot
  {
    LibXR::Quaternion<float> quaternion;
    LibXR::EulerAngle<float> euler;
    float online_bias[3] = {};
    float dt = 0.0f;
    float tau_acc = 3.0f;
    float gyro_full_scale_dps = 2000.0f;
    float rest_accl_limit = 0.05f;
    uint64_t last_sample_us = 0u;
    uint64_t last_rx_local_us = 0u;
    uint32_t sample_count = 0u;
    uint32_t nan_resets = 0u;
    bool ready = false;
    bool init_complete = false;
    bool rest = false;
    bool clipped = false;
    bool recovering = false;
    bool zaru_enabled = true;
    bool zaru_static = false;
    bool accl_fresh = false;
    bool has_gyro = false;
  };

  /**
   * @brief 构造 TiltAHRS：校验配置、注册发布 Topic 与 `ahrs` RamFS 命令，并启动
   *        独立高优先级解算线程。
   *        Construct TiltAHRS: validate parameters, create Topics, register `ahrs`
   *        RamFS command, and start the dedicated high-priority worker thread.
   */
  explicit TiltAHRS(
      LibXR::RamFS& ramfs,
      const Param& param = {.tau_acc = 3.0f,
                            .gyro_full_scale_dps = 2000.0f,
                            .enable_zaru = true,
                            .rest_accl_limit = 0.05f,
                            .gyro_topic_name = "imu_gyro",
                            .accl_topic_name = "imu_accl",
                            .quaternion_topic_name = "ahrs_quaternion",
                            .euler_topic_name = "ahrs_euler",
                            .gyro_corr_topic_name = "",
                            .task_stack_depth = 2048u})
      : param_(SanitizeParam(param)),
        tilt_(TiltAHRSDetail::TiltFilter::Config::FromGyroFullScaleDps(
            param_.tau_acc, param_.gyro_full_scale_dps, param_.rest_accl_limit)),
        zaru_(param_.enable_zaru, MAX_DT_S),
        sample_period_(MAX_DT_S),
        boot_time_us_(LibXR::Timebase::GetMicroseconds())
  {
    CopyTopicName(gyro_topic_buf_, param_.gyro_topic_name, "imu_gyro");
    CopyTopicName(accl_topic_buf_, param_.accl_topic_name, "imu_accl");
    CopyTopicName(quat_topic_buf_, param_.quaternion_topic_name, "ahrs_quaternion");
    CopyTopicName(euler_topic_buf_, param_.euler_topic_name, "ahrs_euler");

    const uint32_t gyro_key =
        LibXR::CRC32::Calculate(gyro_topic_buf_, std::strlen(gyro_topic_buf_));
    const uint32_t accl_key =
        LibXR::CRC32::Calculate(accl_topic_buf_, std::strlen(accl_topic_buf_));
    const uint32_t quat_key =
        LibXR::CRC32::Calculate(quat_topic_buf_, std::strlen(quat_topic_buf_));
    const uint32_t euler_key =
        LibXR::CRC32::Calculate(euler_topic_buf_, std::strlen(euler_topic_buf_));

    REQUIRE(quat_key != euler_key);
    REQUIRE(quat_key != gyro_key);
    REQUIRE(quat_key != accl_key);
    REQUIRE(euler_key != gyro_key);
    REQUIRE(euler_key != accl_key);
    REQUIRE(gyro_key != accl_key);

    bool want_gyro_corr = false;
    if (param_.gyro_corr_topic_name != nullptr && param_.gyro_corr_topic_name[0] != '\0')
    {
      CopyTopicName(gyro_corr_topic_buf_, param_.gyro_corr_topic_name, "");
      const uint32_t corr_key = LibXR::CRC32::Calculate(
          gyro_corr_topic_buf_, std::strlen(gyro_corr_topic_buf_));
      if (corr_key == quat_key || corr_key == euler_key ||
          corr_key == gyro_key || corr_key == accl_key)
      {
        XR_LOG_WARN("TiltAHRS: gyro_corr topic name collides, disabling gyro_corr.");
      }
      else
      {
        want_gyro_corr = true;
      }
    }

    {
      LibXR::Mutex::LockGuard list_guard(BindingListLock());
      auto* const q_existing = LibXR::Topic::Find(quat_topic_buf_);
      if (q_existing != nullptr)
      {
        OutputTopicClaim* const q_claim = FindClaim(q_existing);
        REQUIRE(q_claim != nullptr && !q_claim->active);
      }
      auto* const e_existing = LibXR::Topic::Find(euler_topic_buf_);
      if (e_existing != nullptr)
      {
        OutputTopicClaim* const e_claim = FindClaim(e_existing);
        REQUIRE(e_claim != nullptr && !e_claim->active);
      }
      if (want_gyro_corr)
      {
        auto* const c_existing = LibXR::Topic::Find(gyro_corr_topic_buf_);
        if (c_existing != nullptr)
        {
          OutputTopicClaim* const c_claim = FindClaim(c_existing);
          if (c_claim == nullptr || c_claim->active)
          {
            XR_LOG_WARN(
                "TiltAHRS: gyro_corr topic already exists or is active, disabling gyro_corr.");
            want_gyro_corr = false;
          }
        }
      }

      quaternion_topic_ =
          LibXR::Topic::CreateTopic<decltype(quaternion_)>(quat_topic_buf_);
      quat_claim_ = ActivateClaim(LibXR::Topic::Find(quat_topic_buf_));

      euler_topic_ = LibXR::Topic::CreateTopic<decltype(euler_)>(euler_topic_buf_);
      euler_claim_ = ActivateClaim(LibXR::Topic::Find(euler_topic_buf_));

      if (want_gyro_corr)
      {
        gyro_corr_topic_ =
            LibXR::Topic::CreateTopic<decltype(gyro_corr_)>(gyro_corr_topic_buf_);
        corr_claim_ = ActivateClaim(LibXR::Topic::Find(gyro_corr_topic_buf_));
        publish_gyro_corr_ = true;
      }
    }

    snapshot_.tau_acc = tilt_.Tau();
    snapshot_.gyro_full_scale_dps = param_.gyro_full_scale_dps;
    snapshot_.rest_accl_limit = tilt_.GetConfig().rest_accl_limit;
    snapshot_.zaru_enabled = zaru_.Enabled();

    RegisterRamFSCmd(ramfs);

    thread_started_ = true;
    thread_.Create(this, ThreadFunc, "tilt_ahrs", param_.task_stack_depth,
                   LibXR::Thread::Priority::HIGH);
  }

 private:
  template <typename T>
  static uintptr_t ThreadHandleToUintptr(T handle)
  {
    if constexpr (std::is_pointer_v<T>)
    {
      return reinterpret_cast<uintptr_t>(handle);
    }
    else
    {
      return static_cast<uintptr_t>(handle);
    }
  }

  template <typename ThreadT>
  static constexpr bool HasThreadJoin()
  {
    return requires(ThreadT& t) { t.Join(); };
  }

 public:
  ~TiltAHRS()
  {
    if constexpr (HasThreadJoin<LibXR::Thread>())
    {
      const uintptr_t cur_id = ThreadHandleToUintptr(
          static_cast<LibXR::libxr_thread_handle>(LibXR::Thread::Current()));
      const uintptr_t wid = worker_id_.load(std::memory_order_acquire);
      // 禁止从自身同步输出回调内部析构对象，避免工作线程继续访问已销毁成员
      // Destroying TiltAHRS from its own synchronous callback violates lifetime contract
      REQUIRE(wid == 0u || wid != cur_id);
      Stop();
    }
    else
    {
      // FreeRTOS/ThreadX 上实例须具有静态生命期，不能在运行期析构（Release 同样拦截）
      REQUIRE(false);
    }

    {
      LibXR::Mutex::LockGuard list_guard(BindingListLock());
      if (quat_claim_ != nullptr)
      {
        quat_claim_->active = false;
        quat_claim_ = nullptr;
      }
      if (euler_claim_ != nullptr)
      {
        euler_claim_->active = false;
        euler_claim_ = nullptr;
      }
      if (corr_claim_ != nullptr)
      {
        corr_claim_->active = false;
        corr_claim_ = nullptr;
      }
    }

    if (cmd_binding_ != nullptr)
    {
      LibXR::Mutex::LockGuard guard(cmd_binding_->call_lock);
      if (cmd_binding_->target == this)
      {
        cmd_binding_->target = nullptr;
      }
      cmd_binding_ = nullptr;
    }
  }

  TiltAHRS(const TiltAHRS&) = delete;
  TiltAHRS& operator=(const TiltAHRS&) = delete;

  /**
   * @brief 在支持 Thread::Join 的平台（如 Linux 主机测试）上安全停止并汇合工作线程；
   *        在无 Join 的嵌入式 RTOS 上保持空操作。
   *        Stop and join the worker thread on platforms supporting Thread::Join; no-op
   *        on embedded RTOS targets without Join().
   */
  void Stop() { StopImpl(thread_); }

  /**
   * @brief 获取一致的诊断状态快照。
   *        Get a consistent diagnostic snapshot.
   */
  Snapshot GetSnapshot() const
  {
    LibXR::Mutex::LockGuard guard(lock_);
    return snapshot_;
  }

  /// 请求复位滤波器、在线零偏与采样周期 / Request filter & bias reset.
  void RequestReset()
  {
    LibXR::Mutex::LockGuard guard(cmd_lock_);
    pending_reset_ = true;
  }

  /// 请求开启或关闭 ZARU 静止零偏学习 / Enable or disable ZARU bias learning.
  void SetZaruEnabled(bool enabled)
  {
    LibXR::Mutex::LockGuard guard(cmd_lock_);
    if (!enabled)
    {
      pending_zaru_reset_window_ = true;
    }
    has_pending_zaru_ = true;
    pending_zaru_enabled_ = enabled;
  }

  /**
   * @brief 周期监控回调：检测非有限姿态输出并复位，并基于本地时钟监测启动与运行期断流。
   *        Periodic monitor callback: resets on non-finite attitude and triggers timeout
   *        recovery whenever active input stalls beyond MONITOR_STALL_S.
   */
  void OnMonitor()
  {
    const Snapshot snap = GetSnapshot();
    const bool finite =
        std::isfinite(snap.quaternion.w()) && std::isfinite(snap.quaternion.x()) &&
        std::isfinite(snap.quaternion.y()) && std::isfinite(snap.quaternion.z()) &&
        std::isfinite(snap.euler.Pitch()) && std::isfinite(snap.euler.Roll()) &&
        std::isfinite(snap.euler.Yaw());
    if (!finite)
    {
      XR_LOG_WARN("TiltAHRS: non-finite attitude detected, resetting filter.");
      RequestReset();
      return;
    }

    const auto now = LibXR::Timebase::GetMicroseconds();
    const LibXR::MicrosecondTimestamp ref_time =
        snap.has_gyro ? LibXR::MicrosecondTimestamp(snap.last_rx_local_us)
                      : boot_time_us_;
    const float silence_s = (now - ref_time).ToSecondf();
    if (silence_s > MONITOR_STALL_S)
    {
      if (!stall_warned_.exchange(true, std::memory_order_acq_rel))
      {
        XR_LOG_WARN("TiltAHRS: gyro input timeout.");
      }
      if (snap.has_gyro)
      {
        RequestReset();
      }
    }
    else
    {
      stall_warned_.store(false, std::memory_order_release);
    }
  }

 private:
  struct CmdBinding
  {
    LibXR::RamFS* fs = nullptr;
    LibXR::Mutex call_lock;
    TiltAHRS* target = nullptr;
    LibXR::RamFS::File file;
    CmdBinding* next = nullptr;

    CmdBinding(LibXR::RamFS* ramfs, TiltAHRS* owner)
        : fs(ramfs),
          target(owner),
          file(LibXR::RamFS::CreateFile("ahrs", CommandTrampoline, this))
    {
    }
  };

  struct OutputTopicClaim
  {
    LibXR::Topic::TopicHandle handle = nullptr;
    bool active = false;
    OutputTopicClaim* next = nullptr;
  };

  static OutputTopicClaim*& ClaimListHead()
  {
    static OutputTopicClaim* head = nullptr;
    return head;
  }

  static OutputTopicClaim* FindClaim(LibXR::Topic::TopicHandle handle)
  {
    for (OutputTopicClaim* cur = ClaimListHead(); cur != nullptr; cur = cur->next)
    {
      if (cur->handle == handle)
      {
        return cur;
      }
    }
    return nullptr;
  }

  static OutputTopicClaim* ActivateClaim(LibXR::Topic::TopicHandle handle)
  {
    if (handle == nullptr)
    {
      return nullptr;
    }
    if (OutputTopicClaim* existing = FindClaim(handle); existing != nullptr)
    {
      existing->active = true;
      return existing;
    }
    auto* created = new OutputTopicClaim{handle, true, ClaimListHead()};
    ClaimListHead() = created;
    return created;
  }

  static CmdBinding*& BindingListHead()
  {
    static CmdBinding* head = nullptr;
    return head;
  }

  static LibXR::Mutex& BindingListLock()
  {
    return TiltAHRSDetail::g_registry_mutex;
  }

  void RegisterRamFSCmd(LibXR::RamFS& ramfs)
  {
    LibXR::Mutex::LockGuard list_guard(BindingListLock());
    CmdBinding* existing = nullptr;
    for (CmdBinding* cur = BindingListHead(); cur != nullptr; cur = cur->next)
    {
      if (cur->fs == &ramfs)
      {
        existing = cur;
        break;
      }
    }
    if (existing != nullptr)
    {
      if (ramfs.FindFile("ahrs") == &existing->file)
      {
        LibXR::Mutex::LockGuard call_guard(existing->call_lock);
        if (existing->target == nullptr)
        {
          existing->target = this;
          cmd_binding_ = existing;
        }
        else
        {
          XR_LOG_WARN(
              "TiltAHRS: active 'ahrs' command already bound on this RamFS, skipping.");
        }
        return;
      }
      // 同一地址重建过新 RamFS 实例：解绑旧表项并继续向新 RamFS 注册
      // New RamFS reused same address: detach stale entry and register cleanly
      existing->fs = nullptr;
    }
    if (ramfs.FindFile("ahrs") != nullptr || ramfs.FindDir("ahrs") != nullptr ||
        ramfs.FindCustom("ahrs") != nullptr)
    {
      XR_LOG_WARN("TiltAHRS: RamFS node 'ahrs' already exists, skipping registration.");
      return;
    }
    auto* created = new CmdBinding(&ramfs, this);
    created->next = BindingListHead();
    BindingListHead() = created;
    ramfs.Add(created->file);
    cmd_binding_ = created;
  }

  struct CleanParam
  {
    float tau_acc;
    float gyro_full_scale_dps;
    bool enable_zaru;
    float rest_accl_limit;
    const char* gyro_topic_name;
    const char* accl_topic_name;
    const char* quaternion_topic_name;
    const char* euler_topic_name;
    const char* gyro_corr_topic_name;
    uint32_t task_stack_depth;
  };

  static CleanParam SanitizeParam(const Param& p)
  {
    CleanParam out{};
    out.tau_acc = (std::isfinite(p.tau_acc) && p.tau_acc > 0.0f) ? p.tau_acc : 3.0f;
    out.gyro_full_scale_dps =
        (std::isfinite(p.gyro_full_scale_dps) && p.gyro_full_scale_dps > 0.0f)
            ? p.gyro_full_scale_dps
            : 0.0f;
    out.enable_zaru = p.enable_zaru;
    out.rest_accl_limit =
        (std::isfinite(p.rest_accl_limit) && p.rest_accl_limit > 0.0f)
            ? p.rest_accl_limit
            : 0.05f;
    out.gyro_topic_name = p.gyro_topic_name;
    out.accl_topic_name = p.accl_topic_name;
    out.quaternion_topic_name = p.quaternion_topic_name;
    out.euler_topic_name = p.euler_topic_name;
    out.gyro_corr_topic_name = p.gyro_corr_topic_name;
    out.task_stack_depth = std::max<uint32_t>(p.task_stack_depth, 1024u);
    return out;
  }

  static void CopyTopicName(char (&dst)[TOPIC_NAME_LEN], const char* src,
                            const char* fallback)
  {
    const char* chosen = (src != nullptr && src[0] != '\0') ? src : fallback;
    std::memset(dst, 0, sizeof(dst));
    if (chosen != nullptr)
    {
      if (std::strlen(chosen) >= TOPIC_NAME_LEN)
      {
        XR_LOG_WARN("TiltAHRS: topic name exceeds %u bytes and will be truncated.",
                    static_cast<unsigned>(TOPIC_NAME_LEN - 1u));
      }
      std::strncpy(dst, chosen, sizeof(dst) - 1u);
    }
  }

  template <typename ThreadT>
  void StopImpl(ThreadT& thread)
  {
    if constexpr (HasThreadJoin<ThreadT>())
    {
      stop_requested_.store(true, std::memory_order_release);
      const uintptr_t cur_id = ThreadHandleToUintptr(
          static_cast<LibXR::libxr_thread_handle>(LibXR::Thread::Current()));
      const uintptr_t wid = worker_id_.load(std::memory_order_acquire);
      if (wid != 0u && wid == cur_id)
      {
        return;  // 回调重入：已请求停止，立即返回避免在 join_lock_ 或 Join() 上死锁
      }
      LibXR::Mutex::LockGuard guard(join_lock_);
      if (!thread_started_ || thread_joined_)
      {
        return;
      }
      if (thread.Join() == LibXR::ErrorCode::OK)
      {
        thread_joined_ = true;
      }
    }
    else
    {
      (void)thread;
    }
  }

  static LibXR::EulerAngle<float> ComputeEuler(const float q[4])
  {
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float sinp = std::clamp(2.0f * (w * y - x * z), -1.0f, 1.0f);
    const float pitch = std::asin(sinp);
    if (std::fabs(sinp) >= 1.0f - 1e-6f)
    {
      // 万向锁（±90° 俯仰）时 roll/yaw 表达式退化为 atan2(0, 0)，由 R01/R11 求解等价航向
      // At +/-90 deg pitch gimbal lock, solve yaw from -R(0,1)/R(1,1) with roll=0
      const float yaw =
          std::atan2(2.0f * (w * z - x * y), 1.0f - 2.0f * (x * x + z * z));
      return LibXR::EulerAngle<float>(0.0f, pitch, yaw);
    }
    const float yaw =
        std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (z * z + y * y));
    const float roll =
        std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (y * y + x * x));
    return LibXR::EulerAngle<float>(roll, pitch, yaw);
  }

  static LibXR::Topic::TopicHandle WaitTopicCancelable(const char* name,
                                                       TiltAHRS* ahrs)
  {
    while (true)
    {
      if constexpr (HasThreadJoin<LibXR::Thread>())
      {
        if (ahrs->stop_requested_.load(std::memory_order_acquire))
        {
          return nullptr;
        }
      }
      auto handle = LibXR::Topic::WaitTopic(name, 100u);
      if (handle != nullptr)
      {
        return handle;
      }
      ahrs->ProcessPendingCommands();
    }
  }

  static void ThreadFunc(TiltAHRS* ahrs)
  {
    struct WorkerIdGuard
    {
      std::atomic<uintptr_t>& slot;
      explicit WorkerIdGuard(std::atomic<uintptr_t>& s) : slot(s)
      {
        if constexpr (HasThreadJoin<LibXR::Thread>())
        {
          slot.store(
              ThreadHandleToUintptr(
                  static_cast<LibXR::libxr_thread_handle>(LibXR::Thread::Current())),
              std::memory_order_release);
        }
      }
      ~WorkerIdGuard()
      {
        if constexpr (HasThreadJoin<LibXR::Thread>())
        {
          slot.store(0u, std::memory_order_release);
        }
      }
    } worker_guard{ahrs->worker_id_};

    const auto gyro_handle = WaitTopicCancelable(ahrs->gyro_topic_buf_, ahrs);
    if (gyro_handle == nullptr)
    {
      return;
    }
    const auto accl_handle = WaitTopicCancelable(ahrs->accl_topic_buf_, ahrs);
    if (accl_handle == nullptr)
    {
      return;
    }

    LibXR::Topic::SyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber{
        LibXR::Topic{gyro_handle}, ahrs->gyro_};
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> accl_suber{
        LibXR::Topic{accl_handle}};
    accl_suber.StartWaiting();

    while (true)
    {
      if constexpr (HasThreadJoin<LibXR::Thread>())
      {
        if (ahrs->stop_requested_.load(std::memory_order_acquire))
        {
          break;
        }
      }

      ahrs->ProcessPendingCommands();

      if (gyro_suber.Wait(100u) != LibXR::ErrorCode::OK)
      {
        continue;
      }

      ahrs->ProcessPendingCommands();
      const auto imu_timestamp = gyro_suber.GetTimestamp();

      bool has_new_accl = false;
      Eigen::Matrix<float, 3, 1> new_accl = Eigen::Matrix<float, 3, 1>::Zero();
      LibXR::MicrosecondTimestamp accl_ts = 0u;
      if (accl_suber.Available())
      {
        accl_ts = accl_suber.GetTimestamp();
        new_accl = accl_suber.GetData();
        accl_suber.StartWaiting();
        has_new_accl = true;
      }

      ahrs->Step(imu_timestamp, has_new_accl, new_accl, accl_ts);
    }
  }

  void ProcessPendingCommands()
  {
    bool do_reset = false;
    bool do_zaru_reset = false;
    bool has_zaru = false;
    bool zaru_enable = true;

    {
      LibXR::Mutex::LockGuard guard(cmd_lock_);
      do_reset = pending_reset_;
      pending_reset_ = false;
      do_zaru_reset = pending_zaru_reset_window_;
      pending_zaru_reset_window_ = false;
      has_zaru = has_pending_zaru_;
      zaru_enable = pending_zaru_enabled_;
      has_pending_zaru_ = false;
    }

    bool changed = false;

    if (do_reset)
    {
      tilt_.Reset();
      zaru_.Reset();
      sample_period_.Reset();
      quaternion_ = LibXR::Quaternion<float>();
      euler_ = LibXR::EulerAngle<float>();
      accl_ = Eigen::Matrix<float, 3, 1>::Zero();
      gyro_ = Eigen::Matrix<float, 3, 1>::Zero();
      gyro_corr_ = Eigen::Matrix<float, 3, 1>::Zero();
      last_time_ = 0u;
      last_rx_local_us_ = 0u;
      have_accl_ = false;
      have_gyro_ = false;
      accl_age_s_ = 0.0f;
      corr_count_ = 0u;
      sample_count_ = 0u;
      changed = true;
    }

    if (do_zaru_reset)
    {
      zaru_.ResetStatic();
      changed = true;
    }

    if (has_zaru)
    {
      zaru_.SetEnabled(zaru_enable);
      changed = true;
    }

    if (changed)
    {
      PublishSnapshot(false);
    }
  }

  // 返回 >= 0 表示相对于陀螺时间戳的已历经秒数；< 0 表示样本过期/超出容差
  // Returns initial age in s (>= 0) relative to gyro_ts, or < 0 when stale
  static float AcclInitialAge(LibXR::MicrosecondTimestamp gyro_ts,
                              LibXR::MicrosecondTimestamp accl_ts)
  {
    const float forward_s = (gyro_ts - accl_ts).ToSecondf();
    if (std::isfinite(forward_s) && forward_s <= ACCL_STALE_TIMEOUT_S)
    {
      return std::max(0.0f, forward_s);
    }
    const float backward_s = (accl_ts - gyro_ts).ToSecondf();
    if (std::isfinite(backward_s) && backward_s <= ACCL_STALE_TIMEOUT_S)
    {
      return 0.0f;
    }
    return -1.0f;
  }

  void Step(LibXR::MicrosecondTimestamp timestamp, bool has_new_accl,
            const Eigen::Matrix<float, 3, 1>& new_accl,
            LibXR::MicrosecondTimestamp accl_ts)
  {
    const bool new_accl_finite = has_new_accl && std::isfinite(new_accl.x()) &&
                                 std::isfinite(new_accl.y()) &&
                                 std::isfinite(new_accl.z());
    const float new_accl_age =
        new_accl_finite ? AcclInitialAge(timestamp, accl_ts) : -1.0f;
    const bool new_accl_valid = new_accl_age >= 0.0f;

    if (!have_gyro_)
    {
      last_time_ = timestamp;
      last_rx_local_us_ = static_cast<uint64_t>(LibXR::Timebase::GetMicroseconds());
      have_gyro_ = true;
      sample_period_.Update(0.0f);
      if (new_accl_valid)
      {
        accl_ = new_accl;
        have_accl_ = true;
        accl_age_s_ = new_accl_age;
      }
      PublishSnapshot(have_accl_ && (accl_age_s_ <= ACCL_STALE_TIMEOUT_S));
      return;
    }

    const float elapsed_s = (timestamp - last_time_).ToSecondf();
    const float backward_s = (last_time_ - timestamp).ToSecondf();
    if (!std::isfinite(elapsed_s) || elapsed_s <= 0.0f ||
        (elapsed_s > MAX_DT_S && std::isfinite(backward_s) && backward_s < 1.0f))
    {
      return;  // 乱序或重复时间戳直接丢弃，不倒拨 last_time_
    }
    if (elapsed_s > MAX_DT_S)
    {
      // 真实长停顿（> MAX_DT_S 且非小幅乱序）重新同步时间基并清除静止资格
      // Re-sync after genuine stall and clear static qualification
      last_time_ = timestamp;
      last_rx_local_us_ = static_cast<uint64_t>(LibXR::Timebase::GetMicroseconds());
      sample_period_.Reset();
      sample_period_.Update(0.0f);
      tilt_.ClearRest();
      zaru_.ResetStatic();
      have_accl_ = false;
      accl_age_s_ = 0.0f;
      if (new_accl_valid)
      {
        accl_ = new_accl;
        have_accl_ = true;
        accl_age_s_ = new_accl_age;
      }
      PublishSnapshot(have_accl_ && (accl_age_s_ <= ACCL_STALE_TIMEOUT_S));
      return;
    }

    // 使用真实经过的时间 dt 积分，避免平滑 dt 在丢帧或变采样率下产生累积尺度误差
    // Integrate with actual elapsed dt so dropped frames preserve exact angle integral
    const float dt = elapsed_s;
    last_time_ = timestamp;
    last_rx_local_us_ = static_cast<uint64_t>(LibXR::Timebase::GetMicroseconds());
    sample_period_.Update(dt);

    if (new_accl_valid)
    {
      accl_ = new_accl;
      have_accl_ = true;
      accl_age_s_ = new_accl_age;
    }
    else if (have_accl_)
    {
      accl_age_s_ += dt;
    }

    const bool accl_fresh = have_accl_ && (accl_age_s_ <= ACCL_STALE_TIMEOUT_S);
    if (!accl_fresh)
    {
      tilt_.ClearRest();
    }
    static constexpr float ZERO_ACCL[3] = {0.0f, 0.0f, 0.0f};
    const float* accl_ptr = accl_fresh ? accl_.data() : ZERO_ACCL;

    zaru_.Update(gyro_.data(), accl_ptr, dt, accl_fresh);

    float bias[3] = {};
    zaru_.Bias(bias);
    const float corrected_gyro[3] = {gyro_.x() - bias[0], gyro_.y() - bias[1],
                                     gyro_.z() - bias[2]};
    gyro_corr_ = Eigen::Matrix<float, 3, 1>(-bias[0], -bias[1], -bias[2]);

    tilt_.Update(corrected_gyro, accl_ptr, dt, gyro_.data());

    float q[4];
    tilt_.Quaternion(q);
    if (!std::isfinite(q[0]) || !std::isfinite(q[1]) || !std::isfinite(q[2]) ||
        !std::isfinite(q[3]))
    {
      tilt_.Reset();
      zaru_.ResetStatic();
      quaternion_ = LibXR::Quaternion<float>();
      euler_ = LibXR::EulerAngle<float>();
      nan_resets_++;
      PublishSnapshot(accl_fresh);
      return;
    }

    const LibXR::EulerAngle<float> next_euler = ComputeEuler(q);
    if (!std::isfinite(next_euler.Pitch()) || !std::isfinite(next_euler.Roll()) ||
        !std::isfinite(next_euler.Yaw()))
    {
      tilt_.Reset();
      zaru_.ResetStatic();
      quaternion_ = LibXR::Quaternion<float>();
      euler_ = LibXR::EulerAngle<float>();
      nan_resets_++;
      PublishSnapshot(accl_fresh);
      return;
    }

    quaternion_.w() = q[0];
    quaternion_.x() = q[1];
    quaternion_.y() = q[2];
    quaternion_.z() = q[3];
    euler_ = next_euler;
    sample_count_++;

    if (tilt_.Ready())
    {
      quaternion_topic_.Publish(quaternion_, timestamp);
      euler_topic_.Publish(euler_, timestamp);
      if (publish_gyro_corr_ && (++corr_count_ >= CORR_DECIMATION))
      {
        corr_count_ = 0u;
        gyro_corr_topic_.Publish(gyro_corr_, timestamp);
      }
    }

    PublishSnapshot(accl_fresh);
  }

  void PublishSnapshot(bool accl_fresh)
  {
    Snapshot s;
    s.quaternion = quaternion_;
    s.euler = euler_;
    zaru_.Bias(s.online_bias);
    s.dt = sample_period_.Dt();
    s.tau_acc = tilt_.Tau();
    s.gyro_full_scale_dps = param_.gyro_full_scale_dps;
    s.rest_accl_limit = tilt_.GetConfig().rest_accl_limit;
    s.last_sample_us = static_cast<uint64_t>(last_time_);
    s.last_rx_local_us = last_rx_local_us_;
    s.sample_count = sample_count_;
    s.nan_resets = nan_resets_;
    s.ready = tilt_.Ready();
    s.init_complete = tilt_.InitComplete();
    s.rest = tilt_.Rest();
    s.clipped = tilt_.Clipped();
    s.recovering = tilt_.Recovering();
    s.zaru_enabled = zaru_.Enabled();
    s.zaru_static = zaru_.Static();
    s.accl_fresh = accl_fresh;
    s.has_gyro = have_gyro_;

    LibXR::Mutex::LockGuard guard(lock_);
    snapshot_ = s;
  }

  static bool ParseIntRange(const char* text, int& out, int min_val, int max_val)
  {
    if (text == nullptr || text[0] == '\0')
    {
      return false;
    }
    errno = 0;
    char* end = nullptr;
    const long val = std::strtol(text, &end, 10);
    if (errno == ERANGE || end == text || end == nullptr || *end != '\0')
    {
      return false;
    }
    if (val < static_cast<long>(min_val) || val > static_cast<long>(max_val))
    {
      return false;
    }
    out = static_cast<int>(val);
    return true;
  }

  static void PrintStatus(const Snapshot& s)
  {
    LibXR::STDIO::Printf<
        "Ready: %d | Init: %d | Samples: %u | NaN resets: %u | dt: %.6f s\r\n">(
        s.ready ? 1 : 0, s.init_complete ? 1 : 0, s.sample_count, s.nan_resets, s.dt);
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "Config [tau_acc, fs_dps, rest_g]: [%.3f, %.1f, %.4f]\r\n">(
        s.tau_acc, s.gyro_full_scale_dps, s.rest_accl_limit);
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "Tilt [rest, clipped, recovering]: [%d, %d, %d] | AcclFresh: %d\r\n">(
        s.rest ? 1 : 0, s.clipped ? 1 : 0, s.recovering ? 1 : 0,
        s.accl_fresh ? 1 : 0);
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "ZARU [on, static]: [%d, %d] | Online bias: [%.6f, %.6f, %.6f]\r\n">(
        s.zaru_enabled ? 1 : 0, s.zaru_static ? 1 : 0, s.online_bias[0],
        s.online_bias[1], s.online_bias[2]);
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "Euler (deg) [pitch, roll, yaw]: [%+8.3f, %+8.3f, %+8.3f]\r\n">(
        s.euler.Pitch() * RAD2DEG, s.euler.Roll() * RAD2DEG,
        s.euler.Yaw() * RAD2DEG);
  }

  static void PrintUsage()
  {
    LibXR::STDIO::Printf<"Usage:\r\n">();
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "  ahrs status                            - Show current AHRS state\r\n">();
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "  ahrs show [time_ms] [interval_ms]      - Print Euler & quaternion\r\n">();
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "  ahrs print_quat [time_ms] [interval_ms]- Print VOFA+ CSV stream\r\n">();
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "  ahrs zaru <on|off>                     - Toggle static bias learning\r\n">();
    LibXR::Thread::Sleep(2u);
    LibXR::STDIO::Printf<
        "  ahrs reset                             - Reset filter & online bias\r\n">();
  }

  static int CommandTrampoline(CmdBinding* binding, int argc, char** argv)
  {
    if (binding == nullptr)
    {
      return -1;
    }
    LibXR::Mutex::LockGuard guard(binding->call_lock);
    if (binding->target == nullptr)
    {
      LibXR::STDIO::Printf<"Error: TiltAHRS instance is no longer active.\r\n">();
      return -1;
    }
    return CommandFunc(binding->target, argc, argv);
  }

  static int CommandFunc(TiltAHRS* ahrs, int argc, char** argv)
  {
    if (ahrs == nullptr || argc <= 0 || argv == nullptr)
    {
      return -1;
    }
    if (argc == 1 || (argc == 2 && std::strcmp(argv[1], "help") == 0))
    {
      PrintStatus(ahrs->GetSnapshot());
      LibXR::Thread::Sleep(2u);
      PrintUsage();
      return 0;
    }

    if (argc == 2)
    {
      if (std::strcmp(argv[1], "status") == 0)
      {
        PrintStatus(ahrs->GetSnapshot());
        return 0;
      }
      if (std::strcmp(argv[1], "reset") == 0)
      {
        if (ahrs->stop_requested_.load(std::memory_order_acquire))
        {
          LibXR::STDIO::Printf<"Error: TiltAHRS worker stopped.\r\n">();
          return -1;
        }
        ahrs->RequestReset();
        LibXR::STDIO::Printf<"Queued reset.\r\n">();
        return 0;
      }
    }

    if (argc == 3 && std::strcmp(argv[1], "zaru") == 0)
    {
      if (std::strcmp(argv[2], "on") == 0 || std::strcmp(argv[2], "off") == 0)
      {
        if (ahrs->stop_requested_.load(std::memory_order_acquire))
        {
          LibXR::STDIO::Printf<"Error: TiltAHRS worker stopped.\r\n">();
          return -1;
        }
        const bool on = (std::strcmp(argv[2], "on") == 0);
        ahrs->SetZaruEnabled(on);
        LibXR::STDIO::Printf<"Queued zaru %s.\r\n">(on ? "on" : "off");
        return 0;
      }
      LibXR::STDIO::Printf<"Error: Invalid argument for zaru (use on|off).\r\n">();
      return -1;
    }

    const bool is_show = std::strcmp(argv[1], "show") == 0;
    const bool is_quat = std::strcmp(argv[1], "print_quat") == 0;
    if ((is_show || is_quat) && (argc >= 2 && argc <= 4))
    {
      int time_ms = 1000;
      int interval_ms = 100;
      if (argc >= 3 && !ParseIntRange(argv[2], time_ms, 1, 60000))
      {
        LibXR::STDIO::Printf<"Error: time_ms must be in [1, 60000].\r\n">();
        return -1;
      }
      if (argc == 4 && !ParseIntRange(argv[3], interval_ms, 10, 5000))
      {
        LibXR::STDIO::Printf<"Error: interval_ms must be in [10, 5000].\r\n">();
        return -1;
      }

      while (time_ms > 0)
      {
        const Snapshot s = ahrs->GetSnapshot();
        if (is_show)
        {
          LibXR::STDIO::Printf<
              "Euler: pitch=%+7.5f, roll=%+7.5f, yaw=%+7.5f Quat: w=%+6.4f, "
              "x=%+6.4f, y=%+6.4f, z=%+6.4f, dt=%+7.5f\r\n">(
              s.euler.Pitch(), s.euler.Roll(), s.euler.Yaw(), s.quaternion.w(),
              s.quaternion.x(), s.quaternion.y(), s.quaternion.z(), s.dt);
        }
        else
        {
          LibXR::STDIO::Printf<"%f,%f,%f,%f,%f,%f,%f\n">(
              s.quaternion.w(), s.quaternion.x(), s.quaternion.y(), s.quaternion.z(),
              s.euler.Pitch() * RAD2DEG, s.euler.Roll() * RAD2DEG,
              s.euler.Yaw() * RAD2DEG);
        }
        const int sleep_ms = std::min(time_ms, interval_ms);
        LibXR::Thread::Sleep(static_cast<uint32_t>(sleep_ms));
        time_ms -= sleep_ms;
      }
      return 0;
    }

    LibXR::STDIO::Printf<"Error: Invalid command or arguments.\r\n">();
    LibXR::Thread::Sleep(2u);
    PrintUsage();
    return -1;
  }

  CleanParam param_;
  char gyro_topic_buf_[TOPIC_NAME_LEN] = {};
  char accl_topic_buf_[TOPIC_NAME_LEN] = {};
  char quat_topic_buf_[TOPIC_NAME_LEN] = {};
  char euler_topic_buf_[TOPIC_NAME_LEN] = {};
  char gyro_corr_topic_buf_[TOPIC_NAME_LEN] = {};
  bool publish_gyro_corr_ = false;

  TiltAHRSDetail::TiltFilter tilt_;
  TiltAHRSDetail::ZaruEstimator zaru_;
  TiltAHRSDetail::SamplePeriod sample_period_;
  LibXR::MicrosecondTimestamp boot_time_us_ = 0u;

  LibXR::Topic quaternion_topic_;
  LibXR::Topic euler_topic_;
  LibXR::Topic gyro_corr_topic_;

  LibXR::Quaternion<float> quaternion_;
  LibXR::EulerAngle<float> euler_;
  Eigen::Matrix<float, 3, 1> accl_ = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> gyro_ = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> gyro_corr_ = Eigen::Matrix<float, 3, 1>::Zero();

  LibXR::MicrosecondTimestamp last_time_ = 0u;
  uint64_t last_rx_local_us_ = 0u;
  bool have_accl_ = false;
  bool have_gyro_ = false;
  float accl_age_s_ = 0.0f;
  uint32_t corr_count_ = 0u;
  uint32_t sample_count_ = 0u;
  uint32_t nan_resets_ = 0u;

  mutable LibXR::Mutex lock_;
  Snapshot snapshot_;
  mutable LibXR::Mutex cmd_lock_;
  bool pending_reset_ = false;
  bool pending_zaru_reset_window_ = false;
  bool has_pending_zaru_ = false;
  bool pending_zaru_enabled_ = true;
  std::atomic<bool> stall_warned_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<uintptr_t> worker_id_{0u};

  CmdBinding* cmd_binding_ = nullptr;
  OutputTopicClaim* quat_claim_ = nullptr;
  OutputTopicClaim* euler_claim_ = nullptr;
  OutputTopicClaim* corr_claim_ = nullptr;
  LibXR::Mutex join_lock_;
  bool thread_started_ = false;
  bool thread_joined_ = false;
  LibXR::Thread thread_;
};
