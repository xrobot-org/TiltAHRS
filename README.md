# TiltAHRS

## 1. 模块作用 / Purpose

`TiltAHRS` 是一个面向 XRobot / LibXR 的轻量级倾角与航向参考系统（AHRS）模块，采用 BasicVQF（惯性系加速度低通校正）与基于 Welford 在线方差的静止零偏学习（ZARU），在独立高优先级线程中融合陀螺仪与加速度计数据，透传 IMU 时间戳发布姿态四元数、欧拉角及可选的在线零偏修正量。

`TiltAHRS` is an Attitude and Heading Reference System (AHRS) module for XRobot / LibXR. Running in a dedicated high-priority thread, it combines gyroscope integration with inertial-frame accelerometer low-pass tilt correction (BasicVQF structure), configurable full-scale saturation recovery, and Welford-based Zero Angular Rate Update (ZARU) bias learning, publishing orientation topics with IMU timestamp passthrough.

---

## 2. 构造接口 / Constructor

```cpp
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
                          .task_stack_depth = 2048u});
```

### 依赖参数 / Dependencies

- `ramfs` (`LibXR::RamFS&`)：用于注册 `ahrs` 调试命令行入口的 RamFS 实例。

### 配置参数 / Configuration (`TiltAHRS::Param`)

| 字段 | 默认值 | 说明 |
| --- | --- | --- |
| `tau_acc` | `3.0f` | 加速度低通时间常数（s），须有限且 > 0 |
| `gyro_full_scale_dps` | `2000.0f` | 陀螺仪满量程（dps）；`0.86x`/`0.98x` 用于饱和恢复阈值，`<= 0` 时关闭饱和恢复 |
| `enable_zaru` | `true` | 是否开启静止在线零偏学习（ZARU） |
| `rest_accl_limit` | `0.05f` | 静止判定的 `\|\|a\| - 1\|` 门限（g） |
| `gyro_topic_name` | `"imu_gyro"` | 订阅的陀螺仪 Topic 名称（复制保存，长度上限 63 字符） |
| `accl_topic_name` | `"imu_accl"` | 订阅的加速度计 Topic 名称 |
| `quaternion_topic_name` | `"ahrs_quaternion"` | 发布的姿态四元数 Topic 名称 |
| `euler_topic_name` | `"ahrs_euler"` | 发布的欧拉角 Topic 名称 |
| `gyro_corr_topic_name` | `""` | 可选的陀螺仪在线修正量 Topic 名称；为空时不创建也不发布 |
| `task_stack_depth` | `2048u` | 工作线程栈深度（字节，最小 1024） |

底层 `TiltAHRSDetail::TiltFilter::Config` 同时开放了完整滤波器策略参数（`max_rate`、`clip_rate`、`fast_rate`、`recover_*`、`rest_*`、`min_accl_norm`、`max_dt`、`accl_block`）。

---

## 3. Topic

| Topic | 方向 / Direction | 类型 / Type | 默认名 / Default |
| --- | --- | --- | --- |
| `gyro_topic_name` | Subscribe | `Eigen::Matrix<float, 3, 1>` | `"imu_gyro"` (rad/s) |
| `accl_topic_name` | Subscribe | `Eigen::Matrix<float, 3, 1>` | `"imu_accl"` (g) |
| `quaternion_topic_name` | Publish | `LibXR::Quaternion<float>` | `"ahrs_quaternion"` (透传 `imu_gyro` 时间戳) |
| `euler_topic_name` | Publish | `LibXR::EulerAngle<float>` | `"ahrs_euler"` (透传 `imu_gyro` 时间戳) |
| `gyro_corr_topic_name` | Publish (Optional) | `Eigen::Matrix<float, 3, 1>` | `""` (默认关闭，每 20 帧发布一次) |

---

## 4. 配置示例 / Configuration Example

### XRobot 1.0 (`User/xrobot.yaml`，适用于 `bsp-dev-c` / `bsp-dev-mc02`)

下方示例假设 BSP 中已配置好完整的 `xrobot-org/BMI088` 硬件参数；保持板级已有硬件参数不变，仅确保两者的 Topic 名称匹配：

```yaml
modules:
  - module: xrobot-org/BMI088
    id: bmi088
    args:
      # 保留 BSP 已有的 BMI088 硬件构造参数，此处仅展示需匹配的 Topic 字段：
      - param:
          gyro_topic_name: "bmi088_gyro"
          accl_topic_name: "bmi088_accl"
  - module: xrobot-org/TiltAHRS
    id: ahrs
    args:
      - ramfs: ramfs
      - param:
          tau_acc: 3.0f
          gyro_full_scale_dps: 2000.0f
          enable_zaru: true
          rest_accl_limit: 0.05f
          gyro_topic_name: "bmi088_gyro"
          accl_topic_name: "bmi088_accl"
          quaternion_topic_name: "ahrs_quaternion"
          euler_topic_name: "ahrs_euler"
          gyro_corr_topic_name: ""
          task_stack_depth: 2048
```

### RamFS 命令行 / CLI (`ahrs`)

- `ahrs` / `ahrs help`：打印当前状态快照和帮助
- `ahrs status`：打印就绪状态、采样周期、静止与饱和恢复标志、在线零偏、当前欧拉角
- `ahrs show [time_ms] [interval_ms]`：周期输出欧拉角与四元数（`time_ms` `[1, 60000]`，`interval_ms` `[10, 5000]`）
- `ahrs print_quat [time_ms] [interval_ms]`：输出 VOFA+ CSV 格式流
- `ahrs zaru <on|off>`：运行时开启/关闭 ZARU（关闭时保留已学零偏）
- `ahrs reset`：重置滤波器与在线零偏状态

---

## 5. 依赖与硬件 / Dependencies and Hardware

- **XRobot 模块依赖**：无（`depends: []`），依赖上游 IMU 驱动先于或启动后发布 `gyro_topic_name` 与 `accl_topic_name`。
- **LibXR 服务依赖**：BSP 需注册 `LibXR::RamFS`（名称 `ramfs`），并已初始化 `LibXR::Timebase`。
- **生命期与多实例约束**：在 FreeRTOS / ThreadX 等无 `Thread::Join()` 的平台上，`TiltAHRS` 实例须具有静态生命期（禁止运行期析构）；若部署多个活跃 `TiltAHRS` 实例，每个实例必须配置唯一的输出 Topic 名称（按 CRC32 校验）与互异的输入 Topic（`gyro_topic_name` != `accl_topic_name`），且仅首个绑定到同一 `RamFS` 的活跃实例持有 `ahrs` CLI 命令。
- **与 `MadgwickAHRS` 的关系**：`TiltAHRS` 与 `xrobot-org/MadgwickAHRS` 均默认注册 `ahrs` CLI 命令及 `"ahrs_quaternion"` / `"ahrs_euler"` Topic，在工程配置（如 `bsp-dev-c` 的 `aerial.yaml`）中作为**替换关系**使用——启用 `TiltAHRS` 时请移除 `MadgwickAHRS`，勿在同一 `RamFS` 或默认工程中共存实例化。
- **航向角说明**：`TiltAHRS` 仅融合陀螺仪与加速度计（无磁力计），因此横滚/俯仰受重力观测绝对收敛，航向角（yaw）为相对陀螺积分航向。
- **协议与算法致谢**：倾角校正核心结构源自 Daniel Laidig 与 Thomas Seel 的 BasicVQF 算法（MIT License，见 [TiltFilter.hpp](TiltFilter.hpp)）；本仓库其余代码采用 Apache-2.0 协议（见 [LICENSE](LICENSE)）。
