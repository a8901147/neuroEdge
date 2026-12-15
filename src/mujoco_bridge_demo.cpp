// Host-side CSV replay for the MuJoCo whole-arm + hand scene (tools/mujoco_bridge/arm_hand_scene.xml): replays a CSV
// instead of real ADC/I2C hardware and prints one line per sample to stdout, read by tools/mujoco_bridge/run_demo.py
// and tools/mujoco_bridge/test_imu_to_mujoco.py. Compared with the firmware loop
// (firmware/src/phase3_control_loop_main.cpp):
//   - shoulder_pitch= / shoulder_roll= are ComplementaryFilter pitch/roll with the firmware's axis remap, as in the
//     firmware's tick line, where they are diagnostics only. run_demo.py drives the model's shoulder from them: older
//     control logic than the firmware's and the live path's (tools/mujoco_bridge/run_demo_live.py), which decode the
//     raw gravity vector.
//   - The grip uses one threshold on the unsmoothed EMG, also older: the firmware smooths the EMG (EMA) first and
//     takes a separate release threshold when the host sends one.
//   - elbow= uses the firmware's formula, the angle between the two IMUs' gravity vectors.
//   - pitch_equiv= / roll_equiv= decode the raw shoulder vector with tilt_azimuth.hpp's oblique_decompose_scaled, the
//     same math as the live path (tools/mujoco_bridge/run_demo_live.py); only test_imu_to_mujoco.py reads them.
//
// Deliberately bypasses include/edgeneuro/pipeline.hpp's EdgeNeuro<> and its LdaClassifier (used by src/main.cpp and
// src/gui_demo.cpp): PRD.md §3 (system architecture) explains why the device uses a GripStateMachine for EMG and
// continuous IMU tracking instead -- window-based classification has 200ms-class latency, wrong for continuous
// orientation tracking or low-latency grip transitions.
//
// The default CSV, data/wearable_1emg_12imu.csv (tools/generate_sample_data.py), has the device's sensor layout: two
// 6-axis IMUs (upper arm + forearm) and one EMG channel (PRD.md §4). src/main.cpp, src/gui_demo.cpp and
// tests/test_integration.cpp use the 6-axis wearable_1emg_6imu.csv instead. CsvSignalProvider only iterates the CSV:
// samples go straight into GripStateMachine, ComplementaryFilter and the raw-vector decode, never into EdgeNeuro<>.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>

#include "edgeneuro/control/grip_state_machine.hpp"
#include "edgeneuro/control/slew_rate_limiter.hpp"
#include "edgeneuro/fusion/complementary_filter.hpp"
#include "edgeneuro/fusion/tilt_azimuth.hpp"
#include "edgeneuro/providers/csv_signal_provider.hpp"

using namespace edgeneuro;

namespace {

constexpr std::size_t kEmgChannels = 1;
constexpr std::size_t kImuChannels = 12; // imu[0..5]=upper-arm IMU, imu[6..11]=forearm IMU
constexpr std::size_t kMaxSamples = 8192; // covers the generated fixture (2000 rows) with headroom
constexpr float kDt = 0.001f;             // 1kHz stream rate, same convention as src/main.cpp

// data/wearable_1emg_12imu.csv's EMG (tools/generate_sample_data.py) is on
// a roughly 0-1 scale: -0.04 to 0.09 at rest, 0.27 to 0.93 in contraction
// bursts. The hardware works in ADC counts (emg_grip_control's calibrated
// threshold is 2037, firmware/src/emg_grip_control_main.cpp), so that value
// does not apply here; 0.15 sits between this file's two ranges.
constexpr float kGripThreshold = 0.15f;
constexpr float kOnDuration = 0.1f;
constexpr float kOffDuration = 0.1f;
// Slow on purpose: at 5.0 a fast grip-close slammed the simulated fingers
// into the grasp object hard enough to launch it off its pedestal --
// verified by directly stepping the MuJoCo model.
constexpr float kSlewRate = 1.5f;

// Shoulder calibration basis for pitch_equiv= / roll_equiv=: the upper-arm
// IMU's raw reading at REST, FORWARD_RAISE and ABDUCTION_LEFT as unit
// vectors. They are the normalized upper-arm averages of those poses in
// tools/mujoco_bridge/test_imu_to_mujoco.py's POSES (real readings captured
// with tools/mujoco_bridge/log_raw_imu.py, 2026-09-05), so that test checks
// this decode against the capture the basis came from.
constexpr float kShoulderRefX = 0.96756683f, kShoulderRefY = -0.24536111f, kShoulderRefZ = -0.06010292f;
constexpr float kShoulderFwdX = 0.23614663f, kShoulderFwdY = -0.53617526f, kShoulderFwdZ = 0.81040166f;
constexpr float kShoulderAbdX = 0.11104646f, kShoulderAbdY = -0.91944181f, kShoulderAbdZ = 0.37722067f;

using Provider = CsvSignalProvider<float, kEmgChannels, kImuChannels, kMaxSamples>;

} // namespace

int main(int argc, char** argv) {
    const std::string csv_path = argc > 1 ? argv[1] : "data/wearable_1emg_12imu.csv";

    Provider provider(csv_path);
    // Unsmoothed EMG, unlike the firmware (see the top comment). A real
    // MyoWare capture replayed here would need the firmware's EMA
    // (kEmgSmoothingAlpha in phase3_control_loop_main.cpp): the raw
    // envelope chatters near the threshold and restarts the debounce
    // (grip_state_machine.hpp's header).
    GripStateMachine<float> grip(kGripThreshold, kOnDuration, kOffDuration);
    SlewRateLimiter<float> setpoint(kSlewRate);
    ComplementaryFilter<float> shoulder_filter(0.98f, kDt); // upper-arm IMU; feeds shoulder_pitch= / shoulder_roll=

    const auto shoulder_basis = make_oblique_basis(
        kShoulderRefX, kShoulderRefY, kShoulderRefZ,
        kShoulderFwdX, kShoulderFwdY, kShoulderFwdZ,
        kShoulderAbdX, kShoulderAbdY, kShoulderAbdZ);

    Provider::SampleT sample;
    std::size_t tick = 0;
    bool filters_initialized = false;

    while (provider.next(sample)) {
        const auto start = std::chrono::steady_clock::now();
        ++tick;

        // imu[0..5] = upper-arm IMU [ax,ay,az,gx,gy,gz], imu[6..11] =
        // forearm IMU in the same order, as data/wearable_1emg_12imu.csv's
        // header row lists them (imu1_ax..imu1_gz, imu2_ax..imu2_gz);
        // CsvSignalProvider keeps the file's column order.
        const float shoulder_raw_ax = sample.imu[0];
        const float shoulder_raw_ay = sample.imu[1];
        const float shoulder_raw_az = sample.imu[2];
        const float shoulder_raw_gy = sample.imu[4];
        const float shoulder_raw_gz = sample.imu[5];

        const float elbow_raw_ax = sample.imu[6];
        const float elbow_raw_ay = sample.imu[7];
        const float elbow_raw_az = sample.imu[8];

        // The firmware's axis remap for its diagnostic ComplementaryFilter
        // (phase3_control_loop_main.cpp, "Axis remap for the diagnostic
        // filter only", which gives the geometry), so shoulder_pitch= /
        // shoulder_roll= use the same axes as the firmware's tick line.
        const float ax = shoulder_raw_ax;
        const float ay = shoulder_raw_az;
        const float az = shoulder_raw_ay;
        const float gx = -shoulder_raw_gy;
        const float gy = shoulder_raw_gz;

        if (!filters_initialized) {
            // skip the cold-start convergence transient
            shoulder_filter.initialize(ax, ay, az);
            filters_initialized = true;
        }
        shoulder_filter.update(gx, gy, ax, ay, az, kDt);

        // Elbow bend: the angle between the two IMUs' raw gravity vectors,
        // as the firmware computes elbow_bend (phase3_control_loop_main.cpp,
        // whose comment says when that equals the elbow angle).
        const float shoulder_mag = std::sqrt(shoulder_raw_ax * shoulder_raw_ax +
                                              shoulder_raw_ay * shoulder_raw_ay +
                                              shoulder_raw_az * shoulder_raw_az);

        // pitch_equiv= / roll_equiv=: oblique_decompose_scaled on the raw
        // shoulder axes, the axes the calibration basis is in (POSES are raw
        // log_raw_imu.py readings); the remap above is for
        // ComplementaryFilter only. The function normalizes the reading
        // itself (its comment in tilt_azimuth.hpp explains the scaling).
        // Skipped, like elbow_bend below, when the reading's magnitude is at
        // most 0.1, where that normalization would divide by ~0.
        float pitch_equiv = 0.0f, roll_equiv = 0.0f;
        if (shoulder_mag > 0.1f) {
            const auto coeffs = oblique_decompose_scaled(shoulder_basis, shoulder_raw_ax, shoulder_raw_ay, shoulder_raw_az);
            pitch_equiv = coeffs.fwd;
            roll_equiv = coeffs.abd;
        }

        const float elbow_mag = std::sqrt(elbow_raw_ax * elbow_raw_ax +
                                           elbow_raw_ay * elbow_raw_ay +
                                           elbow_raw_az * elbow_raw_az);
        float elbow_bend = 0.0f;
        if (shoulder_mag > 0.1f && elbow_mag > 0.1f) {
            const float dot = shoulder_raw_ax * elbow_raw_ax + shoulder_raw_ay * elbow_raw_ay +
                               shoulder_raw_az * elbow_raw_az;
            float cos_angle = dot / (shoulder_mag * elbow_mag);
            if (cos_angle > 1.0f) cos_angle = 1.0f;
            if (cos_angle < -1.0f) cos_angle = -1.0f;
            elbow_bend = std::acos(cos_angle);
        }

        grip.update(sample.emg[0], kDt);
        const float grip_setpoint = setpoint.update(grip.is_gripping() ? 1.0f : 0.0f, kDt);

        // Two shoulder decodes for two readers: run_demo.py drives the
        // model from shoulder_pitch= / shoulder_roll= (ComplementaryFilter),
        // because the synthetic CSV was not generated against the
        // calibration basis above; test_imu_to_mujoco.py checks
        // pitch_equiv= / roll_equiv=, whose fixtures are the capture the
        // basis came from.
        std::cout << "tick=" << tick
                  << " grip=" << grip_setpoint
                  << " gripping=" << (grip.is_gripping() ? 1 : 0)
                  << " shoulder_pitch=" << shoulder_filter.pitch()
                  << " shoulder_roll=" << shoulder_filter.roll()
                  << " elbow=" << elbow_bend
                  << " pitch_equiv=" << pitch_equiv
                  << " roll_equiv=" << roll_equiv
                  << "\n";
        std::cout.flush(); // required: stdout is fully buffered (not line-buffered) once it's a pipe, not a tty

        // Pace to the 1kHz stream rate the data was generated at, same
        // pattern as src/main.cpp.
        const auto end = std::chrono::steady_clock::now();
        std::this_thread::sleep_for(std::chrono::microseconds(1000) -
                                     std::chrono::duration_cast<std::chrono::microseconds>(end - start));
    }

    return 0;
}
