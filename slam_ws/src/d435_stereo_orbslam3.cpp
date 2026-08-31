#include <iostream>
#include <fstream>
#include <iomanip>
#include <string>
#include <chrono>
#include <filesystem>
#include <csignal>
#include <memory>
#include <thread>
#include <cmath>
#include <unistd.h>

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>

#include "System.h"

namespace fs = std::filesystem;

// ============================================================
// Graceful exit
// ============================================================
volatile std::sig_atomic_t g_exit_signal = 0;

void signal_handler(int signal_number)
{
    // First signal: graceful shutdown.
    if (g_exit_signal == 0)
    {
        g_exit_signal = signal_number;
        return;
    }

    // Second signal: emergency exit.
    _exit(128 + signal_number);
}

bool exit_requested()
{
    return g_exit_signal != 0;
}

// ============================================================
// Print one RealSense intrinsics block
// ============================================================
void print_intrinsics(
    const std::string& name,
    const rs2_intrinsics& intr)
{
    std::cout
        << "\n========== " << name << " ==========\n"
        << "Resolution : "
        << intr.width << " x " << intr.height << "\n"
        << std::fixed << std::setprecision(6)
        << "fx         : " << intr.fx << "\n"
        << "fy         : " << intr.fy << "\n"
        << "cx         : " << intr.ppx << "\n"
        << "cy         : " << intr.ppy << "\n"
        << "distortion : ";

    for (int i = 0; i < 5; ++i)
        std::cout << intr.coeffs[i] << " ";

    std::cout
        << "\n====================================\n";
}

// ============================================================
// Compute stereo baseline from RealSense extrinsics
// ============================================================
float compute_baseline(const rs2_extrinsics& extr)
{
    const float x = extr.translation[0];
    const float y = extr.translation[1];
    const float z = extr.translation[2];

    return std::sqrt(x * x + y * y + z * z);
}

// ============================================================
// Generate ORB-SLAM3 stereo settings
//
// We intentionally use Camera.type = "PinHole" and provide both
// cameras + Stereo.T_c1_c2.
//
// This avoids relying on the Rectified-camera path of some
// ORB-SLAM3 revisions while still allowing ORB-SLAM3 to compute
// its own rectification maps from the factory calibration.
//
// Stereo.T_c1_c2 here is T_left_right:
// a 3D point expressed in the RIGHT camera is transformed into
// the LEFT camera. This matches RealSense:
//     right.get_extrinsics_to(left)
// ============================================================
bool write_stereo_settings(
    const std::string& filename,
    const rs2_intrinsics& left,
    const rs2_intrinsics& right,
    const rs2_extrinsics& right_to_left,
    int fps)
{
    std::ofstream out(filename);

    if (!out.is_open())
    {
        std::cerr
            << "[ERROR] Cannot create stereo settings file: "
            << filename << "\n";

        return false;
    }

    const float baseline =
        compute_baseline(right_to_left);

    out << "%YAML:1.0\n\n";
    out << "File.version: \"1.0\"\n\n";

    out << "Camera.type: \"PinHole\"\n\n";

    out << "# Left infrared camera\n";
    out << std::fixed << std::setprecision(9);
    out << "Camera1.fx: " << left.fx << "\n";
    out << "Camera1.fy: " << left.fy << "\n";
    out << "Camera1.cx: " << left.ppx << "\n";
    out << "Camera1.cy: " << left.ppy << "\n";
    out << "Camera1.k1: " << left.coeffs[0] << "\n";
    out << "Camera1.k2: " << left.coeffs[1] << "\n";
    out << "Camera1.p1: " << left.coeffs[2] << "\n";
    out << "Camera1.p2: " << left.coeffs[3] << "\n";
    out << "Camera1.k3: " << left.coeffs[4] << "\n\n";

    out << "# Right infrared camera\n";
    out << "Camera2.fx: " << right.fx << "\n";
    out << "Camera2.fy: " << right.fy << "\n";
    out << "Camera2.cx: " << right.ppx << "\n";
    out << "Camera2.cy: " << right.ppy << "\n";
    out << "Camera2.k1: " << right.coeffs[0] << "\n";
    out << "Camera2.k2: " << right.coeffs[1] << "\n";
    out << "Camera2.p1: " << right.coeffs[2] << "\n";
    out << "Camera2.p2: " << right.coeffs[3] << "\n";
    out << "Camera2.k3: " << right.coeffs[4] << "\n\n";

    out << "Camera.width: " << left.width << "\n";
    out << "Camera.height: " << left.height << "\n";
    out << "Camera.fps: " << fps << "\n";
    out << "Camera.RGB: 1\n\n";

    out << "# Stereo baseline from RealSense factory calibration\n";
    out << "Stereo.b: " << baseline << "\n";
    out << "Stereo.ThDepth: 40.0\n\n";

    out << "# Transform RIGHT camera -> LEFT camera\n";
    out << "Stereo.T_c1_c2: !!opencv-matrix\n";
    out << "   rows: 4\n";
    out << "   cols: 4\n";
    out << "   dt: f\n";
    out << "   data: [";

    // RealSense rotation is row-major.
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            out << right_to_left.rotation[r * 3 + c] << ", ";
        }

        out << right_to_left.translation[r] << ",\n          ";
    }

    out << "0.0, 0.0, 0.0, 1.0]\n\n";

    // More permissive extraction for indoor / lower-texture scenes.
    out << "ORBextractor.nFeatures: 2000\n";
    out << "ORBextractor.scaleFactor: 1.2\n";
    out << "ORBextractor.nLevels: 8\n";
    out << "ORBextractor.iniThFAST: 15\n";
    out << "ORBextractor.minThFAST: 5\n\n";

    // Viewer
    out << "Viewer.KeyFrameSize: 0.05\n";
    out << "Viewer.KeyFrameLineWidth: 1.0\n";
    out << "Viewer.GraphLineWidth: 0.9\n";
    out << "Viewer.PointSize: 2.0\n";
    out << "Viewer.CameraSize: 0.08\n";
    out << "Viewer.CameraLineWidth: 3.0\n";
    out << "Viewer.ViewpointX: 0.0\n";
    out << "Viewer.ViewpointY: -0.7\n";
    out << "Viewer.ViewpointZ: -3.5\n";
    out << "Viewer.ViewpointF: 500.0\n";

    out.close();

    std::cout
        << "\n[INFO] Generated stereo settings:\n"
        << "       " << filename << "\n"
        << "[INFO] Stereo baseline: "
        << std::fixed << std::setprecision(6)
        << baseline << " m\n\n";

    return true;
}

// ============================================================
// Try to configure stereo depth module
// ============================================================
void configure_stereo_sensor(
    const rs2::device& device)
{
    for (auto&& sensor : device.query_sensors())
    {
        try
        {
            if (sensor.supports(
                    RS2_OPTION_ENABLE_AUTO_EXPOSURE))
            {
                sensor.set_option(
                    RS2_OPTION_ENABLE_AUTO_EXPOSURE,
                    1.0f);
            }

            /*
             * Important for visual stereo SLAM:
             * disable the IR projector where possible.
             *
             * The projected dot pattern moves on the scene together
             * with the camera and is not a stable environmental
             * texture for visual feature tracking.
             */
            if (sensor.supports(
                    RS2_OPTION_EMITTER_ENABLED))
            {
                sensor.set_option(
                    RS2_OPTION_EMITTER_ENABLED,
                    0.0f);

                std::cout
                    << "[INFO] IR emitter disabled for stereo SLAM.\n";
            }
        }
        catch (const rs2::error& e)
        {
            std::cerr
                << "[WARN] Sensor option setup failed: "
                << e.what() << "\n";
        }
    }
}

// ============================================================
// Hardware reset one RealSense device
// ============================================================
void try_hardware_reset(
    rs2::context& ctx,
    const std::string& preferred_serial)
{
    try
    {
        rs2::device_list devices =
            ctx.query_devices();

        rs2::device selected;
        bool found = false;

        for (auto&& dev : devices)
        {
            if (!preferred_serial.empty() &&
                dev.supports(
                    RS2_CAMERA_INFO_SERIAL_NUMBER) &&
                preferred_serial ==
                    dev.get_info(
                        RS2_CAMERA_INFO_SERIAL_NUMBER))
            {
                selected = dev;
                found = true;
                break;
            }
        }

        if (!found && devices.size() > 0)
        {
            selected = devices.front();
            found = true;
        }

        if (!found)
        {
            std::cerr
                << "[WARN] No RealSense device available "
                << "for hardware reset.\n";
            return;
        }

        std::cout
            << "[INFO] Hardware-resetting RealSense...\n";

        selected.hardware_reset();
    }
    catch (const std::exception& e)
    {
        std::cerr
            << "[WARN] hardware_reset failed: "
            << e.what() << "\n";
    }
}

// ============================================================
// Wait until RealSense is enumerated again
// ============================================================
bool wait_for_reconnect(
    rs2::context& ctx,
    const std::string& preferred_serial,
    int timeout_seconds)
{
    for (int sec = 0;
         sec < timeout_seconds && !exit_requested();
         ++sec)
    {
        try
        {
            rs2::device_list devices =
                ctx.query_devices();

            for (auto&& dev : devices)
            {
                if (preferred_serial.empty())
                    return true;

                if (dev.supports(
                        RS2_CAMERA_INFO_SERIAL_NUMBER) &&
                    preferred_serial ==
                        dev.get_info(
                            RS2_CAMERA_INFO_SERIAL_NUMBER))
                {
                    return true;
                }
            }
        }
        catch (...)
        {
        }

        std::this_thread::sleep_for(
            std::chrono::seconds(1));
    }

    return false;
}

// ============================================================
// main
// ============================================================
int main(int argc, char** argv)
{
    if (argc != 2)
    {
        std::cerr
            << "\nUsage:\n"
            << "  " << argv[0]
            << " /path/to/ORBvoc.txt\n\n";

        return EXIT_FAILURE;
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    const std::string vocabulary_path =
        argv[1];

    if (!fs::exists(vocabulary_path))
    {
        std::cerr
            << "[ERROR] ORB vocabulary not found:\n"
            << vocabulary_path << "\n";

        return EXIT_FAILURE;
    }

    const fs::path current_path =
        fs::current_path();

    const fs::path project_path =
        current_path.parent_path();

    const fs::path config_dir =
        project_path / "config";

    const fs::path output_dir =
        project_path / "output";

    const fs::path settings_path =
        config_dir / "D435_stereo_runtime.yaml";

    fs::create_directories(config_dir);
    fs::create_directories(output_dir);

    const std::string camera_trajectory =
        (output_dir /
         "StereoCameraTrajectory.txt").string();

    const std::string keyframe_trajectory =
        (output_dir /
         "StereoKeyFrameTrajectory.txt").string();

    std::cout
        << "\n============================================\n"
        << " D435i + ORB-SLAM3 PURE STEREO\n"
        << " Left IR + Right IR, no IMU\n"
        << "============================================\n\n";

    constexpr int WIDTH = 640;
    constexpr int HEIGHT = 480;
    constexpr int FPS = 30;

    constexpr unsigned int
        FRAME_TIMEOUT_MS = 3000;

    constexpr int
        MAX_CONSECUTIVE_FRAME_ERRORS = 3;

    rs2::context ctx;

    std::unique_ptr<rs2::pipeline> pipe =
        std::make_unique<rs2::pipeline>(ctx);

    bool pipe_started = false;

    std::unique_ptr<ORB_SLAM3::System> slam;

    std::string active_serial;

    bool cleanup_done = false;

    auto cleanup =
        [&](bool save_trajectory)
    {
        if (cleanup_done)
            return;

        cleanup_done = true;

        std::cout
            << "\n[INFO] Cleanup started...\n";

        // Release the camera first.
        if (pipe_started && pipe)
        {
            try
            {
                std::cout
                    << "[INFO] Stopping RealSense pipeline...\n";

                pipe->stop();

                pipe_started = false;

                std::cout
                    << "[INFO] RealSense pipeline stopped.\n";
            }
            catch (const std::exception& e)
            {
                std::cerr
                    << "[WARN] RealSense stop failed: "
                    << e.what() << "\n";
            }
        }

        if (pipe)
            pipe.reset();

        if (slam)
        {
            try
            {
                std::cout
                    << "[INFO] Shutting down ORB-SLAM3...\n";

                slam->Shutdown();

                std::cout
                    << "[INFO] ORB-SLAM3 stopped.\n";
            }
            catch (const std::exception& e)
            {
                std::cerr
                    << "[WARN] ORB-SLAM3 shutdown failed: "
                    << e.what() << "\n";
            }

            if (save_trajectory)
            {
                try
                {
                    std::cout
                        << "[INFO] Saving stereo trajectories...\n";

                    slam->SaveTrajectoryTUM(
                        camera_trajectory);

                    slam->SaveKeyFrameTrajectoryTUM(
                        keyframe_trajectory);
                }
                catch (const std::exception& e)
                {
                    std::cerr
                        << "[WARN] Save trajectory failed: "
                        << e.what() << "\n";
                }
            }

            slam.reset();
        }

        cv::destroyAllWindows();

        std::cout
            << "[INFO] Cleanup finished.\n";
    };

    try
    {
        rs2::config cfg;

        /*
         * D435i stereo pair:
         *   Infrared #1 = left
         *   Infrared #2 = right
         */
        cfg.enable_stream(
            RS2_STREAM_INFRARED,
            1,
            WIDTH,
            HEIGHT,
            RS2_FORMAT_Y8,
            FPS);

        cfg.enable_stream(
            RS2_STREAM_INFRARED,
            2,
            WIDTH,
            HEIGHT,
            RS2_FORMAT_Y8,
            FPS);

        // ----------------------------------------------------
        // Start RealSense with retry/recovery
        // ----------------------------------------------------
        rs2::pipeline_profile profile;
        bool started = false;

        constexpr int MAX_START_ATTEMPTS = 3;

        for (int attempt = 1;
             attempt <= MAX_START_ATTEMPTS &&
             !exit_requested();
             ++attempt)
        {
            try
            {
                std::cout
                    << "[INFO] RealSense stereo start attempt "
                    << attempt << "/"
                    << MAX_START_ATTEMPTS
                    << "...\n";

                profile =
                    pipe->start(cfg);

                pipe_started = true;
                started = true;

                std::cout
                    << "[INFO] RealSense stereo pipeline started.\n";

                break;
            }
            catch (const rs2::error& e)
            {
                std::cerr
                    << "[WARN] Stereo start failed:\n"
                    << "       Function: "
                    << e.get_failed_function() << "\n"
                    << "       Message : "
                    << e.what() << "\n";

                if (attempt >= MAX_START_ATTEMPTS)
                    throw;

                try_hardware_reset(
                    ctx,
                    active_serial);

                std::this_thread::sleep_for(
                    std::chrono::seconds(3));

                wait_for_reconnect(
                    ctx,
                    active_serial,
                    10);

                std::this_thread::sleep_for(
                    std::chrono::milliseconds(800));

                pipe.reset();
                pipe =
                    std::make_unique<rs2::pipeline>(ctx);
            }
        }

        if (!started)
        {
            cleanup(false);
            return EXIT_FAILURE;
        }

        rs2::device device =
            profile.get_device();

        std::cout
            << "[INFO] Device: "
            << device.get_info(
                RS2_CAMERA_INFO_NAME)
            << "\n";

        if (device.supports(
                RS2_CAMERA_INFO_SERIAL_NUMBER))
        {
            active_serial =
                device.get_info(
                    RS2_CAMERA_INFO_SERIAL_NUMBER);

            std::cout
                << "[INFO] Serial: "
                << active_serial << "\n";
        }

        if (device.supports(
                RS2_CAMERA_INFO_FIRMWARE_VERSION))
        {
            std::cout
                << "[INFO] Firmware: "
                << device.get_info(
                    RS2_CAMERA_INFO_FIRMWARE_VERSION)
                << "\n";
        }

        configure_stereo_sensor(device);

        // ----------------------------------------------------
        // Get factory stereo calibration
        // ----------------------------------------------------
        auto left_profile =
            profile
                .get_stream(
                    RS2_STREAM_INFRARED,
                    1)
                .as<rs2::video_stream_profile>();

        auto right_profile =
            profile
                .get_stream(
                    RS2_STREAM_INFRARED,
                    2)
                .as<rs2::video_stream_profile>();

        const rs2_intrinsics left_intrinsics =
            left_profile.get_intrinsics();

        const rs2_intrinsics right_intrinsics =
            right_profile.get_intrinsics();

        /*
         * ORB-SLAM3 wants the relative stereo transform.
         * The official RealSense D435i example obtains the
         * transform by querying right -> left.
         */
        const rs2_extrinsics right_to_left =
            right_profile.get_extrinsics_to(
                left_profile);

        print_intrinsics(
            "LEFT IR",
            left_intrinsics);

        print_intrinsics(
            "RIGHT IR",
            right_intrinsics);

        std::cout
            << "\n========== Stereo Extrinsics ==========\n"
            << "RIGHT -> LEFT translation [m]: "
            << right_to_left.translation[0] << ", "
            << right_to_left.translation[1] << ", "
            << right_to_left.translation[2] << "\n"
            << "Baseline: "
            << compute_baseline(right_to_left)
            << " m\n"
            << "=======================================\n";

        if (!write_stereo_settings(
                settings_path.string(),
                left_intrinsics,
                right_intrinsics,
                right_to_left,
                FPS))
        {
            cleanup(false);
            return EXIT_FAILURE;
        }

        // ----------------------------------------------------
        // Warm-up
        // ----------------------------------------------------
        std::cout
            << "[INFO] Warming up stereo cameras...\n";

        for (int i = 0;
             i < 30 && !exit_requested();
             ++i)
        {
            pipe->wait_for_frames(
                FRAME_TIMEOUT_MS);
        }

        if (exit_requested())
        {
            cleanup(false);

            return 128 +
                static_cast<int>(
                    g_exit_signal);
        }

        // ----------------------------------------------------
        // ORB-SLAM3 Stereo
        // ----------------------------------------------------
        std::cout
            << "[INFO] Starting ORB-SLAM3 in STEREO mode...\n";

        slam =
            std::make_unique<ORB_SLAM3::System>(
                vocabulary_path,
                settings_path.string(),
                ORB_SLAM3::System::STEREO,
                true);

        std::cout
            << "\n[INFO] ORB-SLAM3 stereo started.\n"
            << "[INFO] q / ESC / Ctrl+C = safe exit\n"
            << "[INFO] OpenCV window shows LEFT | RIGHT infrared.\n\n";

        size_t frame_count = 0;
        int consecutive_frame_errors = 0;

        double timestamp_offset_sec = 0.0;
        double last_slam_timestamp_sec = -1.0;

        // ----------------------------------------------------
        // Main loop
        // ----------------------------------------------------
        while (!exit_requested())
        {
            rs2::frameset frames;

            try
            {
                frames =
                    pipe->wait_for_frames(
                        FRAME_TIMEOUT_MS);

                consecutive_frame_errors = 0;
            }
            catch (const rs2::error& e)
            {
                if (exit_requested())
                    break;

                ++consecutive_frame_errors;

                std::cerr
                    << "[WARN] Stereo frame timeout/error ("
                    << consecutive_frame_errors
                    << "/"
                    << MAX_CONSECUTIVE_FRAME_ERRORS
                    << "): "
                    << e.what() << "\n";

                if (consecutive_frame_errors <
                    MAX_CONSECUTIVE_FRAME_ERRORS)
                {
                    continue;
                }

                // --------------------------------------------
                // Runtime recovery
                // --------------------------------------------
                std::cerr
                    << "[WARN] Stereo stream stalled. "
                    << "Recovering RealSense...\n";

                try
                {
                    if (pipe_started)
                    {
                        pipe->stop();
                        pipe_started = false;
                    }
                }
                catch (...)
                {
                }

                try_hardware_reset(
                    ctx,
                    active_serial);

                std::this_thread::sleep_for(
                    std::chrono::seconds(3));

                if (!wait_for_reconnect(
                        ctx,
                        active_serial,
                        12))
                {
                    throw std::runtime_error(
                        "D435i did not reconnect");
                }

                std::this_thread::sleep_for(
                    std::chrono::milliseconds(800));

                pipe.reset();
                pipe =
                    std::make_unique<rs2::pipeline>(
                        ctx);

                bool recovered = false;

                for (int retry = 1;
                     retry <= 3 &&
                     !exit_requested();
                     ++retry)
                {
                    try
                    {
                        profile =
                            pipe->start(cfg);

                        pipe_started = true;
                        recovered = true;
                        break;
                    }
                    catch (const rs2::error& start_error)
                    {
                        std::cerr
                            << "[WARN] Recovery start "
                            << retry << "/3 failed: "
                            << start_error.what()
                            << "\n";

                        std::this_thread::sleep_for(
                            std::chrono::seconds(1));
                    }
                }

                if (!recovered)
                {
                    throw std::runtime_error(
                        "Stereo stream recovery failed");
                }

                device =
                    profile.get_device();

                configure_stereo_sensor(
                    device);

                for (int i = 0;
                     i < 15 &&
                     !exit_requested();
                     ++i)
                {
                    pipe->wait_for_frames(
                        FRAME_TIMEOUT_MS);
                }

                /*
                 * The visual stream has a multi-second gap.
                 * Keep the process alive, but reset the active
                 * map before feeding the restarted camera stream.
                 */
                if (slam)
                    slam->ResetActiveMap();

                consecutive_frame_errors = 0;

                std::cout
                    << "[INFO] Stereo stream recovered.\n";

                continue;
            }

            rs2::video_frame left_frame =
                frames.get_infrared_frame(1);

            rs2::video_frame right_frame =
                frames.get_infrared_frame(2);

            if (!left_frame ||
                !right_frame)
            {
                std::cerr
                    << "[WARN] Missing left/right IR frame.\n";

                continue;
            }

            cv::Mat left_view(
                cv::Size(
                    left_frame.get_width(),
                    left_frame.get_height()),
                CV_8UC1,
                const_cast<void*>(
                    left_frame.get_data()),
                cv::Mat::AUTO_STEP);

            cv::Mat right_view(
                cv::Size(
                    right_frame.get_width(),
                    right_frame.get_height()),
                CV_8UC1,
                const_cast<void*>(
                    right_frame.get_data()),
                cv::Mat::AUTO_STEP);

            // Clone because RealSense owns frame memory.
            cv::Mat left_image =
                left_view.clone();

            cv::Mat right_image =
                right_view.clone();

            // ------------------------------------------------
            // Continuous RealSense capture timestamp
            // ------------------------------------------------
            const double camera_timestamp_sec =
                left_frame.get_timestamp()
                / 1000.0;

            double timestamp =
                camera_timestamp_sec +
                timestamp_offset_sec;

            if (last_slam_timestamp_sec >= 0.0 &&
                timestamp <=
                    last_slam_timestamp_sec)
            {
                timestamp_offset_sec +=
                    (last_slam_timestamp_sec +
                     1.0 / FPS) -
                    timestamp;

                timestamp =
                    camera_timestamp_sec +
                    timestamp_offset_sec;
            }

            last_slam_timestamp_sec =
                timestamp;

            // ------------------------------------------------
            // Stereo tracking
            // ------------------------------------------------
            slam->TrackStereo(
                left_image,
                right_image,
                timestamp);

            ++frame_count;

            // ------------------------------------------------
            // Visualize left/right stereo images
            // ------------------------------------------------
            cv::Mat stereo_display;

            cv::hconcat(
                left_image,
                right_image,
                stereo_display);

            /*
             * Horizontal guide lines make it easy to inspect
             * stereo rectification visually: the same physical
             * feature should lie on approximately the same row
             * in both images.
             */
            for (int y = 60;
                 y < stereo_display.rows;
                 y += 60)
            {
                cv::line(
                    stereo_display,
                    cv::Point(0, y),
                    cv::Point(
                        stereo_display.cols - 1,
                        y),
                    cv::Scalar(100),
                    1);
            }

            cv::putText(
                stereo_display,
                "LEFT IR",
                cv::Point(20, 30),
                cv::FONT_HERSHEY_SIMPLEX,
                0.7,
                cv::Scalar(255),
                2);

            cv::putText(
                stereo_display,
                "RIGHT IR",
                cv::Point(WIDTH + 20, 30),
                cv::FONT_HERSHEY_SIMPLEX,
                0.7,
                cv::Scalar(255),
                2);

            cv::putText(
                stereo_display,
                "frame: " +
                    std::to_string(
                        frame_count),
                cv::Point(20, HEIGHT - 20),
                cv::FONT_HERSHEY_SIMPLEX,
                0.6,
                cv::Scalar(255),
                2);

            cv::imshow(
                "D435i Stereo: LEFT IR | RIGHT IR",
                stereo_display);

            const int key =
                cv::waitKey(1);

            if (key == 'q' ||
                key == 'Q' ||
                key == 27)
            {
                std::cout
                    << "\n[INFO] Exit requested.\n";

                break;
            }
        }

        const bool stopped_by_signal =
            exit_requested();

        const int signal_number =
            stopped_by_signal
                ? static_cast<int>(
                      g_exit_signal)
                : 0;

        if (stopped_by_signal)
        {
            std::cout
                << "\n[INFO] Signal "
                << signal_number
                << " received. "
                << "Performing graceful shutdown.\n";
        }

        cleanup(true);

        std::cout
            << "\n============================================\n"
            << " Stereo SLAM finished\n"
            << "============================================\n"
            << "Camera trajectory:\n"
            << camera_trajectory << "\n\n"
            << "KeyFrame trajectory:\n"
            << keyframe_trajectory << "\n\n";

        if (stopped_by_signal)
            return 128 + signal_number;

        return EXIT_SUCCESS;
    }
    catch (const rs2::error& e)
    {
        std::cerr
            << "\n[RealSense ERROR]\n"
            << "Function: "
            << e.get_failed_function()
            << "\n"
            << "Args: "
            << e.get_failed_args()
            << "\n"
            << "Message: "
            << e.what()
            << "\n";

        cleanup(slam != nullptr);

        return EXIT_FAILURE;
    }
    catch (const std::exception& e)
    {
        std::cerr
            << "\n[ERROR] "
            << e.what()
            << "\n";

        cleanup(slam != nullptr);

        return EXIT_FAILURE;
    }
    catch (...)
    {
        std::cerr
            << "\n[ERROR] Unknown exception\n";

        cleanup(slam != nullptr);

        return EXIT_FAILURE;
    }
}
