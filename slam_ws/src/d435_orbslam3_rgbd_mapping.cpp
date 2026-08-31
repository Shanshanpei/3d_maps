#include <iostream>
#include <fstream>
#include <iomanip>
#include <string>
#include <chrono>
#include <filesystem>
#include <csignal>
#include <memory>
#include <thread>
#include <unordered_map>
#include <vector>
#include <cstdint>
#include <cmath>
#include <unistd.h>

#include <librealsense2/rs.hpp>

#include <opencv2/opencv.hpp>

#include "System.h"

namespace fs = std::filesystem;

// ------------------------------------------------------------
// Graceful-exit signal handling
// ------------------------------------------------------------
// Only set a sig_atomic_t in the signal handler. Do not call
// iostream, RealSense, OpenCV, or ORB-SLAM3 APIs from the handler.
volatile std::sig_atomic_t g_exit_signal = 0;

void signal_handler(int signal_number)
{
    /*
     * First Ctrl+C / SIGTERM:
     * request graceful cleanup.
     *
     * Second signal:
     * emergency exit. This is mainly a fallback for a driver call
     * such as pipe.start() that may be blocked inside the kernel or
     * librealsense and therefore cannot reach the normal cleanup path.
     *
     * _exit() is used because it is async-signal-safe on POSIX.
     */
    if (g_exit_signal == 0)
    {
        g_exit_signal = signal_number;
        return;
    }

    _exit(128 + signal_number);
}

bool exit_requested()
{
    return g_exit_signal != 0;
}

// ------------------------------------------------------------
// 输出 RealSense 相机信息
// ------------------------------------------------------------
void print_camera_info(
    const rs2_intrinsics& intr,
    float depth_scale)
{
    std::cout << "\n========== D435 Camera ==========\n";

    std::cout << "Resolution : "
              << intr.width << " x "
              << intr.height << "\n";

    std::cout << std::fixed << std::setprecision(6);

    std::cout << "fx         : " << intr.fx << "\n";
    std::cout << "fy         : " << intr.fy << "\n";
    std::cout << "cx         : " << intr.ppx << "\n";
    std::cout << "cy         : " << intr.ppy << "\n";

    std::cout << "distortion : ";
    for (int i = 0; i < 5; ++i)
        std::cout << intr.coeffs[i] << " ";

    std::cout << "\n";

    std::cout << "depth_scale: "
              << depth_scale
              << " meter/unit\n";

    std::cout << "ORB depth factor: "
              << 1.0f / depth_scale
              << "\n";

    std::cout << "=================================\n\n";
}


// ------------------------------------------------------------
// 创建 ORB-SLAM3 RGB-D 配置文件
// ------------------------------------------------------------
bool write_orb_settings(
    const std::string& filename,
    const rs2_intrinsics& intr,
    float depth_scale,
    int fps)
{
    std::ofstream out(filename);

    if (!out.is_open())
    {
        std::cerr
            << "[ERROR] Cannot create settings file: "
            << filename << "\n";

        return false;
    }

    // ORB-SLAM3 将 depth_value / RGBD.DepthMapFactor
    // 转换为米。
    //
    // RealSense:
    // real_depth_meter = raw_depth * depth_scale
    //
    // 因此：
    // RGBD.DepthMapFactor = 1 / depth_scale
    const float depth_map_factor = 1.0f / depth_scale;

    out << "%YAML:1.0\n\n";

    out << "File.version: \"1.0\"\n\n";

    out << "Camera.type: \"PinHole\"\n\n";

    out << "# Camera intrinsics read directly from RealSense\n";

    out << std::fixed << std::setprecision(8);

    out << "Camera1.fx: " << intr.fx << "\n";
    out << "Camera1.fy: " << intr.fy << "\n";
    out << "Camera1.cx: " << intr.ppx << "\n";
    out << "Camera1.cy: " << intr.ppy << "\n\n";

    /*
     * librealsense intrinsics coefficients:
     *
     * coeffs[0] = k1
     * coeffs[1] = k2
     * coeffs[2] = p1
     * coeffs[3] = p2
     * coeffs[4] = k3
     */
    out << "Camera1.k1: " << intr.coeffs[0] << "\n";
    out << "Camera1.k2: " << intr.coeffs[1] << "\n";
    out << "Camera1.p1: " << intr.coeffs[2] << "\n";
    out << "Camera1.p2: " << intr.coeffs[3] << "\n";
    out << "Camera1.k3: " << intr.coeffs[4] << "\n\n";

    out << "Camera.width: " << intr.width << "\n";
    out << "Camera.height: " << intr.height << "\n\n";

    out << "Camera.fps: " << fps << "\n\n";

    /*
     * 我们要求 RealSense 输出 BGR8，
     * OpenCV 接收到的也是 BGR。
     *
     * ORB-SLAM3:
     * 0 = BGR
     * 1 = RGB
     */
    out << "Camera.RGB: 0\n\n";

    /*
     * RGB-D 模式下这里主要影响 ORB-SLAM3
     * 对 close/far map points 的判断。
     *
     * 它不决定 D435 深度图本身的米制尺度。
     */
    out << "Stereo.ThDepth: 40.0\n";
    out << "Stereo.b: 0.075\n\n";

    out << "RGBD.DepthMapFactor: "
        << depth_map_factor
        << "\n\n";

    // ORB extractor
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
        << "[INFO] Generated ORB-SLAM3 settings:\n"
        << "       " << filename << "\n\n";

    return true;
}


// ------------------------------------------------------------
// Dense RGB-D map
// ------------------------------------------------------------
struct VoxelKey
{
    int x;
    int y;
    int z;

    bool operator==(const VoxelKey& other) const
    {
        return x == other.x &&
               y == other.y &&
               z == other.z;
    }
};

struct VoxelKeyHash
{
    std::size_t operator()(const VoxelKey& key) const noexcept
    {
        const std::size_t h1 = std::hash<int>{}(key.x);
        const std::size_t h2 = std::hash<int>{}(key.y);
        const std::size_t h3 = std::hash<int>{}(key.z);

        return h1 ^
               (h2 + 0x9e3779b9 + (h1 << 6) + (h1 >> 2)) ^
               (h3 + 0x9e3779b9 + (h2 << 6) + (h2 >> 2));
    }
};

struct DensePoint
{
    float x;
    float y;
    float z;

    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;
};

using DenseVoxelMap =
    std::unordered_map<VoxelKey, DensePoint, VoxelKeyHash>;

// ------------------------------------------------------------
// Integrate one RGB-D frame into the world point cloud.
//
// Tcw: world -> camera
// Twc: camera -> world
// ------------------------------------------------------------
void integrate_rgbd_frame(
    const cv::Mat& color_bgr,
    const cv::Mat& depth_u16,
    const rs2_intrinsics& intr,
    float depth_scale,
    const Sophus::SE3f& Tcw,
    DenseVoxelMap& voxel_map,
    int pixel_step,
    float min_depth_m,
    float max_depth_m,
    float voxel_size_m)
{
    const Sophus::SE3f Twc =
        Tcw.inverse();

    for (int v = 0;
         v < depth_u16.rows;
         v += pixel_step)
    {
        const std::uint16_t* depth_row =
            depth_u16.ptr<std::uint16_t>(v);

        const cv::Vec3b* color_row =
            color_bgr.ptr<cv::Vec3b>(v);

        for (int u = 0;
             u < depth_u16.cols;
             u += pixel_step)
        {
            const std::uint16_t raw_depth =
                depth_row[u];

            if (raw_depth == 0)
                continue;

            const float z =
                static_cast<float>(raw_depth) *
                depth_scale;

            if (z < min_depth_m ||
                z > max_depth_m)
            {
                continue;
            }

            const float x =
                (static_cast<float>(u) - intr.ppx) *
                z / intr.fx;

            const float y =
                (static_cast<float>(v) - intr.ppy) *
                z / intr.fy;

            const Eigen::Vector3f point_camera(
                x,
                y,
                z);

            const Eigen::Vector3f point_world =
                Twc * point_camera;

            if (!std::isfinite(point_world.x()) ||
                !std::isfinite(point_world.y()) ||
                !std::isfinite(point_world.z()))
            {
                continue;
            }

            const VoxelKey key{
                static_cast<int>(
                    std::floor(
                        point_world.x() /
                        voxel_size_m)),
                static_cast<int>(
                    std::floor(
                        point_world.y() /
                        voxel_size_m)),
                static_cast<int>(
                    std::floor(
                        point_world.z() /
                        voxel_size_m))
            };

            const cv::Vec3b& bgr =
                color_row[u];

            /*
             * One representative point per voxel.
             * This prevents the cloud from growing without limit.
             *
             * OpenCV image order is B,G,R.
             */
            voxel_map[key] = DensePoint{
                point_world.x(),
                point_world.y(),
                point_world.z(),
                bgr[2],
                bgr[1],
                bgr[0]
            };
        }
    }
}

// ------------------------------------------------------------
// Save dense map as binary little-endian PLY.
// MeshLab / CloudCompare can open it directly.
// ------------------------------------------------------------
bool save_dense_ply(
    const std::string& filename,
    const DenseVoxelMap& voxel_map)
{
    std::ofstream out(
        filename,
        std::ios::binary);

    if (!out.is_open())
    {
        std::cerr
            << "[ERROR] Cannot create dense point cloud: "
            << filename
            << "\n";

        return false;
    }

    out
        << "ply\n"
        << "format binary_little_endian 1.0\n"
        << "comment generated by D435 + ORB-SLAM3 RGB-D mapper\n"
        << "element vertex "
        << voxel_map.size()
        << "\n"
        << "property float x\n"
        << "property float y\n"
        << "property float z\n"
        << "property uchar red\n"
        << "property uchar green\n"
        << "property uchar blue\n"
        << "end_header\n";

    for (const auto& item : voxel_map)
    {
        const DensePoint& p =
            item.second;

        out.write(
            reinterpret_cast<const char*>(&p.x),
            sizeof(float));

        out.write(
            reinterpret_cast<const char*>(&p.y),
            sizeof(float));

        out.write(
            reinterpret_cast<const char*>(&p.z),
            sizeof(float));

        out.write(
            reinterpret_cast<const char*>(&p.r),
            sizeof(std::uint8_t));

        out.write(
            reinterpret_cast<const char*>(&p.g),
            sizeof(std::uint8_t));

        out.write(
            reinterpret_cast<const char*>(&p.b),
            sizeof(std::uint8_t));
    }

    out.close();

    std::cout
        << "[INFO] Dense point cloud saved: "
        << filename
        << "\n"
        << "[INFO] Dense voxels: "
        << voxel_map.size()
        << "\n";

    return true;
}


// ------------------------------------------------------------
// main
// ------------------------------------------------------------
int main(int argc, char** argv)
{
    /*
     * argv[1] = ORB vocabulary
     *
     * Example:
     * ./d435_orbslam3 \
     * ../../ORB_SLAM3/Vocabulary/ORBvoc.txt
     */

    if (argc != 2)
    {
        std::cerr
            << "\nUsage:\n"
            << "  "
            << argv[0]
            << " /path/to/ORBvoc.txt\n\n";

        return EXIT_FAILURE;
    }

    // --------------------------------------------------------
    // Graceful exit
    // --------------------------------------------------------
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    const std::string vocabulary_path = argv[1];

    // --------------------------------------------------------
    // Workspace paths
    // --------------------------------------------------------
    const fs::path executable_path =
        fs::absolute(argv[0]);

    /*
     * 正常从：
     *
     * ~/3d_maps/slam_ws/build/d435_orbslam3
     *
     * 启动。
     *
     * 当前工作目录建议固定为 slam_ws/build。
     */
    const fs::path current_path = fs::current_path();

    const fs::path project_path =
        current_path.parent_path();

    const fs::path config_dir =
        project_path / "config";

    const fs::path output_dir =
        project_path / "output";

    const fs::path settings_path =
        config_dir / "D435_runtime.yaml";

    fs::create_directories(config_dir);
    fs::create_directories(output_dir);

    // --------------------------------------------------------
    // Check vocabulary
    // --------------------------------------------------------
    if (!fs::exists(vocabulary_path))
    {
        std::cerr
            << "[ERROR] ORB vocabulary not found:\n"
            << vocabulary_path
            << "\n";

        return EXIT_FAILURE;
    }

    std::cout << "\n";
    std::cout << "============================================\n";
    std::cout << " D435 and ORB-SLAM3 using RGB-D\n";
    std::cout << "============================================\n\n";

    // --------------------------------------------------------
    // Runtime resources
    // --------------------------------------------------------
    rs2::context rs_ctx;
    std::unique_ptr<rs2::pipeline> pipe =
        std::make_unique<rs2::pipeline>(rs_ctx);
    bool pipe_started = false;
    std::string active_serial;

    std::unique_ptr<ORB_SLAM3::System> slam;

    const std::string camera_trajectory =
        (output_dir / "CameraTrajectory.txt").string();

    const std::string keyframe_trajectory =
        (output_dir / "KeyFrameTrajectory.txt").string();

    const std::string dense_map_path =
        (output_dir / "dense_map_rgbd.ply").string();

    DenseVoxelMap dense_voxel_map;

    /*
     * Dense-map parameters.
     *
     * PIXEL_STEP=4:
     *   use 1/16 of the RGB-D pixels per integrated frame.
     *
     * MAP_FRAME_INTERVAL=3:
     *   integrate one frame out of every 3 frames.
     *
     * VOXEL_SIZE_M=0.025:
     *   one map point per 2.5 cm voxel.
     */
    constexpr int MAP_PIXEL_STEP = 4;
    constexpr int MAP_FRAME_INTERVAL = 3;
    constexpr float MAP_MIN_DEPTH_M = 0.25f;
    constexpr float MAP_MAX_DEPTH_M = 5.0f;
    constexpr float MAP_VOXEL_SIZE_M = 0.025f;

    bool cleanup_done = false;

    /*
     * All exit paths come through here:
     *
     * 1. q / ESC
     * 2. Ctrl+C (SIGINT)
     * 3. SIGTERM
     * 4. RealSense exception
     * 5. std::exception
     *
     * Stop RealSense first so the USB/UVC device is released
     * as early as possible.
     */
    auto cleanup = [&](bool save_trajectories)
    {
        if (cleanup_done)
            return;

        cleanup_done = true;

        std::cout
            << "\n[INFO] Cleanup started...\n";

        if (pipe_started)
        {
            try
            {
                std::cout
                    << "[INFO] Stopping RealSense pipeline...\n";

                pipe->stop();

                std::cout
                    << "[INFO] RealSense pipeline stopped.\n";
            }
            catch (const std::exception& e)
            {
                std::cerr
                    << "[WARN] RealSense stop failed: "
                    << e.what()
                    << "\n";
            }

            pipe_started = false;
        }

        /*
         * Destroy the pipeline while we are still inside cleanup.
         * This avoids leaving its destructor until after the final
         * "Cleanup finished" message and makes lifetime ordering
         * explicit.
         */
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
                    << e.what()
                    << "\n";
            }

            if (save_trajectories)
            {
                try
                {
                    std::cout
                        << "[INFO] Saving camera trajectory...\n";

                    slam->SaveTrajectoryTUM(
                        camera_trajectory);

                    std::cout
                        << "[INFO] Saving keyframe trajectory...\n";

                    slam->SaveKeyFrameTrajectoryTUM(
                        keyframe_trajectory);
                }
                catch (const std::exception& e)
                {
                    std::cerr
                        << "[WARN] Saving trajectory failed: "
                        << e.what()
                        << "\n";
                }
            }

            slam.reset();
        }

        if (!dense_voxel_map.empty())
        {
            std::cout
                << "[INFO] Saving dense RGB-D map...\n";

            save_dense_ply(
                dense_map_path,
                dense_voxel_map);
        }

        try
        {
            cv::destroyAllWindows();
        }
        catch (const std::exception& e)
        {
            std::cerr
                << "[WARN] OpenCV window cleanup failed: "
                << e.what()
                << "\n";
        }

        std::cout
            << "[INFO] Cleanup finished.\n";
    };

    try
    {
        // ----------------------------------------------------
        // RealSense configuration
        // ----------------------------------------------------
        rs2::config cfg;

        constexpr int WIDTH  = 640;
        constexpr int HEIGHT = 480;
        constexpr int FPS    = 30;

        // wait_for_frames() must not block forever.
        constexpr unsigned int FRAME_TIMEOUT_MS = 3000;

        // Allow several temporary frame failures before exiting.
        constexpr int MAX_CONSECUTIVE_FRAME_ERRORS = 3;

        /*
         * Depth: Z16
         * Color: BGR8
         */
        cfg.enable_stream(
            RS2_STREAM_DEPTH,
            WIDTH,
            HEIGHT,
            RS2_FORMAT_Z16,
            FPS);

        cfg.enable_stream(
            RS2_STREAM_COLOR,
            WIDTH,
            HEIGHT,
            RS2_FORMAT_BGR8,
            FPS);

        std::cout
            << "[INFO] Starting RealSense...\n";

        // ----------------------------------------------------
        // Start with automatic recovery
        // ----------------------------------------------------
        constexpr int MAX_START_ATTEMPTS = 3;
        constexpr int RESET_WAIT_SECONDS = 3;
        constexpr int RECONNECT_TIMEOUT_SECONDS = 10;

        rs2::pipeline_profile profile;
        bool started = false;

        for (int attempt = 1;
             attempt <= MAX_START_ATTEMPTS && !exit_requested();
             ++attempt)
        {
            try
            {
                std::cout
                    << "[INFO] RealSense start attempt "
                    << attempt
                    << "/"
                    << MAX_START_ATTEMPTS
                    << "...\n";

                profile = pipe->start(cfg);
                pipe_started = true;
                started = true;

                std::cout
                    << "[INFO] RealSense pipeline started.\n";

                break;
            }
            catch (const rs2::error& e)
            {
                std::cerr
                    << "[WARN] RealSense start failed on attempt "
                    << attempt
                    << "/"
                    << MAX_START_ATTEMPTS
                    << ":\n"
                    << "       Function: "
                    << e.get_failed_function()
                    << "\n"
                    << "       Message : "
                    << e.what()
                    << "\n";

                if (attempt >= MAX_START_ATTEMPTS ||
                    exit_requested())
                {
                    throw;
                }

                /*
                 * A failed VIDIOC_S_FMT/start can leave the
                 * RealSense/UVC device in a bad state.
                 *
                 * Try a hardware reset before the next attempt.
                 * hardware_reset() invalidates existing device
                 * handles, so do not retain/use the old device.
                 */
                try
                {
                    rs2::device_list devices =
                        rs_ctx.query_devices();

                    if (devices.size() == 0)
                    {
                        std::cerr
                            << "[WARN] No RealSense device found "
                            << "for hardware reset.\n";
                    }
                    else
                    {
                        rs2::device reset_device =
                            devices.front();

                        std::string reset_serial;

                        if (reset_device.supports(
                                RS2_CAMERA_INFO_SERIAL_NUMBER))
                        {
                            reset_serial =
                                reset_device.get_info(
                                    RS2_CAMERA_INFO_SERIAL_NUMBER);
                        }

                        std::cout
                            << "[INFO] Hardware-resetting RealSense";

                        if (!reset_serial.empty())
                            std::cout << " " << reset_serial;

                        std::cout << "...\n";

                        reset_device.hardware_reset();

                        std::cout
                            << "[INFO] Hardware reset requested. "
                            << "Waiting for USB re-enumeration...\n";
                    }
                }
                catch (const rs2::error& reset_error)
                {
                    std::cerr
                        << "[WARN] Hardware reset failed: "
                        << reset_error.what()
                        << "\n";
                }

                // Give the USB device time to disappear first.
                for (int i = 0;
                     i < RESET_WAIT_SECONDS * 10 &&
                     !exit_requested();
                     ++i)
                {
                    std::this_thread::sleep_for(
                        std::chrono::milliseconds(100));
                }

                if (exit_requested())
                    break;

                // Wait until a RealSense device appears again.
                bool reconnected = false;

                for (int sec = 0;
                     sec < RECONNECT_TIMEOUT_SECONDS &&
                     !exit_requested();
                     ++sec)
                {
                    try
                    {
                        rs2::device_list devices =
                            rs_ctx.query_devices();

                        if (devices.size() > 0)
                        {
                            reconnected = true;
                            break;
                        }
                    }
                    catch (const rs2::error&)
                    {
                        // Device is still re-enumerating.
                    }

                    std::this_thread::sleep_for(
                        std::chrono::seconds(1));
                }

                if (!reconnected)
                {
                    std::cerr
                        << "[WARN] RealSense did not reappear "
                        << "within "
                        << RECONNECT_TIMEOUT_SECONDS
                        << " seconds. Retrying start anyway.\n";
                }
                else
                {
                    std::cout
                        << "[INFO] RealSense device reconnected.\n";
                }

                /*
                 * Small settle delay after enumeration. Some USB
                 * stacks expose the device node slightly before all
                 * UVC interfaces are fully ready.
                 */
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(800));

                // Discard the pipeline object involved in the
                // failed start and create a fresh one for retry.
                pipe.reset();
                pipe =
                    std::make_unique<rs2::pipeline>(rs_ctx);
            }
        }

        if (exit_requested())
        {
            std::cout
                << "\n[INFO] Exit requested during "
                << "RealSense startup.\n";

            cleanup(false);

            return 128 +
                static_cast<int>(g_exit_signal);
        }

        if (!started)
        {
            throw std::runtime_error(
                "RealSense could not be started");
        }

        // ----------------------------------------------------
        // Device info
        // ----------------------------------------------------
        rs2::device device =
            profile.get_device();

        std::cout
            << "[INFO] Device: "
            << device.get_info(RS2_CAMERA_INFO_NAME)
            << "\n";

        if (device.supports(
                RS2_CAMERA_INFO_SERIAL_NUMBER))
        {
            active_serial =
                device.get_info(
                    RS2_CAMERA_INFO_SERIAL_NUMBER);

            std::cout
                << "[INFO] Serial: "
                << active_serial
                << "\n";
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

        // ----------------------------------------------------
        // Depth scale
        // ----------------------------------------------------
        rs2::depth_sensor depth_sensor =
            device.first<rs2::depth_sensor>();

        const float depth_scale =
            depth_sensor.get_depth_scale();

        // ----------------------------------------------------
        // Color intrinsics
        // ----------------------------------------------------
        auto color_stream =
            profile
                .get_stream(RS2_STREAM_COLOR)
                .as<rs2::video_stream_profile>();

        const rs2_intrinsics color_intrinsics =
            color_stream.get_intrinsics();

        print_camera_info(
            color_intrinsics,
            depth_scale);

        // ----------------------------------------------------
        // Generate YAML
        // ----------------------------------------------------
        if (!write_orb_settings(
                settings_path.string(),
                color_intrinsics,
                depth_scale,
                FPS))
        {
            cleanup(false);
            return EXIT_FAILURE;
        }

        // ----------------------------------------------------
        // Depth -> Color alignment
        // ----------------------------------------------------
        std::unique_ptr<rs2::align> align_to_color =
            std::make_unique<rs2::align>(
                RS2_STREAM_COLOR);

        /*
         * Wait several frames for auto exposure.
         *
         * A finite timeout is important: Ctrl+C sets the signal
         * flag, and this loop can then leave within at most one
         * frame timeout instead of blocking indefinitely.
         */
        std::cout
            << "[INFO] Warming up camera...\n";

        for (int i = 0; i < 30 && !exit_requested(); ++i)
        {
            try
            {
                pipe->wait_for_frames(
                    FRAME_TIMEOUT_MS);
            }
            catch (const rs2::error&)
            {
                if (exit_requested())
                    break;

                throw;
            }
        }

        if (exit_requested())
        {
            std::cout
                << "\n[INFO] Signal "
                << g_exit_signal
                << " received during camera warm-up.\n";

            const int signal_number =
                static_cast<int>(g_exit_signal);

            cleanup(false);

            return 128 + signal_number;
        }

        // ----------------------------------------------------
        // ORB-SLAM3
        // ----------------------------------------------------
        std::cout
            << "[INFO] Starting ORB-SLAM3...\n";

        slam = std::make_unique<ORB_SLAM3::System>(
            vocabulary_path,
            settings_path.string(),
            ORB_SLAM3::System::RGBD,
            true);

        std::cout
            << "\n[INFO] ORB-SLAM3 started.\n"
            << "[INFO] Press q / ESC or Ctrl+C to quit safely.\n\n";

        // ----------------------------------------------------
        // RealSense timestamp continuity
        // ----------------------------------------------------
        // Use the camera capture timestamp during normal operation.
        // If hardware_reset() restarts the camera clock, move the
        // new timestamp epoch forward so ORB-SLAM3 never sees time
        // move backwards.
        double timestamp_offset_sec = 0.0;
        double last_slam_timestamp_sec = -1.0;

        size_t frame_count = 0;
        int consecutive_frame_errors = 0;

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
                    << "[WARN] RealSense frame error ("
                    << consecutive_frame_errors
                    << "/"
                    << MAX_CONSECUTIVE_FRAME_ERRORS
                    << "): "
                    << e.what()
                    << "\n";

                if (consecutive_frame_errors >=
                    MAX_CONSECUTIVE_FRAME_ERRORS)
                {
                    std::cerr
                        << "[WARN] RealSense stream appears stalled. "
                        << "Attempting in-process recovery...\n";

                    // --------------------------------------------
                    // Stop the stalled stream
                    // --------------------------------------------
                    if (pipe_started)
                    {
                        try
                        {
                            pipe->stop();
                        }
                        catch (const std::exception& stop_error)
                        {
                            std::cerr
                                << "[WARN] stop() during recovery: "
                                << stop_error.what()
                                << "\n";
                        }

                        pipe_started = false;
                    }

                    // --------------------------------------------
                    // Hardware reset the same camera
                    // --------------------------------------------
                    try
                    {
                        rs2::device_list devices =
                            rs_ctx.query_devices();

                        int reset_index = -1;
                        int index = 0;

                        for (auto&& dev : devices)
                        {
                            if (!active_serial.empty() &&
                                dev.supports(
                                    RS2_CAMERA_INFO_SERIAL_NUMBER) &&
                                active_serial ==
                                    dev.get_info(
                                        RS2_CAMERA_INFO_SERIAL_NUMBER))
                            {
                                reset_index = index;
                                break;
                            }

                            ++index;
                        }

                        if (reset_index < 0 && devices.size() > 0)
                            reset_index = 0;

                        if (reset_index >= 0)
                        {
                            rs2::device reset_device =
                                devices[reset_index];

                            std::cout
                                << "[INFO] Hardware-resetting "
                                << "RealSense after stream stall...\n";

                            reset_device.hardware_reset();
                        }
                        else
                        {
                            std::cerr
                                << "[WARN] Camera disappeared before "
                                << "hardware_reset().\n";
                        }
                    }
                    catch (const std::exception& reset_error)
                    {
                        std::cerr
                            << "[WARN] hardware_reset() during "
                            << "recovery failed: "
                            << reset_error.what()
                            << "\n";
                    }

                    // Let the old USB interfaces disappear.
                    std::this_thread::sleep_for(
                        std::chrono::seconds(3));

                    // --------------------------------------------
                    // Wait for USB re-enumeration
                    // --------------------------------------------
                    bool reconnected = false;

                    for (int sec = 0;
                         sec < 12 && !exit_requested();
                         ++sec)
                    {
                        try
                        {
                            rs2::device_list devices =
                                rs_ctx.query_devices();

                            for (auto&& dev : devices)
                            {
                                if (active_serial.empty())
                                {
                                    reconnected = true;
                                    break;
                                }

                                if (dev.supports(
                                        RS2_CAMERA_INFO_SERIAL_NUMBER) &&
                                    active_serial ==
                                        dev.get_info(
                                            RS2_CAMERA_INFO_SERIAL_NUMBER))
                                {
                                    reconnected = true;
                                    break;
                                }
                            }
                        }
                        catch (const rs2::error&)
                        {
                        }

                        if (reconnected)
                            break;

                        std::this_thread::sleep_for(
                            std::chrono::seconds(1));
                    }

                    if (exit_requested())
                        break;

                    if (!reconnected)
                    {
                        throw std::runtime_error(
                            "RealSense did not reconnect after "
                            "hardware reset");
                    }

                    std::cout
                        << "[INFO] RealSense reconnected. "
                        << "Restarting stream...\n";

                    std::this_thread::sleep_for(
                        std::chrono::milliseconds(800));

                    // --------------------------------------------
                    // Recreate pipeline and restart streams
                    // --------------------------------------------
                    pipe.reset();
                    pipe =
                        std::make_unique<rs2::pipeline>(
                            rs_ctx);

                    bool recovered = false;

                    for (int retry = 1;
                         retry <= 3 && !exit_requested();
                         ++retry)
                    {
                        try
                        {
                            std::cout
                                << "[INFO] Recovery start attempt "
                                << retry
                                << "/3...\n";

                            profile =
                                pipe->start(cfg);

                            pipe_started = true;
                            recovered = true;
                            break;
                        }
                        catch (const rs2::error& start_error)
                        {
                            std::cerr
                                << "[WARN] Recovery start failed: "
                                << start_error.what()
                                << "\n";

                            std::this_thread::sleep_for(
                                std::chrono::seconds(1));
                        }
                    }

                    if (!recovered)
                    {
                        throw std::runtime_error(
                            "RealSense stream recovery failed");
                    }

                    // Recreate the align processing block because
                    // the underlying stream profiles were recreated.
                    align_to_color =
                        std::make_unique<rs2::align>(
                            RS2_STREAM_COLOR);

                    // Warm up the restarted camera.
                    for (int i = 0;
                         i < 15 && !exit_requested();
                         ++i)
                    {
                        pipe->wait_for_frames(
                            FRAME_TIMEOUT_MS);
                    }

                    /*
                     * There was a multi-second image discontinuity.
                     * Starting a fresh active map is safer than
                     * feeding the old local map with a discontinuous
                     * camera stream.
                     */
                    if (slam)
                    {
                        std::cout
                            << "[INFO] Resetting ORB-SLAM3 active "
                            << "map after camera recovery...\n";

                        slam->ResetActiveMap();
                    }

                    consecutive_frame_errors = 0;

                    std::cout
                        << "[INFO] RealSense stream recovered. "
                        << "Continuing SLAM.\n";

                    continue;
                }

                continue;
            }

            /*
             * Align depth image to RGB image.
             */
            rs2::frameset aligned_frames =
                align_to_color->process(frames);

            rs2::video_frame color_frame =
                aligned_frames.get_color_frame();

            rs2::depth_frame depth_frame =
                aligned_frames.get_depth_frame();

            if (!color_frame || !depth_frame)
            {
                std::cerr
                    << "[WARN] Missing RGB/depth frame\n";

                continue;
            }

            // ------------------------------------------------
            // cv::Mat: color
            // ------------------------------------------------
            cv::Mat color(
                cv::Size(
                    color_frame.get_width(),
                    color_frame.get_height()),
                CV_8UC3,
                (void*)color_frame.get_data(),
                cv::Mat::AUTO_STEP);

            /*
             * clone() is intentional.
             *
             * RealSense owns the original frame memory.
             */
            cv::Mat color_image =
                color.clone();

            // ------------------------------------------------
            // cv::Mat: depth
            // ------------------------------------------------
            cv::Mat depth(
                cv::Size(
                    depth_frame.get_width(),
                    depth_frame.get_height()),
                CV_16UC1,
                (void*)depth_frame.get_data(),
                cv::Mat::AUTO_STEP);

            cv::Mat depth_image =
                depth.clone();

            // ------------------------------------------------
            // RealSense capture timestamp -> continuous seconds
            // ------------------------------------------------
            const double camera_timestamp_sec =
                color_frame.get_timestamp() / 1000.0;

            double timestamp =
                camera_timestamp_sec + timestamp_offset_sec;

            if (last_slam_timestamp_sec >= 0.0 &&
                timestamp <= last_slam_timestamp_sec)
            {
                timestamp_offset_sec +=
                    (last_slam_timestamp_sec + 1.0 / FPS) -
                    timestamp;

                timestamp =
                    camera_timestamp_sec + timestamp_offset_sec;
            }

            last_slam_timestamp_sec = timestamp;

            // ------------------------------------------------
            // ORB-SLAM3 RGB-D tracking
            // ------------------------------------------------
            const Sophus::SE3f Tcw =
                slam->TrackRGBD(
                    color_image,
                    depth_image,
                    timestamp);

            ++frame_count;

            const int tracking_state =
                slam->GetTrackingState();

            /*
             * ORB_SLAM3::Tracking::OK == 2.
             *
             * Only fuse depth while visual tracking is valid.
             * When ORB-SLAM3 is LOST we pause dense mapping instead
             * of writing depth into the map with an invalid pose.
             */
            const bool tracking_ok =
                tracking_state ==
                ORB_SLAM3::Tracking::OK;

            if (tracking_ok &&
                frame_count %
                    MAP_FRAME_INTERVAL == 0)
            {
                integrate_rgbd_frame(
                    color_image,
                    depth_image,
                    color_intrinsics,
                    depth_scale,
                    Tcw,
                    dense_voxel_map,
                    MAP_PIXEL_STEP,
                    MAP_MIN_DEPTH_M,
                    MAP_MAX_DEPTH_M,
                    MAP_VOXEL_SIZE_M);
            }

            if (frame_count % 30 == 0)
            {
                std::cout
                    << "[MAP] frame="
                    << frame_count
                    << " tracking="
                    << (tracking_ok ? "OK" : "NOT_OK")
                    << " dense_voxels="
                    << dense_voxel_map.size()
                    << "\n";
            }

            // ------------------------------------------------
            // Depth visualization
            // ------------------------------------------------
            cv::Mat depth_vis;

            /*
             * Only for display.
             * Does NOT modify depth passed to ORB-SLAM3.
             */
            depth_image.convertTo(
                depth_vis,
                CV_8U,
                depth_scale * 255.0 / 5.0);

            cv::applyColorMap(
                depth_vis,
                depth_vis,
                cv::COLORMAP_JET);

            // ------------------------------------------------
            // Add status
            // ------------------------------------------------
            std::string text =
                "frame: " +
                std::to_string(frame_count) +
                "  track: " +
                (tracking_ok ? "OK" : "LOST") +
                "  map: " +
                std::to_string(
                    dense_voxel_map.size());

            cv::putText(
                color_image,
                text,
                cv::Point(20, 30),
                cv::FONT_HERSHEY_SIMPLEX,
                0.7,
                cv::Scalar(0, 255, 0),
                2);

            cv::imshow(
                "D435 RGB",
                color_image);

            cv::imshow(
                "D435 Aligned Depth",
                depth_vis);

            const int key =
                cv::waitKey(1);

            if (key == 'q' ||
                key == 'Q' ||
                key == 27)
            {
                std::cout
                    << "\n[INFO] Exit requested from keyboard.\n";

                break;
            }
        }

        const bool stopped_by_signal =
            exit_requested();

        const int signal_number =
            stopped_by_signal
                ? static_cast<int>(g_exit_signal)
                : 0;

        if (stopped_by_signal)
        {
            std::cout
                << "\n[INFO] Signal "
                << signal_number
                << " received. Performing graceful shutdown.\n";
        }

        cleanup(true);

        std::cout
            << "\n============================================\n"
            << " Finished\n"
            << "============================================\n"
            << "Camera trajectory:\n"
            << camera_trajectory
            << "\n\n"
            << "KeyFrame trajectory:\n"
            << keyframe_trajectory
            << "\n\n"
            << "Dense RGB-D map:\n"
            << dense_map_path
            << "\n\n";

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
