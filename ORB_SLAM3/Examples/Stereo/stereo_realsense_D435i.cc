/**
* This file is part of ORB-SLAM3
*
* Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
* Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
*
* ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
* License as published by the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
* the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License along with ORB-SLAM3.
* If not, see <http://www.gnu.org/licenses/>.
*/

#include <signal.h>
#include <iomanip>
#include <cmath>
#include <sys/stat.h>
#include <unistd.h>
#include <cerrno>
#include <stdlib.h>
#include <iostream>
#include <algorithm>
#include <fstream>
#include <chrono>
#include <ctime>
#include <sstream>

#include <condition_variable>

#include <opencv2/core/core.hpp>

#include <librealsense2/rs.hpp>
#include "librealsense2/rsutil.h"

#include <System.h>

using namespace std;

static volatile sig_atomic_t stopRequested = 0;

static void exit_loop_handler(int)
{
    stopRequested = 1;
}

static string writeSettings(const string& source, const rs2_intrinsics& left,
                            const rs2_intrinsics& right, float baseline, int fps)
{
    if (!(baseline > 0 && std::isfinite(baseline) && left.fx > 0 && left.fy > 0)
        || left.width != right.width || left.height != right.height
        || left.fx != right.fx || left.fy != right.fy
        || left.ppx != right.ppx || left.ppy != right.ppy)
        throw runtime_error("Expected a rectified stereo pair with shared intrinsics");

    cv::FileStorage config(source, cv::FileStorage::READ);
    if (!config.isOpened() || config["Camera.type"].string() != "Rectified"
        || config["File.version"].string() != "1.0"
        || !config["System.LoadAtlasFromFile"].empty())
        throw runtime_error("Use a rectified v1.0 mapping template without a load path");

    if (mkdir("maps", 0755) != 0 && errno != EEXIST)
        throw runtime_error("Cannot create maps directory");
    // Keep session folder names in China Standard Time even when the container uses UTC.
    if (setenv("TZ", "Asia/Shanghai", 1) != 0)
        throw runtime_error("Cannot set session timezone to Asia/Shanghai");
    tzset();
    time_t now = time(nullptr);
    struct tm local_time;
    if (!localtime_r(&now, &local_time))
        throw runtime_error("Cannot convert session time to local time");
    char folder[80];
    strftime(folder, sizeof(folder), "maps/D435i_%Y%m%d_%H%M%S_XXXXXX", &local_time);
    if (!mkdtemp(folder))
        throw runtime_error("Cannot create a new mapping session");
    string directory(folder);
    if (chmod(folder, 0755) != 0)
        throw runtime_error("Cannot set mapping directory permissions");
    // Deleting output files requires write access to their parent directory.
    if (geteuid() == 0)
    {
        struct stat owner{};
        if (stat(".", &owner) != 0 || lchown(folder, owner.st_uid, owner.st_gid) != 0)
            cerr << "Cannot adjust session directory ownership: " << folder << endl;
    }
    ifstream input(source);
    if (!input)
        throw runtime_error("Cannot read " + source);
    ofstream output;
    output.exceptions(ios::failbit | ios::badbit);
    output.open(directory + "/D435i.yaml");
    output << fixed << setprecision(9);
    string line;
    while (getline(input, line))
    {
        const auto colon = line.find(':');
        const string key = line.substr(0, colon);
        if (key == "Camera1.fx") output << key << ": " << left.fx;
        else if (key == "Camera1.fy") output << key << ": " << left.fy;
        else if (key == "Camera1.cx") output << key << ": " << left.ppx;
        else if (key == "Camera1.cy") output << key << ": " << left.ppy;
        else if (key == "Camera.width") output << key << ": " << left.width;
        else if (key == "Camera.height") output << key << ": " << left.height;
        else if (key == "Camera.fps") output << key << ": " << fps;
        else if (key == "Stereo.b") output << key << ": " << baseline;
        else if (key == "System.SaveAtlasToFile") continue;
        else output << line;
        output << '\n';
    }
    if (input.bad()) throw runtime_error("Failed to read mapping template");
    output << "System.SaveAtlasToFile: \"" << directory << "/map\"\n";
    output.close();
    return directory;
}

int main(int argc, char **argv) {

    const bool localize = argc > 1 && string(argv[1]) == "--localize";
    if (argc == 2 || argc > 4 || (localize && argc != 3)) {
        cerr << endl
             << "Usage: ./stereo_realsense_D435i [path_to_vocabulary path_to_settings [sequence_name]]"
             << endl;
        return 1;
    }

    const string vocabulary = (localize || argc == 1) ? "Vocabulary/ORBvoc.txt" : argv[1];
    const string settings = argc == 1 ? "Examples/Stereo/RealSense_D435i.yaml" : argv[2];
    string file_name;

    if (argc == 4) {
        file_name = string(argv[argc - 1]);
    }

    struct sigaction sigIntHandler;

    sigIntHandler.sa_handler = exit_loop_handler;
    sigemptyset(&sigIntHandler.sa_mask);
    sigIntHandler.sa_flags = 0;

    sigaction(SIGINT, &sigIntHandler, NULL);
    sigaction(SIGTERM, &sigIntHandler, NULL);

    // Desktop Docker runs without GPU passthrough or a desktop session.
#if defined(__x86_64__)
    if (access("/.dockerenv", F_OK) == 0)
    {
        setenv("LIBGL_ALWAYS_SOFTWARE", "1", 0);
        setenv("PANGOLIN_WINDOW_URI", "x11:[sample_buffers=0,samples=0]//", 0);
        setenv("NO_AT_BRIDGE", "1", 0);
        if (!getenv("XDG_RUNTIME_DIR"))
        {
            const string path = "/run/user/" + to_string(getuid());
            mkdir("/run/user", 0755);
            mkdir(path.c_str(), 0700);
            struct stat info{};
            if (lstat(path.c_str(), &info) == 0 && S_ISDIR(info.st_mode)
                && info.st_uid == getuid() && (info.st_mode & 0777) == 0700)
                setenv("XDG_RUNTIME_DIR", path.c_str(), 0);
        }
    }
#endif

    rs2::context ctx;
    auto devices = ctx.query_devices();
    if (devices.size() == 0)
    {
        cerr << "No RealSense device connected" << endl;
        return 1;
    }
    auto device = devices[0];
    auto sensor = device.first<rs2::depth_sensor>();
    sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1);
    sensor.set_option(RS2_OPTION_EMITTER_ENABLED, 0);
    if (sensor.supports(RS2_OPTION_AUTO_EXPOSURE_LIMIT))
    {
        try
        {
            sensor.set_option(RS2_OPTION_AUTO_EXPOSURE_LIMIT, 5000);
        }
        catch (const rs2::error& error)
        {
            cerr << "Using camera default exposure limit: " << error.what() << endl;
        }
    }

    // Declare RealSense pipeline, encapsulating the actual device and sensors
    rs2::pipeline pipe;
    // Create a configuration for configuring the pipeline with a non default profile
    rs2::config cfg;
    cfg.enable_device(device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER));
    cfg.enable_stream(RS2_STREAM_INFRARED, 1, 640, 480, RS2_FORMAT_Y8, 30);
    cfg.enable_stream(RS2_STREAM_INFRARED, 2, 640, 480, RS2_FORMAT_Y8, 30);

    // IMU callback
    std::mutex imu_mutex;
    std::condition_variable cond_image_rec;

    cv::Mat imCV, imRightCV;

    double timestamp_image = -1.0;
    bool image_ready = false;
    int count_im_buffer = 0; // count dropped frames

    auto imu_callback = [&](const rs2::frame& frame)
    {
        std::unique_lock<std::mutex> lock(imu_mutex);

        if(rs2::frameset fs = frame.as<rs2::frameset>())
        {
            count_im_buffer++;

            double new_timestamp_image = fs.get_timestamp()*1e-3;
            if(abs(timestamp_image-new_timestamp_image)<0.001){
                // cout << "Two frames with the same timeStamp!!!\n";
                count_im_buffer--;
                return;
            }

            rs2::video_frame ir_frameL = fs.get_infrared_frame(1);
            rs2::video_frame ir_frameR = fs.get_infrared_frame(2);

            imCV = cv::Mat(ir_frameL.get_height(), ir_frameL.get_width(), CV_8U,
                           (void*)ir_frameL.get_data(), ir_frameL.get_stride_in_bytes()).clone();
            imRightCV = cv::Mat(ir_frameR.get_height(), ir_frameR.get_width(), CV_8U,
                                (void*)ir_frameR.get_data(), ir_frameR.get_stride_in_bytes()).clone();

            timestamp_image = fs.get_timestamp()*1e-3;
            image_ready = true;

            lock.unlock();
            cond_image_rec.notify_all();
        }
    };

    rs2::pipeline_profile pipe_profile = pipe.start(cfg, imu_callback);

    rs2::stream_profile cam_left = pipe_profile.get_stream(RS2_STREAM_INFRARED, 1);
    rs2::stream_profile cam_right = pipe_profile.get_stream(RS2_STREAM_INFRARED, 2);

    const auto extrinsics = cam_right.get_extrinsics_to(cam_left);
    const auto& tlr = extrinsics.translation;
    rs2_intrinsics intrinsics_left = cam_left.as<rs2::video_stream_profile>().get_intrinsics();
    rs2_intrinsics intrinsics_right = cam_right.as<rs2::video_stream_profile>().get_intrinsics();
    cout << "D435i IR stereo: " << intrinsics_left.width << "x" << intrinsics_left.height
         << " @ " << cam_left.fps() << " FPS, baseline " << std::abs(tlr[0]) << " m" << endl;


    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    string directory;
    try
    {
        if (localize) {
            directory = argv[2];
            cv::FileStorage saved(directory + "/D435i.yaml", cv::FileStorage::READ);
            if (!saved.isOpened() || saved["Camera.type"].string() != "Rectified"
                || saved["File.version"].string() != "1.0"
                || int(saved["Camera.width"]) != intrinsics_left.width
                || int(saved["Camera.height"]) != intrinsics_left.height)
                throw runtime_error("Incompatible stereo map settings");
            if (abs(double(saved["Camera1.fx"]) - intrinsics_left.fx) > 0.01 ||
                abs(double(saved["Camera1.fy"]) - intrinsics_left.fy) > 0.01 ||
                abs(double(saved["Camera1.cx"]) - intrinsics_left.ppx) > 0.01 ||
                abs(double(saved["Camera1.cy"]) - intrinsics_left.ppy) > 0.01 ||
                abs(double(saved["Stereo.b"]) - std::abs(tlr[0])) > 0.00001)
                throw runtime_error("Camera calibration differs from saved map");
        } else
            directory = writeSettings(settings, intrinsics_left, intrinsics_right,
                                  std::abs(tlr[0]), cam_left.fps());
    }
    catch (const std::exception& error)
    {
        pipe.stop();
        cerr << error.what() << endl;
        return 1;
    }
    cout << (localize ? "Localizing in: " : "Session: ") << directory << endl;
    ORB_SLAM3::System SLAM(vocabulary, directory + "/D435i.yaml",
                           ORB_SLAM3::System::STEREO, true, 0, file_name, localize ? directory + "/map" : "");
    SLAM.stopOnTrackingThread = true;
    float imageScale = SLAM.GetImageScale();

    int previousState = -1;
    double timestamp;
    cv::Mat im, imRight;

    double t_resize = 0.f;
    double t_track = 0.f;

    while (!stopRequested && !SLAM.viewerRequestedStop && !SLAM.isShutDown())
    {
        std::vector<rs2_vector> vGyro;
        std::vector<double> vGyro_times;
        std::vector<rs2_vector> vAccel;
        std::vector<double> vAccel_times;

        {
            std::unique_lock<std::mutex> lk(imu_mutex);
            if (!cond_image_rec.wait_for(lk, chrono::milliseconds(100),
                                        [&] { return image_ready; }))
                continue;

#ifdef COMPILEDWITHC11
            std::chrono::steady_clock::time_point time_Start_Process = std::chrono::steady_clock::now();
#else
            std::chrono::monotonic_clock::time_point time_Start_Process = std::chrono::monotonic_clock::now();
#endif

            if(count_im_buffer>1)
                cout << count_im_buffer -1 << " dropped frs\n";
            count_im_buffer = 0;

            timestamp = timestamp_image;
            im = imCV;
            imRight = imRightCV;

            image_ready = false;
        }

        if(imageScale != 1.f)
        {
#ifdef REGISTER_TIMES
    #ifdef COMPILEDWITHC11
            std::chrono::steady_clock::time_point t_Start_Resize = std::chrono::steady_clock::now();
    #else
            std::chrono::monotonic_clock::time_point t_Start_Resize = std::chrono::monotonic_clock::now();
    #endif
#endif
            int width = im.cols * imageScale;
            int height = im.rows * imageScale;
            cv::resize(im, im, cv::Size(width, height));
            cv::resize(imRight, imRight, cv::Size(width, height));

#ifdef REGISTER_TIMES
    #ifdef COMPILEDWITHC11
            std::chrono::steady_clock::time_point t_End_Resize = std::chrono::steady_clock::now();
    #else
            std::chrono::monotonic_clock::time_point t_End_Resize = std::chrono::monotonic_clock::now();
    #endif
            t_resize = std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t_End_Resize - t_Start_Resize).count();
            SLAM.InsertResizeTime(t_resize);
#endif
        }

#ifdef REGISTER_TIMES
    #ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t_Start_Track = std::chrono::steady_clock::now();
    #else
        std::chrono::monotonic_clock::time_point t_Start_Track = std::chrono::monotonic_clock::now();
    #endif
#endif
        // Stereo images are already rectified.
        SLAM.TrackStereo(im, imRight, timestamp);
        if (localize) {
            const int state = SLAM.GetTrackingState();
            if (state != previousState)
                cout << (state == ORB_SLAM3::Tracking::OK ? "Tracking fixed map" : "Searching saved map...") << endl;
            previousState = state;
        }
#ifdef REGISTER_TIMES
    #ifdef COMPILEDWITHC11
        std::chrono::steady_clock::time_point t_End_Track = std::chrono::steady_clock::now();
    #else
        std::chrono::monotonic_clock::time_point t_End_Track = std::chrono::monotonic_clock::now();
    #endif
        t_track = t_resize + std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(t_End_Track - t_Start_Track).count();
        SLAM.InsertTrackTime(t_track);
#endif
    }
    pipe.stop();
    try
    {
        SLAM.Shutdown();
        if (localize) {
            cout << "Localization stopped." << endl;
            return 0;
        }
        SLAM.SaveTrajectoryEuRoC(directory + "/CameraTrajectory.txt");
        SLAM.SaveKeyFrameTrajectoryEuRoC(directory + "/KeyFrameTrajectory.txt");
    }
    catch (const std::exception& error)
    {
        cerr << "Save failed: " << error.what() << endl;
        return 1;
    }
    cout << "Atlas saved: " << directory << "/map.osa" << endl;
    cout << "System shutdown!\n";
}