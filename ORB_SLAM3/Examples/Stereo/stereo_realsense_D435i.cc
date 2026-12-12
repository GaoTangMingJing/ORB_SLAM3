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
    time_t now = time(nullptr);
    char folder[80];
    strftime(folder, sizeof(folder), "maps/D435i_%Y%m%d_%H%M%S_XXXXXX", localtime(&now));
    if (!mkdtemp(folder))
        throw runtime_error("Cannot create a new mapping session");
    string directory(folder);
    if (chmod(folder, 0755) != 0)
        throw runtime_error("Cannot set mapping directory permissions");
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

    if (argc < 3 || argc > 4) {
        cerr << endl
             << "Usage: ./stereo_realsense_D435i path_to_vocabulary path_to_settings (trajectory_file_name)"
             << endl;
        return 1;
    }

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
    const auto& Rlr = extrinsics.rotation;
    const auto& tlr = extrinsics.translation;
    std::cout << "Tlr  = " << std::endl;
    for(int i = 0; i<3; i++){
        for(int j = 0; j<3; j++)
            std::cout << Rlr[i*3 + j] << ", ";
        std::cout << tlr[i] << "\n";
    }



    rs2_intrinsics intrinsics_left = cam_left.as<rs2::video_stream_profile>().get_intrinsics();
    cout << "Left camera: \n";
    std::cout << " fx = " << intrinsics_left.fx << std::endl;
    std::cout << " fy = " << intrinsics_left.fy << std::endl;
    std::cout << " cx = " << intrinsics_left.ppx << std::endl;
    std::cout << " cy = " << intrinsics_left.ppy << std::endl;
    std::cout << " height = " << intrinsics_left.height << std::endl;
    std::cout << " width = " << intrinsics_left.width << std::endl;
    std::cout << " Coeff = " << intrinsics_left.coeffs[0] << ", " << intrinsics_left.coeffs[1] << ", " <<
        intrinsics_left.coeffs[2] << ", " << intrinsics_left.coeffs[3] << ", " << intrinsics_left.coeffs[4] << ", " << std::endl;
    std::cout << " Model = " << intrinsics_left.model << std::endl;

    rs2_intrinsics intrinsics_right = cam_right.as<rs2::video_stream_profile>().get_intrinsics();
    cout << "Right camera: \n";
    std::cout << " fx = " << intrinsics_right.fx << std::endl;
    std::cout << " fy = " << intrinsics_right.fy << std::endl;
    std::cout << " cx = " << intrinsics_right.ppx << std::endl;
    std::cout << " cy = " << intrinsics_right.ppy << std::endl;
    std::cout << " height = " << intrinsics_right.height << std::endl;
    std::cout << " width = " << intrinsics_right.width << std::endl;
    std::cout << " Coeff = " << intrinsics_right.coeffs[0] << ", " << intrinsics_right.coeffs[1] << ", " <<
        intrinsics_right.coeffs[2] << ", " << intrinsics_right.coeffs[3] << ", " << intrinsics_right.coeffs[4] << ", " << std::endl;
    std::cout << " Model = " << intrinsics_right.model << std::endl;


    // Create SLAM system. It initializes all system threads and gets ready to process frames.
    string directory;
    try
    {
        directory = writeSettings(argv[2], intrinsics_left, intrinsics_right,
                                  std::abs(tlr[0]), cam_left.fps());
    }
    catch (const std::exception& error)
    {
        pipe.stop();
        cerr << error.what() << endl;
        return 1;
    }
    cout << "Session: " << directory << endl;
    ORB_SLAM3::System SLAM(argv[1], directory + "/D435i.yaml",
                           ORB_SLAM3::System::STEREO, true, 0, file_name);
    SLAM.stopOnTrackingThread = true;
    float imageScale = SLAM.GetImageScale();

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