/**
* This file is part of normallaw's fork of DM-VIO.
*
* DM-VIO is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* DM-VIO is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with DM-VIO. If not, see <http://www.gnu.org/licenses/>.
*/

// DM-VIO on a live camera, without a window: the result goes to live/server.py, which shows it in a browser.
// Camera only for now. It never talks to the flight controller.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <deque>
#include <iostream>
#include <locale.h>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "FullSystem/FullSystem.h"
#include "dso/util/Undistort.h"
#include "dso/util/globalCalib.h"
#include "dso/util/settings.h"
#include "live/CameraSource.h"
#include "live/DepthFeed.h"
#include "live/StreamWrapper.h"
#include "util/MainSettings.h"
#include "util/SettingsUtil.h"

using namespace dso;

namespace
{

std::atomic<bool> restartRequested{false};

using Frame = std::unique_ptr<ImageAndExposure>;

// Between the camera thread and tracking.
//
// Starting up is the slowest part of DSO, and the part that minds gaps most, so nothing is dropped then and the queue
// grows. Afterwards every second frame is dropped until it has caught up. Going straight to the newest frame would be
// a jump that it can lose track over.
class FrameQueue
{
public:
    void push(Frame&& frame)
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            if(held) return;
            frames.push_back(std::move(frame));
            if(frames.size() > 60)
            {
                frames.pop_front();
                ++dropped;
            }
        }
        arrived.notify_one();
    }

    // False once the camera has stopped and everything it sent has been used.
    bool pop(Frame& frame, bool starting)
    {
        std::unique_lock<std::mutex> lock(mutex);
        arrived.wait(lock, [this] { return ended || !frames.empty(); });
        if(frames.empty()) return false;
        if(!starting && frames.size() > 2)
        {
            frames.pop_front();
            ++dropped;
        }
        frame = std::move(frames.front());
        frames.pop_front();
        return true;
    }

    void end()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            ended = true;
        }
        arrived.notify_one();
    }

    // Forget what is waiting, and take nothing new until release(). For starting again: the first picture is what the
    // next ones are compared with, so it has to have the new exposure, and no gap after it.
    void hold()
    {
        std::lock_guard<std::mutex> lock(mutex);
        frames.clear();
        held = true;
    }

    void release()
    {
        std::lock_guard<std::mutex> lock(mutex);
        held = false;
    }

    std::atomic<int> dropped{0};

private:
    std::mutex mutex;
    std::condition_variable arrived;
    std::deque<Frame> frames;
    bool ended = false, held = false;
};

// Thins the camera's frames down to the rate wanted. The camera has no slow mode of its own.
class Pacer
{
public:
    explicit Pacer(double fps) : interval(1.0 / fps) {}

    bool wanted(double timestamp)
    {
        if(timestamp < due - 0.25 * interval) return false;
        due = timestamp > due + interval ? timestamp + interval : due + interval;
        return true;
    }

private:
    double interval;
    double due = -1e18;
};

double seconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}

int main(int argc, char** argv)
{
    setlocale(LC_ALL, "C");
    setvbuf(stdout, nullptr, _IOLBF, 0);

    std::string camera, files, tsFile;
    int cameraWidth = 1280, cameraHeight = 800, start = 0, outFd = 1;
    double cameraFps = 100, fps = 20, exposureMs = 0;
    int depthFd = -1;
    bool rawOnly = false, depthStart = false, depthPoints = false;

    dmvio::MainSettings mainSettings;
    dmvio::IMUCalibration imuCalibration;
    dmvio::IMUSettings imuSettings;
    dmvio::SettingsUtil settings;
    imuSettings.registerArgs(settings);
    imuCalibration.registerArgs(settings);
    // The first picture is what the others are compared with until there is depth. If the camera was covered or sat
    // still, take a new one. DM-VIO's default is to wait for ever.
    imuSettings.maxTimeBetweenInitFrames = 3;
    mainSettings.registerArgs(settings);
    settings.registerArg("camera", camera);
    settings.registerArg("cameraWidth", cameraWidth);
    settings.registerArg("cameraHeight", cameraHeight);
    settings.registerArg("cameraFps", cameraFps);
    settings.registerArg("files", files); // Instead of a camera: a folder of images, for testing.
    settings.registerArg("tsFile", tsFile);
    settings.registerArg("start", start);
    settings.registerArg("fps", fps);
    settings.registerArg("exposureMs", exposureMs); // 0 chooses it from the picture.
    settings.registerArg("outFd", outFd);           // Where the messages in StreamWrapper.h go.
    settings.registerArg("depthFd", depthFd);       // Where guesses at the depth come from, see DepthFeed.h.
    settings.registerArg("depthStart", depthStart);   // Use them for starting.
    settings.registerArg("depthPoints", depthPoints); // Use them for new points.
    settings.registerArg("depthRange", setting_depthGuessRange);
    settings.registerArg("rawOnly", rawOnly);       // Only pass on the camera's pictures, for calibrating.
    mainSettings.parseArguments(argc, argv, settings);
    disableAllDisplay = true;
    setting_useIMU = false;
    setting_logStuff = false;

    std::signal(SIGUSR1, [](int) { restartRequested = true; });
    std::signal(SIGPIPE, SIG_IGN);

    std::unique_ptr<dmvio::CameraSource> source;
    std::unique_ptr<Undistort> undistort;
    try
    {
        if(!files.empty()) source.reset(new dmvio::FolderSource(files, tsFile, cameraFps, start));
        else source.reset(new dmvio::V4L2Camera(camera, cameraWidth, cameraHeight, cameraFps, exposureMs));
        source->lockExposure();
    } catch(const std::exception& e)
    {
        std::cerr << "ERROR: " << e.what() << std::endl;
        return 2;
    }

    dmvio::StreamWrapper stream(outFd);

    if(rawOnly)
    {
        Pacer pacer(fps);
        dmvio::RawFrame raw;
        try
        {
            while(source->next(raw))
                if(pacer.wanted(raw.timestamp)) stream.raw(raw.bytes);
        } catch(const std::exception& e)
        {
            std::cerr << "ERROR: " << e.what() << std::endl;
            return 2;
        }
        return 0;
    }

    undistort.reset(Undistort::getUndistorterForFile(mainSettings.calib, mainSettings.gammaCalib,
                                                     mainSettings.vignette));
    if(!undistort)
    {
        std::cerr << "ERROR: cannot read the lens calibration " << mainSettings.calib << std::endl;
        return 2;
    }
    const int inWidth = undistort->getOriginalSize()[0], inHeight = undistort->getOriginalSize()[1];
    setGlobalCalib(undistort->getSize()[0], undistort->getSize()[1], undistort->getK().cast<float>());

    std::unique_ptr<dmvio::DepthFeed> depth;
    if(depthFd >= 0 && !rawOnly && (depthStart || depthPoints)) depth.reset(new dmvio::DepthFeed(depthFd));

    FrameQueue queue;
    std::atomic<bool> cameraFailed{false}, relevel{false};

    std::thread capture([&]
    {
        Pacer pacer(fps);
        dmvio::RawFrame raw;
        // A JPEG decodes straight to half size for less work than full size, and with less noise.
        int decode = cv::IMREAD_GRAYSCALE;
        try
        {
            while(source->next(raw))
            {
                if(relevel.exchange(false))
                {
                    source->lockExposure();
                    queue.release();
                    continue;
                }
                if(!pacer.wanted(raw.timestamp)) continue;
                cv::Mat image = cv::imdecode(raw.bytes, decode);
                if(image.empty()) continue; // A damaged frame. There is another one in 10 ms.
                if(image.cols == 2 * inWidth && image.rows == 2 * inHeight)
                {
                    decode = cv::IMREAD_REDUCED_GRAYSCALE_2;
                    image = cv::imdecode(raw.bytes, decode);
                }
                if(image.cols != inWidth || image.rows != inHeight)
                    throw std::runtime_error("the lens calibration is for another picture size");
                MinimalImageB view(inWidth, inHeight, image.data);
                queue.push(Frame(undistort->undistort<unsigned char>(&view, 1.0f, raw.timestamp)));
            }
        } catch(const std::exception& e)
        {
            std::cerr << "ERROR: " << e.what() << std::endl;
            cameraFailed = true;
        }
        queue.end();
    });

    auto newSystem = [&]
    {
        std::unique_ptr<FullSystem> s(new FullSystem(false, imuCalibration, imuSettings));
        s->setGammaFunction(undistort->photometricUndist->getG());
        s->outputWrapper.push_back(&stream);
        return s;
    };
    auto system = newSystem();
    stream.reset(); // Clears whatever a page still shows from an earlier run.

    Frame frame;
    double badSince = -1, reportAt = seconds() + 1, trackSum = 0, trackMax = 0;
    int id = 0, frames = 0, state = 0;
    bool unaided = false; // Starting without depth, because there was none yet.
    while(queue.pop(frame, state == 0))
    {
        cv::Mat picture;
        // Not with an IMU: it finds out which way is down during the longer start.
        const bool starting = depth && depthStart && !setting_useIMU && system->needsFirstFrame();
        const bool first = starting && depth->alive();
        if(starting) unaided = !first;
        if(id % 2 == 0 || first)
            cv::Mat(frame->h, frame->w, CV_32F, frame->image).convertTo(picture, CV_8U);
        if(first)
        {
            // Everything until there is a map depends on this one picture, so its depth is worth a short wait. The
            // next pictures wait in the queue.
            state = stream.frameDone(id, picture);
            system->setDepthGuess(depth->waitFor(id, 0.5));
        }else if(depth && depthPoints)
            system->setDepthGuess(depth->newest());

        const double began = seconds();
        system->addActiveFrame(frame.get(), id, nullptr, nullptr);
        const double took = seconds() - began;
        trackSum += took;
        trackMax = std::max(trackMax, took);
        ++frames;

        if(!first) state = stream.frameDone(id, picture);
        ++id;

        // DSO only says it is lost when the numbers break. Long before that it can be guessing, for example when
        // something covers the lens, and it does not find its place again by itself.
        const double now = frame->timestamp;
        if(state != 2) badSince = -1;
        else if(badSince < 0) badSince = now;
        const bool guessing = badSince >= 0 && now - badSince > 1.0;

        const bool asked = restartRequested.exchange(false);
        const bool aid = unaided && state == 0 && depth->alive();
        if(system->isLost || system->initFailed || setting_fullResetRequested || guessing || asked || aid)
        {
            printf("RESTART: %s\n", asked ? "asked to" : aid ? "depth has come" : state == 0 || system->initFailed ? "could not start" : "lost tracking");
            system.reset();
            setting_fullResetRequested = false;
            stream.reset();
            system = newSystem();
            badSince = -1;
            state = 0;
            // The light may have changed, and that may be why it was lost.
            queue.hold();
            relevel = true;
        }

        if(seconds() >= reportAt)
        {
            const double span = seconds() - reportAt + 1;
            std::ostringstream s;
            s << "{\"fps\":" << frames / span << ",\"trackMs\":" << trackSum / frames * 1000 << ",\"trackMaxMs\":"
              << trackMax * 1000 << ",\"dropped\":" << queue.dropped << ",\"exposure\":\"" << source->exposure()
              << "\",\"width\":" << wG[0] << ",\"height\":" << hG[0] << "}";
            stream.status(s.str());
            reportAt = seconds() + 1;
            trackSum = trackMax = 0;
            frames = 0;
        }
    }
    capture.join();
    system.reset();
    return cameraFailed ? 2 : 0;
}
