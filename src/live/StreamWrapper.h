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

#ifndef DMVIO_STREAMWRAPPER_H
#define DMVIO_STREAMWRAPPER_H

#include "dso/IOWrapper/Output3DWrapper.h"
#include <condition_variable>
#include <deque>
#include <mutex>
#include <opencv2/core.hpp>
#include <string>
#include <thread>
#include <vector>

namespace dmvio
{

/*
 * Writes what DM-VIO sees to a file descriptor, for live/server.py to pass on to a browser.
 *
 * Each message is: type (1 byte), payload length (uint32), payload. Everything is little-endian.
 *   'S' status      JSON text
 *   'R' reset       empty. Forget the map and the path, DM-VIO has started again.
 *   'K' keyframe    int32 id, uint32 final, float[12] camToWorld (3x4, by row), float[4] fx fy cx cy, then points.
 *                   A point is uint16 u*64, uint16 v*64, float inverse depth, uint8 brightness, 3 bytes padding.
 *                   Replaces what was sent before with the same id.
 *   'F' frame       uint32 id, uint32 state, float[12] camToWorld, float[4] fx fy cx cy, then a JPEG, or nothing.
 *                   State 0: starting, no position yet. 1: tracking. 2: tracking badly.
 *   'J' raw frame   JPEG as it came from the camera
 */
class StreamWrapper : public dso::IOWrap::Output3DWrapper
{
public:
    explicit StreamWrapper(int fd);
    ~StreamWrapper() override;

    // Called by DM-VIO.
    void publishKeyframes(std::vector<dso::FrameHessian*>& frames, bool final, dso::CalibHessian* HCalib) override;
    void publishCamPose(dso::FrameShell* frame, dso::CalibHessian* HCalib) override;
    void reset() override;

    // Called after DM-VIO has finished with a frame. Pass an empty image to send only the pose.
    // Returns the state sent, as described for 'F'.
    int frameDone(int id, const cv::Mat& image);

    void status(const std::string& json);
    void raw(const std::vector<unsigned char>& jpeg);

private:
    struct Message
    {
        char type;
        std::vector<unsigned char> payload;
        cv::Mat image; // Encoded by the writing thread, so that it costs the tracking thread nothing.
    };

    void push(Message&& message);
    void write();

    int fd;
    std::mutex mutex;
    std::condition_variable arrived;
    std::deque<Message> queue;
    size_t imagesQueued = 0;
    bool stopping = false;

    // The pose of the frame DM-VIO is on. Only used by the tracking thread.
    bool havePose = false;
    bool poseGood = false;
    float pose[16] = {};

    std::thread writer;
};

}

#endif
