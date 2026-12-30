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

#include "StreamWrapper.h"

#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <opencv2/imgcodecs.hpp>
#include <unistd.h>

#include "FullSystem/HessianBlocks.h"
#include "GTSAMIntegration/PoseTransformationIMU.h"
#include "util/FrameShell.h"
#include "util/settings.h"

using namespace dmvio;

namespace
{

template<typename T> void append(std::vector<unsigned char>& out, const T& value)
{
    const size_t at = out.size();
    out.resize(at + sizeof(T));
    memcpy(out.data() + at, &value, sizeof(T));
}

void fillPose(float* out, const dso::SE3& camToWorld, const dso::SO3& world, dso::CalibHessian* calib)
{
    const Eigen::Matrix<double, 3, 4> m = world.matrix() * camToWorld.matrix3x4();
    for(int r = 0; r < 3; ++r)
        for(int c = 0; c < 4; ++c)
            out[r * 4 + c] = (float) m(r, c);
    out[12] = calib->fxl();
    out[13] = calib->fyl();
    out[14] = calib->cxl();
    out[15] = calib->cyl();
}

void appendPoints(std::vector<unsigned char>& out, const std::vector<dso::PointHessian*>& points)
{
    for(const dso::PointHessian* p : points)
    {
        // The same limits as DM-VIO's own viewer: leave out points whose depth is still a guess.
        if(!(p->idepth_scaled > 0)) continue;
        const float depth = 1.0f / p->idepth_scaled;
        const float variance = 1.0f / (p->idepth_hessian + 0.01f);
        if(variance > 0.001f || variance * depth * depth * depth * depth > 0.001f) continue;
        if(p->maxRelBaseline < 0.1f) continue;
        append(out, (uint16_t) (p->u * 64));
        append(out, (uint16_t) (p->v * 64));
        append(out, (float) p->idepth_scaled);
        append(out, (uint32_t) std::max(0.0f, std::min(255.0f, p->color[0]))); // brightness, then padding
    }
}

}

StreamWrapper::StreamWrapper(int fd) : fd(fd), writer(&StreamWrapper::write, this) {}

StreamWrapper::~StreamWrapper()
{
    {
        std::lock_guard<std::mutex> lock(mutex);
        stopping = true;
    }
    arrived.notify_all();
    writer.join();
}

void StreamWrapper::publishKeyframes(std::vector<dso::FrameHessian*>& frames, bool final, dso::CalibHessian* HCalib)
{
    for(dso::FrameHessian* frame : frames)
    {
        Message m;
        m.type = 'K';
        append(m.payload, (int32_t) frame->shell->id);
        append(m.payload, (uint32_t) final);
        float values[16];
        fillPose(values, frame->PRE_camToWorld, toWorld(frame->PRE_camToWorld), HCalib);
        append(m.payload, values);
        appendPoints(m.payload, frame->pointHessians);
        appendPoints(m.payload, frame->pointHessiansMarginalized);
        push(std::move(m));
    }
}

void StreamWrapper::publishCamPose(dso::FrameShell* frame, dso::CalibHessian* HCalib)
{
    fillPose(pose, frame->camToWorld, toWorld(frame->camToWorld), HCalib);
    poseGood = frame->trackingWasGood;
    havePose = true;
}

void StreamWrapper::publishTransformDSOToIMU(const TransformDSOToIMU& transform)
{
    scale = transform.getScale();
}

void StreamWrapper::publishSystemStatus(SystemStatus status)
{
    inertial = status == VISUAL_INERTIAL;
}

dso::SO3 StreamWrapper::toWorld(const dso::SE3& camToWorld)
{
    // Called by both of DM-VIO's threads.
    std::lock_guard<std::mutex> lock(worldMutex);
    if(!haveWorld && dso::setting_useIMU)
    {
        // Turn z up into y down, with the first camera looking along z. Looking straight up or down any heading does.
        Eigen::Vector3d ahead = camToWorld.rotationMatrix().col(2);
        ahead.z() = 0;
        if(ahead.norm() < 1e-3) ahead = Eigen::Vector3d::UnitX();
        ahead.normalize();
        const Eigen::Vector3d down = -Eigen::Vector3d::UnitZ();
        Eigen::Matrix3d m;
        m.row(0) = down.cross(ahead).transpose();
        m.row(1) = down.transpose();
        m.row(2) = ahead.transpose();
        world = dso::SO3(Eigen::Quaterniond(m).normalized());
    }
    haveWorld = true;
    return world;
}

void StreamWrapper::reset()
{
    havePose = false;
    inertial = false;
    scale = 0;
    {
        std::lock_guard<std::mutex> lock(worldMutex);
        haveWorld = false;
        world = dso::SO3();
    }
    Message m;
    m.type = 'R';
    push(std::move(m));
}

int StreamWrapper::frameDone(int id, const cv::Mat& image)
{
    const uint32_t state = !havePose ? 0 : poseGood ? 1 : 2;
    Message m;
    m.type = 'F';
    append(m.payload, (uint32_t) id);
    append(m.payload, state);
    append(m.payload, pose);
    m.image = image;
    push(std::move(m));
    return state;
}

void StreamWrapper::status(const std::string& json)
{
    Message m;
    m.type = 'S';
    m.payload.assign(json.begin(), json.end());
    push(std::move(m));
}

void StreamWrapper::raw(double timestamp, const std::vector<unsigned char>& jpeg)
{
    Message m;
    m.type = 'J';
    append(m.payload, timestamp);
    m.payload.insert(m.payload.end(), jpeg.begin(), jpeg.end());
    push(std::move(m));
}

void StreamWrapper::push(Message&& message)
{
    {
        std::lock_guard<std::mutex> lock(mutex);
        const bool picture = !message.image.empty() || message.type == 'J';
        if(picture && imagesQueued >= 3)
        {
            // Whoever reads this is slow. Leave out the picture and keep the rest.
            if(message.type == 'J') return;
            message.image.release();
        }else if(picture)
        {
            ++imagesQueued;
        }
        queue.push_back(std::move(message));
    }
    arrived.notify_one();
}

void StreamWrapper::write()
{
    while(true)
    {
        Message m;
        {
            std::unique_lock<std::mutex> lock(mutex);
            arrived.wait(lock, [this] { return stopping || !queue.empty(); });
            if(queue.empty()) return;
            m = std::move(queue.front());
            queue.pop_front();
            if(!m.image.empty() || m.type == 'J') --imagesQueued;
        }
        if(!m.image.empty())
        {
            std::vector<unsigned char> jpeg;
            cv::imencode(".jpg", m.image, jpeg, {cv::IMWRITE_JPEG_QUALITY, 75});
            m.payload.insert(m.payload.end(), jpeg.begin(), jpeg.end());
        }
        std::vector<unsigned char> bytes;
        bytes.reserve(m.payload.size() + 5);
        append(bytes, m.type);
        append(bytes, (uint32_t) m.payload.size());
        bytes.insert(bytes.end(), m.payload.begin(), m.payload.end());
        for(size_t done = 0; done < bytes.size();)
        {
            const ssize_t n = ::write(fd, bytes.data() + done, bytes.size() - done);
            if(n < 0 && errno == EINTR) continue;
            if(n <= 0) _exit(0); // The server has gone, so there is nobody to run for.
            done += n;
        }
    }
}
