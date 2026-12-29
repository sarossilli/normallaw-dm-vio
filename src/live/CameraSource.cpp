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

#include "CameraSource.h"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>

#include <boost/filesystem.hpp>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

using namespace dmvio;

namespace
{

// 8.3 ms is one flicker of lamps on 60 Hz mains, so at this exposure they look steady. It is also short enough for
// 100 fps, and for moving the camera by hand without much blur.
const int LONGEST_EXPOSURE = 83;
const double TARGET_BRIGHTNESS = 110;

int retry(int fd, unsigned long request, void* arg)
{
    int r;
    do r = ioctl(fd, request, arg); while(r == -1 && errno == EINTR);
    return r;
}

[[noreturn]] void fail(const std::string& what)
{
    throw std::runtime_error(what + ": " + strerror(errno));
}

double monotonic()
{
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

int clamp(int v, int lo, int hi) { return std::max(lo, std::min(hi, v)); }

}

V4L2Camera::V4L2Camera(const std::string& device, int width, int height, double fps, double exposureMs)
        : fixedExposureMs(exposureMs)
{
    fd = open(device.c_str(), O_RDWR | O_NONBLOCK);
    if(fd < 0) fail("cannot open the camera " + device);
    try
    {
        v4l2_format format{};
        format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        format.fmt.pix.width = width;
        format.fmt.pix.height = height;
        format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        format.fmt.pix.field = V4L2_FIELD_ANY;
        if(retry(fd, VIDIOC_S_FMT, &format) < 0) fail("cannot set the camera's picture format");
        // The driver gives the nearest mode it has, instead of an error.
        if(format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG || (int) format.fmt.pix.width != width ||
           (int) format.fmt.pix.height != height)
        {
            std::ostringstream s;
            s << "the camera has no MJPG mode at " << width << "x" << height;
            throw std::runtime_error(s.str());
        }

        v4l2_streamparm parm{};
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1000;
        parm.parm.capture.timeperframe.denominator = (unsigned) std::lround(fps * 1000);
        if(retry(fd, VIDIOC_S_PARM, &parm) < 0) fail("cannot set the camera's frame rate");

        v4l2_requestbuffers request{};
        request.count = 8;
        request.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        request.memory = V4L2_MEMORY_MMAP;
        if(retry(fd, VIDIOC_REQBUFS, &request) < 0) fail("cannot get camera buffers");
        for(unsigned i = 0; i < request.count; ++i)
        {
            v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            b.index = i;
            if(retry(fd, VIDIOC_QUERYBUF, &b) < 0) fail("cannot get a camera buffer");
            Buffer buffer;
            buffer.length = b.length;
            buffer.start = mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            if(buffer.start == MAP_FAILED) fail("cannot map a camera buffer");
            buffers.push_back(buffer);
            if(retry(fd, VIDIOC_QBUF, &b) < 0) fail("cannot queue a camera buffer");
        }

        v4l2_queryctrl query{};
        query.id = V4L2_CID_EXPOSURE_ABSOLUTE;
        if(retry(fd, VIDIOC_QUERYCTRL, &query) == 0)
        {
            exposureMin = std::max(1, query.minimum);
            exposureMax = query.maximum;
        }
        query = {};
        query.id = V4L2_CID_GAIN;
        if(retry(fd, VIDIOC_QUERYCTRL, &query) == 0)
        {
            gainMin = query.minimum;
            gainMax = query.maximum;
        }

        int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if(retry(fd, VIDIOC_STREAMON, &type) < 0) fail("cannot start the camera");
    } catch(...)
    {
        cleanup();
        throw;
    }
}

V4L2Camera::~V4L2Camera() { cleanup(); }

void V4L2Camera::cleanup()
{
    if(fd < 0) return;
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    retry(fd, VIDIOC_STREAMOFF, &type);
    for(Buffer& b : buffers) munmap(b.start, b.length);
    buffers.clear();
    close(fd);
    fd = -1;
}

void V4L2Camera::grab(RawFrame& frame)
{
    const double deadline = monotonic() + 3.0;
    while(true)
    {
        pollfd p{fd, POLLIN, 0};
        int r = poll(&p, 1, 500);
        if(r < 0 && errno != EINTR) fail("waiting for the camera");
        if(r > 0 && (p.revents & (POLLERR | POLLHUP | POLLNVAL)))
            throw std::runtime_error("the camera was unplugged or stopped");
        if(r > 0)
        {
            v4l2_buffer b{};
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            if(retry(fd, VIDIOC_DQBUF, &b) == 0)
            {
                const bool good = !(b.flags & V4L2_BUF_FLAG_ERROR) && b.bytesused > 0;
                if(good)
                {
                    auto* data = (const unsigned char*) buffers[b.index].start;
                    frame.bytes.assign(data, data + b.bytesused);
                    frame.timestamp = b.timestamp.tv_sec + b.timestamp.tv_usec * 1e-6;
                }
                if(retry(fd, VIDIOC_QBUF, &b) < 0) fail("returning a camera buffer");
                if(good) return;
            }else if(errno != EAGAIN)
            {
                fail("reading from the camera");
            }
        }
        if(monotonic() > deadline) throw std::runtime_error("the camera sent no picture for 3 seconds");
    }
}

bool V4L2Camera::next(RawFrame& frame)
{
    grab(frame);
    return true;
}

bool V4L2Camera::setControl(unsigned id, int value)
{
    v4l2_control c{};
    c.id = id;
    c.value = value;
    return retry(fd, VIDIOC_S_CTRL, &c) == 0;
}

double V4L2Camera::meanBrightness()
{
    // A new exposure takes a few frames to show.
    RawFrame frame;
    for(int i = 0; i < 8; ++i) grab(frame);
    cv::Mat small = cv::imdecode(frame.bytes, cv::IMREAD_REDUCED_GRAYSCALE_8);
    return small.empty() ? -1 : cv::mean(small)[0];
}

void V4L2Camera::lockExposure()
{
    // Automatic exposure changes the brightness between frames, which DSO would have to tell apart from motion.
    setControl(V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0);
    if(exposureMax == 0 || !setControl(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL))
    {
        printf("WARNING: this camera does not allow a fixed exposure.\n");
        return;
    }
    // Called at every new start, and most of them do not need a change.
    if(exposure100us > 0 && std::fabs(meanBrightness() - lockedBrightness) < 25) return;
    const int longest = clamp(LONGEST_EXPOSURE, exposureMin, exposureMax);
    int e = fixedExposureMs > 0 ? clamp((int) std::lround(fixedExposureMs * 10), exposureMin, exposureMax)
                                : clamp(exposure100us > 0 ? (int) exposure100us : 40, exposureMin, longest);
    int g = gainMin;
    setControl(V4L2_CID_GAIN, g);
    setControl(V4L2_CID_EXPOSURE_ABSOLUTE, e);

    if(fixedExposureMs <= 0)
    {
        // Longer exposure first, because gain adds noise.
        for(int i = 0; i < 8; ++i)
        {
            const double mean = meanBrightness();
            if(mean < 0 || std::fabs(mean - TARGET_BRIGHTNESS) < 15) break;
            const double factor = std::max(0.25, std::min(4.0, TARGET_BRIGHTNESS / std::max(1.0, mean)));
            const int wanted = clamp((int) std::lround(e * factor), exposureMin, longest);
            if(wanted == e) break;
            e = wanted;
            setControl(V4L2_CID_EXPOSURE_ABSOLUTE, e);
        }
        if(e == longest && gainMax > gainMin)
        {
            // What a gain step does differs between cameras, so search for the smallest that is bright enough.
            int lo = gainMin, hi = gainMax;
            if(meanBrightness() < TARGET_BRIGHTNESS - 15)
            {
                while(hi - lo > std::max(1, (gainMax - gainMin) / 32))
                {
                    g = (lo + hi) / 2;
                    setControl(V4L2_CID_GAIN, g);
                    (meanBrightness() < TARGET_BRIGHTNESS ? lo : hi) = g;
                }
                g = hi;
                setControl(V4L2_CID_GAIN, g);
            }
        }
    }
    exposure100us = e;
    gain = g;
    lockedBrightness = meanBrightness();
    printf("Exposure locked at %.1f ms, gain %d, brightness %.0f of 255\n", e / 10.0, g, lockedBrightness);
}

std::string V4L2Camera::exposure() const
{
    if(exposure100us == 0) return "automatic";
    char text[64];
    snprintf(text, sizeof(text), "%.1f ms, gain %d", exposure100us / 10.0, (int) gain);
    return text;
}

FolderSource::FolderSource(const std::string& folder, const std::string& tsFile, double fps, int start)
{
    namespace fs = boost::filesystem;
    if(!fs::is_directory(folder)) throw std::runtime_error("no such folder: " + folder);
    for(fs::directory_iterator it(folder), end; it != end; ++it)
        if(fs::is_regular_file(it->path())) files.push_back(it->path().string());
    std::sort(files.begin(), files.end());
    if(!tsFile.empty())
    {
        std::ifstream f(tsFile);
        std::string line;
        while(std::getline(f, line))
        {
            std::istringstream s(line);
            std::string name;
            double t;
            if(s >> name >> t) times.push_back(t);
        }
        if(times.size() != files.size()) throw std::runtime_error("images and timestamps do not match");
    }else
    {
        for(size_t i = 0; i < files.size(); ++i) times.push_back(i / fps);
    }
    index = first = std::max(0, start);
}

bool FolderSource::next(RawFrame& frame)
{
    if(index >= files.size()) return false;
    if(index == first) wallStart = monotonic();
    const double wait = wallStart + times[index] - times[first] - monotonic();
    if(wait > 0) usleep((useconds_t) (wait * 1e6));
    std::ifstream f(files[index], std::ios::binary);
    frame.bytes.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    frame.timestamp = times[index];
    ++index;
    return true;
}
