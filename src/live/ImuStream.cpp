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

#include "ImuStream.h"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <poll.h>
#include <stdexcept>
#include <unistd.h>

using namespace dmvio;

namespace
{

const double LONGEST_GAP = 0.05;  // Seconds. Ten samples at 200 per second.
const double BEFORE_FIRST = 0.05; // How much the first picture gets. DM-VIO only takes the direction of down from it.
const double LONGEST_WAIT = 1.0;
const size_t MOST = 60000;        // Five minutes at 200 per second. Only a recording gets near it.

}

ImuStream::ImuStream(int fd) : fd(fd)
{
    if(pipe(stopPipe) != 0) throw std::runtime_error("cannot make a pipe");
    reader = std::thread(&ImuStream::read, this);
}

ImuStream::~ImuStream()
{
    close(stopPipe[1]);
    reader.join();
    close(stopPipe[0]);
}

void ImuStream::read()
{
    const size_t SIZE = 32;
    unsigned char bytes[SIZE * 64];
    size_t have = 0;
    while(true)
    {
        pollfd p[2] = {{fd, POLLIN, 0}, {stopPipe[0], POLLIN, 0}};
        if(poll(p, 2, -1) < 0 && errno == EINTR) continue;
        if(p[1].revents) break;
        const ssize_t n = ::read(fd, bytes + have, sizeof(bytes) - have);
        if(n < 0 && errno == EINTR) continue;
        if(n <= 0) break;
        have += n;
        size_t used = 0;
        {
            std::lock_guard<std::mutex> lock(mutex);
            for(; used + SIZE <= have; used += SIZE)
            {
                Sample s;
                float v[6];
                memcpy(&s.time, bytes + used, 8);
                memcpy(v, bytes + used + 8, 24);
                s.acc = Eigen::Vector3d(v[0], v[1], v[2]);
                s.gyr = Eigen::Vector3d(v[3], v[4], v[5]);
                if(!samples.empty() && !(s.time > samples.back().time)) continue;
                samples.push_back(s);
                if(samples.size() > MOST) samples.pop_front();
            }
        }
        arrived.notify_all();
        memmove(bytes, bytes + used, have - used);
        have -= used;
    }
    {
        std::lock_guard<std::mutex> lock(mutex);
        ended = true;
    }
    arrived.notify_all();
}

void ImuStream::restart()
{
    std::lock_guard<std::mutex> lock(mutex);
    previous = -1;
}

ImuStream::Result ImuStream::until(double time, IMUData& out)
{
    out.clear();
    std::unique_lock<std::mutex> lock(mutex);
    const auto there = [&] { return !samples.empty() && samples.back().time >= time; };
    arrived.wait_for(lock, std::chrono::duration<double>(LONGEST_WAIT), [&] { return ended || there(); });
    if(!there()) return STOPPED;

    const bool first = previous < 0;
    const double from = first ? time - BEFORE_FIRST : previous;
    // Keep one sample from before the start, to know the size of the first step.
    while(samples.size() > 1 && samples[1].time <= from) samples.pop_front();
    if(samples.front().time > from) return first ? TOO_EARLY : GAP;

    double at = from;
    for(size_t i = 1; i < samples.size(); ++i)
    {
        const Sample& a = samples[i - 1];
        const Sample& b = samples[i];
        if(b.time - a.time > LONGEST_GAP) return GAP;
        if(b.time < time)
        {
            out.emplace_back(b.acc, b.gyr, b.time - at);
            at = b.time;
            continue;
        }
        // The picture is between these two, or exactly on the second.
        const double w = (time - a.time) / (b.time - a.time);
        out.emplace_back(a.acc + w * (b.acc - a.acc), a.gyr + w * (b.gyr - a.gyr), time - at);
        break;
    }
    if(out.empty()) return TOO_EARLY; // Cannot happen with pictures in order.
    previous = time;
    return OK;
}
