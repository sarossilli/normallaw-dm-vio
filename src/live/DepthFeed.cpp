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

#include "live/DepthFeed.h"

#include <cerrno>
#include <cstring>
#include <opencv2/core.hpp>
#include <unistd.h>

namespace dmvio
{

static bool readAll(int fd, void* to, size_t size)
{
    auto* p = static_cast<unsigned char*>(to);
    while(size > 0)
    {
        const ssize_t n = ::read(fd, p, size);
        if(n < 0 && errno == EINTR) continue;
        if(n <= 0) return false;
        p += n;
        size -= n;
    }
    return true;
}

DepthFeed::DepthFeed(int fd)
{
    std::thread(read, fd, shared).detach();
}

bool DepthFeed::alive()
{
    std::lock_guard<std::mutex> lock(shared->mutex);
    return shared->guess && std::chrono::steady_clock::now() - shared->at < std::chrono::seconds(3);
}

std::shared_ptr<const dso::DepthGuess> DepthFeed::newest()
{
    std::lock_guard<std::mutex> lock(shared->mutex);
    return shared->guess;
}

std::shared_ptr<const dso::DepthGuess> DepthFeed::waitFor(int frame, double seconds)
{
    std::unique_lock<std::mutex> lock(shared->mutex);
    const bool came = shared->arrived.wait_for(lock, std::chrono::duration<double>(seconds),
                                               [&] { return shared->guess && shared->guess->frame == frame; });
    return came ? shared->guess : nullptr;
}

void DepthFeed::read(int fd, std::shared_ptr<Shared> shared)
{
    unsigned char head[5];
    std::vector<unsigned char> payload;
    while(readAll(fd, head, sizeof(head)))
    {
        uint32_t size, frame;
        uint16_t w, h;
        std::memcpy(&size, head + 1, 4);
        if(size > (1u << 24)) return;
        payload.resize(size);
        if(!readAll(fd, payload.data(), size)) return;
        if(head[0] != 'G' || size < 8) continue;
        std::memcpy(&frame, payload.data(), 4);
        std::memcpy(&w, payload.data() + 4, 2);
        std::memcpy(&h, payload.data() + 6, 2);
        if(w < 2 || h < 2 || size != 8 + 2 * (size_t) w * h) continue;

        auto guess = std::make_shared<dso::DepthGuess>();
        guess->frame = (int) frame;
        guess->w = w;
        guess->h = h;
        guess->logDepth.resize((size_t) w * h);
        cv::Mat to(h, w, CV_32F, guess->logDepth.data());
        cv::convertFp16(cv::Mat(h, w, CV_16S, payload.data() + 8), to);
        if(!cv::checkRange(to)) continue;
        {
            std::lock_guard<std::mutex> lock(shared->mutex);
            shared->guess = guess;
            shared->at = std::chrono::steady_clock::now();
        }
        shared->arrived.notify_all();
    }
}

}
