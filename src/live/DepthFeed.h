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

#ifndef DMVIO_DEPTHFEED_H
#define DMVIO_DEPTHFEED_H

#include "FullSystem/DepthGuess.h"
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>

namespace dmvio
{

/*
 * Reads guesses at the depth of the frames that StreamWrapper sent out, from live/server.py.
 *
 * Messages are framed as in StreamWrapper.h. There is one type:
 *   'G' guess       uint32 id of the frame, uint16 width, uint16 height, then the logarithm of the depth, float16, by
 *                   row, for the whole picture. Its scale does not matter.
 */
class DepthFeed
{
public:
    explicit DepthFeed(int fd);

    // False if nothing has come for a while, so that nobody waits for it.
    bool alive();
    std::shared_ptr<const dso::DepthGuess> newest();
    // The guess for this frame, or null if it takes too long.
    std::shared_ptr<const dso::DepthGuess> waitFor(int frame, double seconds);

private:
    // Kept by the reading thread too, which stays in read() until the program ends.
    struct Shared
    {
        std::mutex mutex;
        std::condition_variable arrived;
        std::shared_ptr<const dso::DepthGuess> guess;
        std::chrono::steady_clock::time_point at;
    };

    static void read(int fd, std::shared_ptr<Shared> shared);

    std::shared_ptr<Shared> shared = std::make_shared<Shared>();
};

}

#endif
