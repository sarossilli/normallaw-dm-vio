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

#ifndef DMVIO_IMUSTREAM_H
#define DMVIO_IMUSTREAM_H

#include "IMU/IMUTypes.h"
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace dmvio
{

/*
 * Motion samples from live/imu.py, matched to pictures.
 *
 * Each sample on the file descriptor is: double time, float[3] accelerometer (m/s^2), float[3] gyroscope (rad/s),
 * little-endian. The time is in seconds on the camera's clock.
 */
class ImuStream
{
public:
    explicit ImuStream(int fd);
    ~ImuStream();

    enum Result
    {
        OK,
        TOO_EARLY, // The picture is older than the first sample. Leave it out.
        GAP,       // Samples are missing, so the motion since the last picture is unknown. Start again.
        STOPPED    // No sample as new as the picture came within a second.
    };

    // The samples since the picture before, up to exactly this time. Waits for them if needed. Pictures that were
    // dropped in between need nothing special: their samples are in the next answer.
    Result until(double time, IMUData& out);

    // Forget the picture before. The next answer covers only the moments before its picture.
    void restart();

private:
    struct Sample
    {
        double time;
        Eigen::Vector3d acc, gyr;
    };

    void read();

    int fd;
    int stopPipe[2];
    std::mutex mutex;
    std::condition_variable arrived;
    std::deque<Sample> samples;
    double previous = -1; // Time of the last picture answered for, or -1.
    bool ended = false;
    std::thread reader;
};

}

#endif
