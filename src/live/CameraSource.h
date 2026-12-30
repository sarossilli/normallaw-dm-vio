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

#ifndef DMVIO_CAMERASOURCE_H
#define DMVIO_CAMERASOURCE_H

#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace dmvio
{

// One compressed frame, exactly as the camera sent it.
struct RawFrame
{
    std::vector<unsigned char> bytes;
    double timestamp = 0.0; // Seconds. When the driver received the frame, not when we read it.
};

class CameraSource
{
public:
    virtual ~CameraSource() = default;

    // Wait for the next frame. False when there will be no more (the end of a recording).
    // Throws std::runtime_error when the camera fails.
    virtual bool next(RawFrame& frame) = 0;

    // Choose an exposure for the light there is now, then keep it. Blocks for up to about a second.
    virtual void lockExposure() {}

    // For the status line, for example "8.3 ms, gain 20".
    virtual std::string exposure() const { return ""; }

    // Seconds. 0 if it is not known.
    virtual double exposureTime() const { return 0; }
};

// A UVC camera in MJPG mode, read directly with V4L2.
class V4L2Camera : public CameraSource
{
public:
    // exposureMs <= 0 chooses it from the picture.
    V4L2Camera(const std::string& device, int width, int height, double fps, double exposureMs);
    ~V4L2Camera() override;

    bool next(RawFrame& frame) override;
    void lockExposure() override;
    std::string exposure() const override;
    double exposureTime() const override { return exposure100us * 1e-4; }

private:
    struct Buffer
    {
        void* start = nullptr;
        size_t length = 0;
    };

    void grab(RawFrame& frame);
    bool setControl(unsigned id, int value);
    double meanBrightness();
    void cleanup();

    int fd = -1;
    std::vector<Buffer> buffers;
    double fixedExposureMs;
    double lockedBrightness = 0;
    std::atomic<int> exposure100us{0};
    std::atomic<int> gain{0};
    int exposureMin = 1, exposureMax = 0; // In 100 us. exposureMax 0: the camera has no such control.
    int gainMin = 0, gainMax = 0;
};

// Image files played at the speed they were recorded, for testing without a camera.
class FolderSource : public CameraSource
{
public:
    // tsFile has one "name seconds" line per image, as DM-VIO's datasets do. Without it, images are 1/fps apart.
    FolderSource(const std::string& folder, const std::string& tsFile, double fps, int start);

    bool next(RawFrame& frame) override;

private:
    std::vector<std::string> files;
    std::vector<double> times;
    size_t index = 0;
    size_t first = 0;
    double wallStart = 0.0;
};

}

#endif
