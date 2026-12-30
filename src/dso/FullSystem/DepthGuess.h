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

#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace dso
{

// A neural network's guess at the depth of one frame. Only its shape is used, never its scale: the network does not
// know how big things are, and every use first brings it to the scale DM-VIO already has.
struct DepthGuess
{
    int frame = -1; // The id given to addActiveFrame.
    int w = 0, h = 0;
    std::vector<float> logDepth; // By row. Covers the whole picture, at a lower resolution.

    // u and v are pixels in a picture of width x height.
    float at(float u, float v, int width, int height) const
    {
        const float x = std::min(std::max((u + 0.5f) * w / width - 0.5f, 0.0f), w - 1.001f);
        const float y = std::min(std::max((v + 0.5f) * h / height - 0.5f, 0.0f), h - 1.001f);
        const int ix = (int) x, iy = (int) y;
        const float dx = x - ix, dy = y - iy;
        const float* p = logDepth.data() + ix + iy * w;
        return (1 - dy) * ((1 - dx) * p[0] + dx * p[1]) + dy * ((1 - dx) * p[w] + dx * p[w + 1]);
    }
};

}
