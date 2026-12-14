#pragma once

#include "GroundSurfaceReconstructor.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

class CorridorCoverage
{
public:

    static constexpr double kMaxSegmentLength = 3.5;

    static constexpr double kMaxStartDistance = 4.0;

    static double forward(
        const GroundSurfaceMesh& mesh)
    {
        if (!mesh.statistics.valid ||
            mesh.vertices.size() < 4 ||
            mesh.vertices.size() % 2 != 0) {

            return 0.0;
        }

        struct Section
        {
            double x = 0.0;
            double y = 0.0;
        };

        const std::size_t count =
            mesh.vertices.size() / 2;

        std::vector<Section> sections(count);

        std::vector<bool> connected(
            count - 1, false
        );

        std::vector<bool> first(
            count - 1, false
        );

        std::vector<bool> second(
            count - 1, false
        );

        // 1. Reconstruct centreline sections.

        for (std::size_t i = 0; i < count; ++i) {

            const auto& l = mesh.vertices[2 * i];

            const auto& r = mesh.vertices[2 * i + 1];

            if (!std::isfinite(l.x) ||
                !std::isfinite(l.y) ||
                !std::isfinite(r.x) ||
                !std::isfinite(r.y)) {

                return 0.0;
            }

            sections[i].x =
                0.5 * (l.x + r.x);

            sections[i].y =
                0.5 * (l.y + r.y);
        }

        // 2. Identify genuinely connected quads.

        for (std::size_t k = 0;
             k + 2 < mesh.indices.size();
             k += 3) {

            const auto a = mesh.indices[k];
            const auto b = mesh.indices[k + 1];
            const auto c = mesh.indices[k + 2];

            if (a >= mesh.vertices.size() ||
                b >= mesh.vertices.size() ||
                c >= mesh.vertices.size()) {

                return 0.0;
            }

            const std::size_t i = a / 2;

            if (i >= count - 1) {
                continue;
            }

            const std::size_t base = 2 * i;

            if (a == base &&
                b == base + 1 &&
                c == base + 2) {

                first[i] = true;
            }

            if (a == base + 1 &&
                b == base + 3 &&
                c == base + 2) {

                second[i] = true;
            }
        }

        for (std::size_t i = 0;
             i + 1 < count;
             ++i) {

            const double distance =
                std::hypot(

                    sections[i + 1].x -
                    sections[i].x,

                    sections[i + 1].y -
                    sections[i].y
                );

            connected[i] =

                first[i] &&

                second[i] &&

                distance > 1e-6 &&

                distance <= kMaxSegmentLength;
        }

        // 3. Project the sensor origin onto
        // the closest forward-oriented segment.

        std::size_t start = count;

        double startT = 0.0;

        double bestDistance =
            std::numeric_limits<double>::max();

        for (std::size_t i = 0;
             i + 1 < count;
             ++i) {

            if (!connected[i]) {
                continue;
            }

            const auto& a = sections[i];
            const auto& b = sections[i + 1];

            const double dx = b.x - a.x;
            const double dy = b.y - a.y;

            // Initial segment must point
            // generally forward in sensor frame.

            if (dx <= 0.0 || b.x < 0.0) {
                continue;
            }

            const double lengthSquared =
                dx * dx + dy * dy;

            const double t =
                std::clamp(

                    -(a.x * dx + a.y * dy)
                        / lengthSquared,

                    0.0,

                    1.0
                );

            const double px = a.x + t * dx;
            const double py = a.y + t * dy;

            const double distance =
                std::hypot(px, py);

            if (distance < bestDistance) {

                bestDistance = distance;
                start = i;
                startT = t;
            }
        }

        if (start == count ||
            bestDistance > kMaxStartDistance) {

            return 0.0;
        }

        // 4. Measure forward connected arc length.
        // Stop at the first disconnected segment.

        double coverage = 0.0;

        for (std::size_t i = start;
             i + 1 < count;
             ++i) {

            if (!connected[i]) {
                break;
            }

            const double length =
                std::hypot(

                    sections[i + 1].x -
                    sections[i].x,

                    sections[i + 1].y -
                    sections[i].y
                );

            coverage +=

                i == start

                    ? length * (1.0 - startT)

                    : length;
        }

        return coverage;
    }
};
