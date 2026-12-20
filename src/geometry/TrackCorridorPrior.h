#pragma once

#include "WorldCorridorSnapshot.h"

#include <array>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <limits>

namespace f1 {

class TrackCorridorPrior {

private:

    struct Sample {
        double s, x, y, z;
        double heading;
        double right, left;
    };

    struct Vertex {
        double x, y, z, confidence;
    };

    struct Mesh {

        struct Statistics {
            bool valid = false;
        } statistics;

        std::vector<Vertex> vertices;
        std::vector<unsigned int> indices;
    };

    std::vector<Sample> samples_;

    Mesh mesh_;

public:

    bool load(std::istream& input) {

        samples_.clear();

        std::string line;

        if (!std::getline(input, line) ||
            line.find("width_right_m,width_left_m") ==
                std::string::npos) {

            return false;
        }

        double previousS =
            -std::numeric_limits<double>::infinity();

        while (std::getline(input, line)) {

            if (line.empty()) continue;

            std::stringstream row(line);

            std::array<double, 8> values{};

            std::string field;

            for (double& value : values) {

                if (!std::getline(row, field, ',')) {
                    samples_.clear();
                    return false;
                }

                value = std::stod(field);

                if (!std::isfinite(value)) {
                    samples_.clear();
                    return false;
                }
            }

            if (values[0] <= previousS ||
                values[6] <= 0.25 ||
                values[7] <= 0.25) {

                samples_.clear();
                return false;
            }

            previousS = values[0];

            samples_.push_back({
                values[0],
                values[1],
                values[2],
                values[3],
                values[4],
                values[6],
                values[7]
            });
        }

        // Remove a duplicated closing centerline point.

        if (samples_.size() > 3 &&
            std::hypot(
                samples_.front().x - samples_.back().x,
                samples_.front().y - samples_.back().y
            ) < 1e-4) {

            samples_.pop_back();
        }

        mesh_.vertices.reserve(2048);
        mesh_.indices.reserve(6144);

        return samples_.size() >= 3;
    }

    bool loadFile(const std::string& path) {

        std::ifstream input(path);

        return input.is_open() && load(input);
    }

    // Interpolate the mapped tangent and lateral displacement at the
    // nearest valid road segment, not the last avoidance reference.
    struct Alignment {
        double heading=0.0, lateral=0.0;
        bool valid=false;
    };

    Alignment alignment(double x,double y) const noexcept {
        Alignment out{};
        if(samples_.size()<3 || !std::isfinite(x) || !std::isfinite(y)) return out;
        double best=144.0;
        for(std::size_t i=0;i<samples_.size();++i) {
            const auto& a=samples_[i];
            const auto& b=samples_[(i+1)%samples_.size()];
            const double dx=b.x-a.x,dy=b.y-a.y,ds2=dx*dx+dy*dy;
            if(ds2<=1e-12 || ds2>100.0) continue;
            const double u=std::clamp(((x-a.x)*dx+(y-a.y)*dy)/ds2,0.0,1.0);
            const double ex=x-a.x-u*dx,ey=y-a.y-u*dy;
            const double d2=ex*ex+ey*ey;
            if(d2>=best) continue;
            best=d2;
            out.heading=std::remainder(a.heading+u*std::remainder(b.heading-a.heading,6.283185307179586),6.283185307179586);
            out.lateral=-std::sin(out.heading)*ex+std::cos(out.heading)*ey;
            out.valid=true;
        }
        return out;
    }

    // Ordered centreline preview in metres, not a time prediction.
    // Follow the surveyed polyline and blend the measured pose into it.
    struct ForwardPath {
        struct Pose { double x=0,y=0,heading=0,distance=0; };
        std::array<Pose,161> poses{};
        std::size_t count=0;
        bool valid=false, curved=false;
    };

    ForwardPath forwardPath(double x,double y,double heading,double range) const noexcept {
        ForwardPath path{};
        if(samples_.size()<3 || !std::isfinite(x) || !std::isfinite(y) ||
           !std::isfinite(heading) || !std::isfinite(range) || range<=0 || range>260)
            return path;
        constexpr double pi2=6.283185307179586;
        const auto n=samples_.size();
        std::size_t start=n;
        double fraction=0,best=1.0,baseX=0,baseY=0,baseHeading=0;
        for(std::size_t i=0;i<n;++i){
            const auto& a=samples_[i];const auto& b=samples_[(i+1)%n];
            const double dx=b.x-a.x,dy=b.y-a.y,d2=dx*dx+dy*dy;
            if(d2<=1e-12 || d2>25)continue;
            const double u=std::clamp(((x-a.x)*dx+(y-a.y)*dy)/d2,0.0,1.0);
            const double px=a.x+u*dx,py=a.y+u*dy;
            const double error=(x-px)*(x-px)+(y-py)*(y-py);
            if(error>=best)continue;
            const double h=a.heading+u*std::remainder(b.heading-a.heading,pi2);
            if(std::abs(std::remainder(heading-h,pi2))>.35)continue;
            start=i;fraction=u;best=error;baseX=px;baseY=py;baseHeading=h;
        }
        if(start==n)return path;
        const double lateral=-std::sin(baseHeading)*(x-baseX)+std::cos(baseHeading)*(y-baseY);
        const double headingError=std::remainder(heading-baseHeading,pi2);
        path.poses[path.count++]={x,y,heading,0};
        double distance=0;
        for(std::size_t step=0;step<n && distance<range-1e-8;++step){
            const auto& a=samples_[(start+step)%n];const auto& b=samples_[(start+step+1)%n];
            const double len=std::hypot(b.x-a.x,b.y-a.y);
            if(len<=1e-6 || len>5)return ForwardPath{};
            const double from=step==0?fraction:0;
            const double delta=std::min((1-from)*len,range-distance);
            if(delta<=1e-8)continue;
            distance+=delta;
            const double u=from+delta/len;
            const double h=a.heading+u*std::remainder(b.heading-a.heading,pi2);
            const double blend=std::max(0.0,1.0-distance/15.0);
            const double px=a.x+u*(b.x-a.x)-std::sin(h)*lateral*blend;
            const double py=a.y+u*(b.y-a.y)+std::cos(h)*lateral*blend;
            if(path.count>=path.poses.size())return ForwardPath{};
            const double ph=h+headingError*blend;
            if(std::abs(std::remainder(ph-heading,pi2))>.04 ||
               std::abs(-std::sin(heading)*(px-x)+std::cos(heading)*(py-y))>1.0)
                path.curved=true;
            path.poses[path.count++]={px,py,ph,distance};
        }
        path.valid=path.count>=2 && distance>=range-1e-8;
        return path;
    }

    // A long-range cruise probe may follow gentle mapped bends, rather
    // than treating metre-scale drift from the initial tangent as a corner.
    // The limit is deliberately conservative for the entire 15-40 m/s envelope:
    // 0.00125 rad/m corresponds to 2 m/s² at 40 m/s.
    // Bound the total heading change as well, since the rays are straight chords.
    static double gentlePathPrefix(const ForwardPath& path) noexcept {
        if(!path.valid || path.count<2 || path.count>path.poses.size())return 0;
        constexpr double twoPi=6.283185307179586;
        double distance=0;
        for(std::size_t i=1;i<path.count;++i){
            const auto& a=path.poses[i-1];const auto& b=path.poses[i];
            const double ds=b.distance-a.distance;
            const double turn=std::abs(std::remainder(b.heading-a.heading,twoPi));
            const double total=std::abs(std::remainder(b.heading-path.poses[0].heading,twoPi));
            if(!std::isfinite(ds)||ds<=0||!std::isfinite(turn)||!std::isfinite(total)||
               turn>0.00125*ds || total>.12)break;
            distance=b.distance;
        }
        return distance;
    }
    double gentlePreviewDistance(double x,double y,double heading,double range=258) const noexcept {
        return std::max(0.0,gentlePathPrefix(forwardPath(x,y,heading,range))-3.0);
    }

    double straightPreviewDistance(double x,double y,double heading,double range=198) const noexcept {
        const auto path=forwardPath(x,y,heading,range);
        if(!path.valid)return 0;
        double distance=0;
        for(std::size_t i=1;i<path.count;++i){
            const auto& p=path.poses[i];
            if(std::abs(std::remainder(p.heading-heading,6.283185307179586))>.04 ||
               std::abs(-std::sin(heading)*(p.x-x)+std::cos(heading)*(p.y-y))>1.0)break;
            distance=p.distance;
        }
        return std::max(0.0,distance-3.0);
    }

    bool build(

        double x,
        double y,
        double timestamp,
        std::uint64_t sequence,

        WorldCorridorSnapshot& output,
        double forwardRange=65.0

    ) {

        output.clear();

        if (samples_.size() < 3 ||
            !std::isfinite(x) ||
            !std::isfinite(y) ||
            !std::isfinite(timestamp) ||
            sequence == 0 || !std::isfinite(forwardRange) ||
            forwardRange<65.0 || forwardRange>160.0) {

            return false;
        }

        const std::size_t n = samples_.size();

        std::size_t nearest = 0;

        double minimum =
            std::numeric_limits<double>::infinity();

        for (std::size_t i = 0; i < n; ++i) {

            const double distance = std::hypot(
                x - samples_[i].x,
                y - samples_[i].y
            );

            if (distance < minimum) {
                minimum = distance;
                nearest = i;
            }
        }

        if (minimum > 12.0) {
            return false;
        }

        const auto distance = [&](std::size_t a, std::size_t b) {

            return std::hypot(
                samples_[a].x - samples_[b].x,
                samples_[a].y - samples_[b].y
            );
        };

        // Include mapped road behind the vehicle.

        std::size_t start = nearest;
        std::size_t rearSteps = 0;

        double rearDistance = 0.0;

        while (rearDistance < 12.0 &&
               rearSteps + 1 < n) {

            const std::size_t previous =
                (start + n - 1) % n;

            const double ds = distance(previous, start);

            if (ds <= 1e-6 || ds > 10.0) {
                return false;
            }

            rearDistance += ds;
            start = previous;
            ++rearSteps;
        }

        // Include mapped road ahead of the vehicle.

        std::size_t end = nearest;
        std::size_t forwardSteps = 0;

        double forwardDistance = 0.0;

        while (forwardDistance < forwardRange &&
               rearSteps + forwardSteps + 1 < n) {

            const std::size_t next = (end + 1) % n;

            const double ds = distance(end, next);

            if (ds <= 1e-6 || ds > 10.0) {
                return false;
            }

            forwardDistance += ds;
            end = next;
            ++forwardSteps;
        }

        if (rearDistance < 12.0 ||
            forwardDistance < forwardRange) {

            return false;
        }

        const std::size_t sections =
            rearSteps + forwardSteps + 1;

        if (sections * 2 >
            WorldCorridorSnapshot::kMaxVertices) {

            return false;
        }

        mesh_.vertices.clear();
        mesh_.indices.clear();

        mesh_.statistics.valid = true;

        constexpr double boundaryInset = 0.25;

        for (std::size_t i = 0; i < sections; ++i) {

            const auto& p =
                samples_[(start + i) % n];

            const double nx = -std::sin(p.heading);
            const double ny =  std::cos(p.heading);

            const double left = p.left - boundaryInset;
            const double right = p.right - boundaryInset;

            mesh_.vertices.push_back({
                p.x + nx * left,
                p.y + ny * left,
                p.z,
                1.0
            });

            mesh_.vertices.push_back({
                p.x - nx * right,
                p.y - ny * right,
                p.z,
                1.0
            });

            if (i > 0) {

                const auto a =
                    static_cast<unsigned int>(2 * (i - 1));

                const auto b = a + 1;
                const auto c = a + 2;
                const auto d = a + 3;

                mesh_.indices.insert(
                    mesh_.indices.end(),
                    {a, b, d, a, d, c}
                );
            }
        }

        // Map vertices are already in world coordinates.
        // Identity transformation is used only for conversion.
        // Scan metadata identifies the assessment epoch;
        // it does not represent a new LiDAR observation.

        ObstacleScanPose identity{};

        identity.position = {0.0, 0.0, 0.0};

        identity.rotation = {
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        };

        identity.timestamp = timestamp;
        identity.sequence = sequence;
        identity.valid = true;

        return WorldCorridorAdapter{}.build(
            mesh_,
            identity,
            timestamp,
            sequence,
            true,
            output
        );
    }
};

} // namespace f1
