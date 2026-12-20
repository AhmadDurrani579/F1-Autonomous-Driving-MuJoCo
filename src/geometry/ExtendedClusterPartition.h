#pragma once
#include "WorldObstacleGeometry.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <vector>
#include <utility>

namespace f1 {

// Refine extended connected components into small occupied XY cells.
// Each observed point belongs to one cell; no filtering by class, road,
// distance or cell population. Compact objects retain original AABBs.
class ExtendedClusterPartition {
public:
    static constexpr double tileSize = 2.0;
    static constexpr double extendedSpan = 7.0;

    struct Piece {
        std::vector<int> indices;
        LocalObstacleBounds bounds{};
        bool extended = false;
    };

    template<class Cloud, class Indices>
    static bool partition(const Cloud& cloud, const Indices& indices,
                          double clusterTolerance, std::size_t capacity,
                          std::vector<Piece>& out) {
        out.clear();
        if (indices.empty() || !capacity || !std::isfinite(clusterTolerance) ||
            clusterTolerance <= 0 || clusterTolerance > tileSize) return false;

        auto append=[](Piece& piece,int id,const auto& p) {
            if (piece.indices.empty()) {
                piece.bounds.minimum=piece.bounds.maximum={p.x,p.y,p.z};
            } else {
                auto& lo=piece.bounds.minimum; auto& hi=piece.bounds.maximum;
                lo.x=std::min(lo.x,double(p.x)); hi.x=std::max(hi.x,double(p.x));
                lo.y=std::min(lo.y,double(p.y)); hi.y=std::max(hi.y,double(p.y));
                lo.z=std::min(lo.z,double(p.z)); hi.z=std::max(hi.z,double(p.z));
            }
            piece.indices.push_back(id);
            piece.bounds.pointCount=piece.indices.size();
        };
        Piece original;
        original.indices.reserve(indices.size());
        for(int index:indices) {
            if (index<0 || std::size_t(index)>=cloud.points.size()) return false;
            const auto& p=cloud.points[std::size_t(index)];
            if (!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
                std::abs(p.x)>1000000||std::abs(p.y)>1000000) return false;
            append(original,index,p);
        }
        if (std::max(original.bounds.maximum.x-original.bounds.minimum.x,
                     original.bounds.maximum.y-original.bounds.minimum.y)<=extendedSpan) {
            out.push_back(std::move(original));
            return true;
        }

        // Occupied-cell bounds, expanded by half the PCL connectivity
        // radius so links across neighbouring cell boundaries are retained.
        std::map<std::pair<int,int>,Piece> cells;
        for(int index:original.indices) {
            const auto& p=cloud.points[std::size_t(index)];
            auto key=std::make_pair(int(std::floor(p.x/tileSize)),
                                    int(std::floor(p.y/tileSize)));
            auto it=cells.find(key);
            if (it==cells.end()) {
                if(cells.size()>=capacity) return false;
                it=cells.emplace(key,Piece{}).first;
            }
            append(it->second,index,p);
        }
        const double pad=0.5*clusterTolerance;
        out.reserve(cells.size());
        for(auto& item:cells) {
            auto& piece=item.second;
            piece.extended=true;
            piece.bounds.minimum.x-=pad; piece.bounds.maximum.x+=pad;
            piece.bounds.minimum.y-=pad; piece.bounds.maximum.y+=pad;
            // Retain vertical occupancy margin as well.
            piece.bounds.minimum.z-=pad; piece.bounds.maximum.z+=pad;
            out.push_back(std::move(piece));
        }
        return true;
    }
};
}
