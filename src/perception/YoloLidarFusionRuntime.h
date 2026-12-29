#pragma once

// Experimental, visual-only YOLO/LiDAR correlation. No actuator outputs.
// A launcher passes an already bound, loopback-only UDP socket and random
// per-launch token. No bind/unlink or blocking network operation is performed
// by the renderer. Rejects old frames, resets, malformed data and failures.
#include "CameraLiDARAssociation.h"
#include "SignPointEstimate.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <locale>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace f1::fusion {

struct WireDetections {
    std::string token;
    std::uint64_t sequence = 0;
    double timestamp = 0;
    int width = 0, height = 0;
    std::vector<Detection> boxes;
};

inline bool parseWire(const std::string& packet, const std::string& token,
                      WireDetections& out) {
    if (packet.empty() || packet.size() > 8192 || token.size() != 32) return false;
    std::istringstream in(packet);
    in.imbue(std::locale::classic());
    std::string version, receivedToken, sequenceText;
    WireDetections decoded;
    int count = -1;
    if (!(in >> version >> receivedToken >> sequenceText >> decoded.timestamp >>
          decoded.width >> decoded.height >> count) || version != "F1FUS1" ||
        receivedToken != token || sequenceText.empty() || sequenceText.size() > 20 ||
        !std::all_of(sequenceText.begin(), sequenceText.end(),
                     [](unsigned char ch) { return ch >= '0' && ch <= '9'; }) ||
        !std::isfinite(decoded.timestamp) || decoded.timestamp < 0 ||
        decoded.width <= 0 || decoded.width > 8192 || decoded.height <= 0 ||
        decoded.height > 8192 || count < 0 || count > 128) return false;
    try { decoded.sequence = std::stoull(sequenceText); }
    catch (...) { return false; }
    if (decoded.sequence == 0) return false;
    decoded.token = receivedToken;
    for (int i = 0; i < count; ++i) {
        Detection box;
        if (!(in >> box.classId >> box.confidence >> box.bounds.left >> box.bounds.top >>
              box.bounds.right >> box.bounds.bottom) || box.classId < 0 || box.classId > 2 ||
            !std::isfinite(box.confidence) || box.confidence < 0 || box.confidence > 1 ||
            !validRect(box.bounds)) return false;
        decoded.boxes.push_back(box);
    }
    std::string extra;
    if (in >> extra) return false;
    out = std::move(decoded);
    return true;
}

class YoloLidarRuntime {
public:
    struct Entry { CameraFrame camera; std::shared_ptr<const ClusterFrame> lidar; };

    YoloLidarRuntime() {
        const char* flag = std::getenv("F1_YOLO_LIDAR_FUSION");
        if (!flag || std::strcmp(flag, "1") != 0) return;
#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
        const char* fdText = std::getenv("F1_FUSION_SOCKET_FD");
        const char* token = std::getenv("F1_FUSION_TOKEN");
        if (!fdText || !token || std::strlen(token) != 32) { error("launcher settings missing"); return; }
        char* end = nullptr;
        const long inherited = std::strtol(fdText, &end, 10);
        if (*fdText == '\0' || *end != '\0' || inherited < 0 || inherited > 1048576) { error("invalid socket descriptor"); return; }
        int type = 0; socklen_t typeSize = sizeof(type);
        sockaddr_in address{}; socklen_t addressSize = sizeof(address);
        if (::getsockopt(static_cast<int>(inherited), SOL_SOCKET, SO_TYPE, &type, &typeSize) != 0 ||
            type != SOCK_DGRAM || ::getsockname(static_cast<int>(inherited),
            reinterpret_cast<sockaddr*>(&address), &addressSize) != 0 ||
            address.sin_family != AF_INET || ntohl(address.sin_addr.s_addr) != INADDR_LOOPBACK) {
            error("expected inherited loopback UDP socket"); return;
        }
        fd_ = ::dup(static_cast<int>(inherited));
        if (fd_ < 0) { error("socket duplication failed"); return; }
        const int flags = ::fcntl(fd_, F_GETFL, 0);
        if (flags < 0 || ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
            ::close(fd_); fd_ = -1; error("nonblocking socket setup failed"); return;
        }
        token_ = token; enabled_ = true;
        std::printf("[F1 FUSION] visual-only receiver ready\n");
#else
        error("unsupported platform");
#endif
    }
    ~YoloLidarRuntime() {
#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
        if (fd_ >= 0) ::close(fd_);
#endif
    }
    YoloLidarRuntime(const YoloLidarRuntime&) = delete;
    YoloLidarRuntime& operator=(const YoloLidarRuntime&) = delete;
    bool enabled() const noexcept { return enabled_; }
    std::uint64_t generation() const noexcept { return generation_; }

    void reset() {
        entries_.clear(); scans_.clear(); pending_.reset(); displayed_.clear(); held_.clear();
        pointEstimates_.clear(); displayValid_ = false;
        if (started_) {
            enabled_ = false;
            std::fprintf(stderr, "[F1 FUSION] reset detected; restart launcher\n");
        }
    }

    bool needsScan(std::uint64_t sequence) const noexcept {
        return enabled_ && sequence != 0 && sequence > lastScanSequence_;
    }

    void observeScan(std::uint64_t sequence, ClusterFrame scan) {
        if (!needsScan(sequence) || scan.generation != generation_ ||
            !std::isfinite(scan.timestamp) || scan.timestamp < 0 || scan.clusters.size() > 256) return;
        if (!scans_.empty() && scan.timestamp < scans_.back()->timestamp) return;
        lastScanSequence_ = sequence;
        auto saved = std::make_shared<const ClusterFrame>(std::move(scan));
        scans_.push_back(saved);
        while (scans_.size() > 16) scans_.pop_front();
        for (auto& entry : entries_) selectScan(entry, saved);
    }

    void remember(CameraFrame camera) {
        if (!enabled_) return;
        started_ = true;
        if (!validCamera(camera) || camera.sequence == 0 || camera.generation != generation_) return;
        if (!entries_.empty() && camera.sequence <= entries_.back().camera.sequence) { reset(); return; }
        Entry entry{std::move(camera), nullptr};
        for (const auto& scan : scans_) selectScan(entry, scan);
        entries_.push_back(std::move(entry));
        while (entries_.size() > 32) entries_.pop_front();
    }

    void poll(double nowSim) {
        if (!enabled_) return;
        const bool holdEnabled = multiclassEnabled();
        const char* estimateEnv = std::getenv("F1_SIGN_POINT_ESTIMATE");
        const bool estimateEnabled = holdEnabled && estimateEnv && std::strcmp(estimateEnv,"1")==0;
        if (!estimateEnabled || !std::isfinite(nowSim) || nowSim < pointEstimateTime_ ||
            nowSim-pointEstimateTime_ > 0.35 ||
            std::chrono::steady_clock::now()-pointEstimateWall_ > std::chrono::milliseconds(500))
            pointEstimates_.clear();
        if (holdEnabled) expireHeld(nowSim);
#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
        for (int packetCount = 0; packetCount < 8; ++packetCount) {
            char buffer[8193];
            const auto count = ::recv(fd_, buffer, sizeof(buffer), 0);
            if (count < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    error("socket read failed"); enabled_ = false;
                    pending_.reset(); displayed_.clear(); held_.clear(); displayValid_ = false;
                }
                break;
            }
            WireDetections packet;
            if (count == 0 || count > 8192 || !parseWire(std::string(buffer, count), token_, packet)) {
                std::fprintf(stderr, "[F1 FUSION] invalid detection packet discarded\n");
                continue;
            }
            if (packet.sequence <= lastSequence_) continue;
            lastSequence_ = packet.sequence;
            pending_.reset();
            if (!holdEnabled) { displayed_.clear(); displayValid_ = false; }
            auto found = std::find_if(entries_.begin(), entries_.end(), [&](const Entry& e) {
                return e.camera.sequence == packet.sequence;
            });
            if (found == entries_.end() || found->camera.width != packet.width ||
                found->camera.height != packet.height ||
                std::abs(found->camera.timestamp - packet.timestamp) > 1e-6) {
                std::printf("[F1 FUSION] seq=%llu missing or mismatched captured pose\n",
                            static_cast<unsigned long long>(packet.sequence));
                continue;
            }
            if (packet.boxes.empty()) {
                std::printf("[F1 FUSION] seq=%llu detections=0 matches=0 status=empty\n",
                            static_cast<unsigned long long>(packet.sequence));
                continue;
            }
            pending_.emplace();
            pending_->frame.generation = generation_; pending_->frame.sequence = packet.sequence;
            pending_->frame.timestamp = packet.timestamp; pending_->frame.detections = std::move(packet.boxes);
            pending_->arrival = std::chrono::steady_clock::now();
        }
        if (pending_) {
            auto found = std::find_if(entries_.begin(), entries_.end(), [&](const Entry& e) {
                return e.camera.sequence == pending_->frame.sequence;
            });
            const bool expired = found == entries_.end() || !std::isfinite(nowSim) ||
                nowSim < pending_->frame.timestamp - 1e-6 || nowSim - pending_->frame.timestamp > kMaxAge ||
                std::chrono::steady_clock::now() - pending_->arrival > std::chrono::milliseconds(750);
            if (expired) {
                std::printf("[F1 FUSION] seq=%llu detections=%zu matches=0 status=stale_or_no_scan\n",
                            static_cast<unsigned long long>(pending_->frame.sequence), pending_->frame.detections.size());
                pending_.reset();
            } else if (found->lidar && found->lidar->timestamp <= nowSim + 1e-6) {
                Options options; options.maxAge = kMaxAge;
                options.allowMulticlass = holdEnabled;
                if (options.allowMulticlass) options.minConfidence = 0.25;
                const auto result = associate(found->camera, pending_->frame, *found->lidar, nowSim, options);
                const char* pointDiag = std::getenv("F1_POINT_DIAG");
                if (pointDiag && std::strcmp(pointDiag, "1") == 0 && result.status == Status::Ok) {
                    static int diagnosticFrames = 0;
                    for (const auto& detection : pending_->frame.detections) {
                        if (diagnosticFrames >= 20) break;
                        if (detection.classId != 1 || !validRect(detection.bounds)) continue;
                        ++diagnosticFrames;
                        const auto& camera = found->camera;
                        const auto& scan = *found->lidar;
                        const double ty = std::tan(camera.verticalFovDeg * 3.14159265358979323846 / 360.0);
                        const double tx = ty * static_cast<double>(camera.width) / camera.height;
                        auto dump = [&](const char* kind, const std::vector<Point3>& points) {
                            int inside = 0, emitted = 0;
                            double nearest = 1e100, farthest = 0;
                            for (const auto& p : points) {
                                if (!finitePoint(p)) continue;
                                const double dx=p.x-camera.position.x, dy=p.y-camera.position.y, dz=p.z-camera.position.z;
                                const auto& r=camera.cameraToWorld;
                                const double x=r[0]*dx+r[3]*dy+r[6]*dz;
                                const double y=r[1]*dx+r[4]*dy+r[7]*dz;
                                const double depth=-(r[2]*dx+r[5]*dy+r[8]*dz);
                                if (!std::isfinite(depth) || depth <= options.nearPlane) continue;
                                const double u=0.5+x/(2*depth*tx), v=0.5-y/(2*depth*ty);
                                const auto& b=detection.bounds;
                                if (!std::isfinite(u) || !std::isfinite(v) || u<b.left || u>b.right || v<b.top || v>b.bottom) continue;
                                ++inside; nearest=std::min(nearest,depth); farthest=std::max(farthest,depth);
                                if (emitted < 64) {
                                    std::printf("[F1 POINT SAMPLE] seq=%llu scan=%llu kind=%s u=%.6f v=%.6f depth=%.3f world=(%.3f,%.3f,%.3f)\n", (unsigned long long)camera.sequence, (unsigned long long)scan.diagnosticSequence, kind, u, v, depth, p.x, p.y, p.z);
                                    ++emitted;
                                }
                            }
                            std::printf("[F1 POINT DIAG] seq=%llu scan=%llu camera_t=%.6f lidar_t=%.6f confidence=%.3f kind=%s total=%zu inside=%d sampled=%d near_depth=%.3f far_depth=%.3f\n", (unsigned long long)camera.sequence, (unsigned long long)scan.diagnosticSequence, camera.timestamp, scan.timestamp, detection.confidence, kind, points.size(), inside, emitted, inside ? nearest : -1.0, inside ? farthest : -1.0);
                        };
                        dump("sensor", scan.diagnosticSensorPoints);
                        dump("processed", scan.diagnosticProcessedPoints);
                    }
                }
                const char* diagnostics = std::getenv("F1_FUSION_DIAGNOSTICS");
                if (diagnostics && std::strcmp(diagnostics, "1") == 0) {
                    int detectionsByClass[3] = {}, matchesByClass[3] = {};
                    for (const auto& detection : pending_->frame.detections)
                        if (detection.classId >= 0 && detection.classId < 3) ++detectionsByClass[detection.classId];
                    for (const auto& match : result.matches) {
                        const int id = pending_->frame.detections[match.detectionIndex].classId;
                        if (id >= 0 && id < 3) ++matchesByClass[id];
                    }
                    std::printf("[F1 FUSION CLASSES] seq=%llu yolo_car=%d yolo_sign=%d yolo_tyre=%d "
                                "matched_car=%d matched_sign=%d matched_tyre=%d\n",
                                static_cast<unsigned long long>(pending_->frame.sequence),
                                detectionsByClass[0], detectionsByClass[1], detectionsByClass[2],
                                matchesByClass[0], matchesByClass[1], matchesByClass[2]);
                    int reported = 0;
                    for (const auto& detection : pending_->frame.detections) {
                        if (detection.classId != 1 || reported++ >= 4) continue;
                        double bestIou = 0, bestCoverage = 0;
                        int projected = 0;
                        for (const auto& cluster : found->lidar->clusters) {
                            Rect box;
                            if (!projectCluster(found->camera, cluster, options.nearPlane, box)) continue;
                            ++projected;
                            const double iw = std::max(0.0, std::min(box.right, detection.bounds.right) - std::max(box.left, detection.bounds.left));
                            const double ih = std::max(0.0, std::min(box.bottom, detection.bounds.bottom) - std::max(box.top, detection.bounds.top));
                            const double intersection = iw * ih;
                            const double area = (box.right-box.left)*(box.bottom-box.top);
                            const double da = (detection.bounds.right-detection.bounds.left)*(detection.bounds.bottom-detection.bounds.top);
                            if (area > 0 && area + da - intersection > 0) {
                                bestCoverage = std::max(bestCoverage, intersection / area);
                                bestIou = std::max(bestIou, intersection / (area + da - intersection));
                            }
                        }
                        std::printf("[F1 SIGN PROJECTION] seq=%llu confidence=%.3f projected_clusters=%d max_iou=%.3f max_coverage=%.3f\n",
                                    static_cast<unsigned long long>(pending_->frame.sequence), detection.confidence,
                                    projected, bestIou, bestCoverage);
                    }
                }
                if (result.status == Status::Ok) {
                    pointEstimates_.clear();
                    if (estimateEnabled) {
                        const auto& detections = pending_->frame.detections;
                        std::size_t testedSigns=0;
                        for (std::size_t i=0;i<detections.size() && pointEstimates_.size()<4 && testedSigns<8;++i) {
                            if (detections[i].classId!=1) continue;
                            ++testedSigns;
                            bool matched=false,ambiguous=false;
                            for (const auto& match:result.matches)
                                if (match.detectionIndex==i) matched=true;
                            for (std::size_t j=0;j<detections.size();++j) {
                                if (i==j || detections[j].classId!=1 || !validRect(detections[j].bounds)) continue;
                                const auto& a=detections[i].bounds;const auto& b=detections[j].bounds;
                                if (a.left<b.right && b.left<a.right && a.top<b.bottom && b.top<a.bottom) ambiguous=true;
                            }
                            if (matched || ambiguous) continue;
                            SignPointEstimate estimate;
                            if (estimateSignFromPoints(found->camera,pending_->frame,*found->lidar,
                                                       detections[i],nowSim,estimate)) {
                                pointEstimates_.push_back(estimate);
                                std::printf("[F1 SIGN ESTIMATE] seq=%llu support=%zu approx_distance=%.1fm confidence=%.2f\n",
                                            (unsigned long long)pending_->frame.sequence,estimate.support,
                                            estimate.distance,estimate.confidence);
                            }
                        }
                        pointEstimateTime_=found->camera.timestamp;
                        pointEstimateWall_=std::chrono::steady_clock::now();
                    }
                    std::vector<Cluster> fresh;
                    for (const auto& match : result.matches) {
                        auto cluster = found->lidar->clusters[match.clusterIndex];
                        const auto& detection = pending_->frame.detections[match.detectionIndex];
                        cluster.classId = detection.classId;
                        cluster.confidence = detection.confidence;
                        fresh.push_back(cluster);
                    }
                    if (holdEnabled) {
                        mergeHeld(fresh, found->camera.timestamp);
                    } else {
                        displayed_.insert(displayed_.end(), fresh.begin(), fresh.end());
                        if (!displayed_.empty()) {
                            displaySimTime_ = found->camera.timestamp;
                            displayWallTime_ = std::chrono::steady_clock::now(); displayValid_ = true;
                        }
                    }
                }
                const char* status = result.status == Status::Ok ? "ok" :
                    result.status == Status::Stale ? "stale" :
                    result.status == Status::FrameMismatch ? "frame_mismatch" : "invalid";
                std::printf("[F1 FUSION] seq=%llu detections=%zu clusters=%zu matches=%zu "
                            "status=%s camera_age_ms=%.1f lidar_skew_ms=%.1f\n",
                            static_cast<unsigned long long>(pending_->frame.sequence), pending_->frame.detections.size(),
                            found->lidar->clusters.size(), result.matches.size(), status,
                            (nowSim - found->camera.timestamp) * 1000.0,
                            std::abs(found->camera.timestamp - found->lidar->timestamp) * 1000.0);
                pending_.reset(); std::fflush(stdout);
            }
        }
        if (holdEnabled) expireHeld(nowSim);
        if (!holdEnabled && displayValid_ && (!std::isfinite(nowSim) || nowSim < displaySimTime_ ||
            nowSim - displaySimTime_ > kMaxAge ||
            std::chrono::steady_clock::now() - displayWallTime_ > std::chrono::milliseconds(500))) {
            displayed_.clear(); displayValid_ = false;
        }
#else
        (void) nowSim;
#endif
    }

    const std::vector<Cluster>& displayed() const noexcept { return displayed_; }
    const std::vector<SignPointEstimate>& signPointEstimates() const noexcept { return pointEstimates_; }

private:
    static constexpr double kMaxAge = 0.35;
    // Short visual hold only: association itself still uses kMaxAge and
    // maxSensorSkew. Never use these held boxes as control inputs.
    static constexpr double kHoldSimSeconds = 0.8;
    static constexpr auto kHoldWall = std::chrono::milliseconds(800);
    static constexpr double kMergeDistanceSquared = 0.25;
    struct Held {
        Cluster cluster;
        double timestamp;
        std::chrono::steady_clock::time_point wall;
    };
    static bool multiclassEnabled() noexcept {
        const char* v = std::getenv("F1_FUSION_MULTICLASS");
        return v && std::strcmp(v, "1") == 0;
    }
    static Point3 centre(const Cluster& c) noexcept {
        Point3 p{};
        for (const auto& corner : c.corners) {
            p.x += corner.x / 8; p.y += corner.y / 8; p.z += corner.z / 8;
        }
        return p;
    }
    void expireHeld(double nowSim) {
        const auto now = std::chrono::steady_clock::now();
        held_.erase(std::remove_if(held_.begin(), held_.end(), [&](const Held& h) {
            return !std::isfinite(nowSim) || nowSim < h.timestamp - 1e-6 ||
                nowSim - h.timestamp > kHoldSimSeconds || now - h.wall > kHoldWall;
        }), held_.end());
        displayed_.clear();
        for (const auto& h : held_) displayed_.push_back(h.cluster);
    }
    void mergeHeld(const std::vector<Cluster>& fresh, double timestamp) {
        const auto wall = std::chrono::steady_clock::now();
        std::vector<bool> used(held_.size(), false);
        for (const auto& cluster : fresh) {
            const auto a = centre(cluster);
            std::size_t best = held_.size();
            double bestDistance = kMergeDistanceSquared;
            for (std::size_t i = 0; i < held_.size(); ++i) {
                if (used[i] || held_[i].cluster.classId != cluster.classId) continue;
                const auto b = centre(held_[i].cluster);
                const double dx=a.x-b.x, dy=a.y-b.y, dz=a.z-b.z;
                const double distance = dx*dx + dy*dy + dz*dz;
                if (std::isfinite(distance) && distance < bestDistance) {
                    best = i; bestDistance = distance;
                }
            }
            if (best < held_.size()) {
                held_[best] = {cluster, timestamp, wall}; used[best] = true;
            } else if (held_.size() < 16) {
                held_.push_back({cluster, timestamp, wall}); used.push_back(true);
            }
        }
    }
    std::vector<Held> held_;
    struct Pending { DetectionFrame frame; std::chrono::steady_clock::time_point arrival; };
    static void selectScan(Entry& entry, const std::shared_ptr<const ClusterFrame>& scan) {
        const double skew = std::abs(entry.camera.timestamp - scan->timestamp);
        if (skew <= Options{}.maxSensorSkew &&
            (!entry.lidar || skew < std::abs(entry.camera.timestamp - entry.lidar->timestamp)))
            entry.lidar = scan;
    }
    void error(const char* message) { std::fprintf(stderr, "[F1 FUSION] disabled: %s\n", message); }
    bool enabled_ = false, started_ = false, displayValid_ = false;
    int fd_ = -1;
    std::uint64_t generation_ = 1;
    std::uint64_t lastSequence_ = 0;
    std::string token_;
    std::deque<Entry> entries_;
    std::deque<std::shared_ptr<const ClusterFrame>> scans_;
    std::optional<Pending> pending_;
    std::uint64_t lastScanSequence_ = 0;
    std::vector<Cluster> displayed_;
    std::vector<SignPointEstimate> pointEstimates_;
    double pointEstimateTime_ = -1.0;
    std::chrono::steady_clock::time_point pointEstimateWall_{};
    double displaySimTime_ = 0;
    std::chrono::steady_clock::time_point displayWallTime_{};
};

}  // namespace f1::fusion
