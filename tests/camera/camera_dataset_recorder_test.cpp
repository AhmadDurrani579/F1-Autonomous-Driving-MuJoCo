#include "CameraDatasetRecorder.h"
#include <cassert>
#include <chrono>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const std::filesystem::path root(argv[1]);
    const auto session = root / "session";
    const std::vector<std::uint8_t> frame{1,2,3,4,5,6,7,8,9,10,11,12};
    f1::CameraDatasetRecorder recorder(session, 2, 2, 2);
    assert(!recorder.submit({}, 1.0, 1));
    assert(!recorder.submit(frame, std::numeric_limits<double>::quiet_NaN(), 1));
    bool accepted = false;
    for (int i = 0; i < 10000 && !accepted; ++i) {
        accepted = recorder.submit(frame, 1.25, 42);
        if (!accepted) std::this_thread::yield();
    }
    assert(accepted);
    recorder.stop();
    auto stats = recorder.stats();
    assert(stats.accepted == 1 && stats.written == 1 && stats.failed == 0);
    assert(stats.rejected == 2);
    assert(!recorder.submit(frame, 1.3, 43));
    std::ifstream image(session / "frame_1.ppm", std::ios::binary);
    std::string bytes((std::istreambuf_iterator<char>(image)), {});
    const std::string header = "P6\n2 2\n255\n";
    assert(bytes.size() == header.size() + frame.size());
    assert(bytes.substr(0, header.size()) == header);
    for (std::size_t i = 0; i < frame.size(); ++i)
        assert(static_cast<std::uint8_t>(bytes[header.size() + i]) == frame[i]);
    std::ifstream manifest(session / "frames.csv");
    std::string csv((std::istreambuf_iterator<char>(manifest)), {});
    assert(csv.find("frame_1.ppm,42,1.25,2,2") != std::string::npos);
    bool existing = false;
    try { f1::CameraDatasetRecorder duplicate(session, 2, 2); }
    catch (const std::runtime_error&) { existing = true; }
    assert(existing);
    std::cout << "PASS: validation, background write, RGB integrity, metadata, drain, session protection\n";
}
