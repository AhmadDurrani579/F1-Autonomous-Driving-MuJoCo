#include "sensors/SegmentationBoundingBoxes.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

static void require(bool value, const char* what) {
    if (!value) { std::cerr << "FAIL: " << what << '\n'; std::exit(1); }
    std::cout << "PASS: " << what << '\n';
}

int main() {
    constexpr int width = 6, height = 4;
    std::vector<std::uint8_t> rgba(width * height * 4, 0);
    std::vector<int> mapping(300, -1);
    mapping[0] = 0;
    mapping[258] = 0;
    mapping[12] = 1;

    auto put = [&](int x, int y, std::uint32_t id) {
        const std::size_t i = (y * width + x) * 4;
        rgba[i] = id & 255;
        rgba[i + 1] = (id >> 8) & 255;
        rgba[i + 2] = (id >> 16) & 255;
        rgba[i + 3] = 17;
    };

    put(1, 0, 1);       // geom 0, instance 0
    put(4, 2, 259);     // geom 258, same instance; uses second byte
    put(5, 3, 13);      // geom 12, instance 1
    put(0, 3, 3000);    // unknown segmentation ID
    put(3, 1, 2);       // known geom deliberately ignored

    const auto boxes = f1::segmentationBoundingBoxes(rgba, width, height, mapping, 3);
    require(boxes.size() == 2, "Two visible instances; hidden instance omitted");
    require(boxes[0].instance == 0 && boxes[0].left == 1 && boxes[0].top == 0 &&
            boxes[0].right == 5 && boxes[0].bottom == 3 && boxes[0].visiblePixels == 2,
            "Multiple geom IDs combined into one visible box");
    require(boxes[1].instance == 1 && boxes[1].left == 5 && boxes[1].top == 3 &&
            boxes[1].right == 6 && boxes[1].bottom == 4 && boxes[1].visiblePixels == 1,
            "Image-edge box uses exclusive bounds");
    const auto n = f1::normalizeSegmentationBox(boxes[0], width, height);
    require(std::abs(n.cx - 0.5) < 1e-12 && std::abs(n.cy - 0.375) < 1e-12 &&
            std::abs(n.width - 2.0/3.0) < 1e-12 && std::abs(n.height - 0.75) < 1e-12,
            "YOLO normalized coordinates");

    bool invalid = false;
    try { (void)f1::segmentationBoundingBoxes({}, width, height, mapping, 3); }
    catch (const std::invalid_argument&) { invalid = true; }
    require(invalid, "Malformed pixel buffer rejected");
    invalid = false;
    mapping[0] = 3;
    try { (void)f1::segmentationBoundingBoxes(rgba, width, height, mapping, 3); }
    catch (const std::invalid_argument&) { invalid = true; }
    require(invalid, "Out-of-range instance mapping rejected");
    invalid = false;
    try { (void)f1::normalizeSegmentationBox({0, 0, 0, 7, 1, 1}, width, height); }
    catch (const std::invalid_argument&) { invalid = true; }
    require(invalid, "Out-of-image box rejected");
    std::cout << "\nSEGMENTATION BOUNDING BOX TEST PASSED\n";
}
