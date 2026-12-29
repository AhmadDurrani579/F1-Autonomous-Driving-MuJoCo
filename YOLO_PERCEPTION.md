# F1 visual YOLO/LiDAR perception

Run `./scripts/f1-yolo` from this checkout after building the F1 MuJoCo Studio.
The three-class model is the specific checkpoint at `logs/camera/yolo-training/f1-three-class-pilot/weights/best.pt`.
The optional `F1_FUSION=0` fallback still requires its local validation scene.
The camera uses a 60-degree vertical field of view. The orange sign outline
is an approximate, visual-only point estimate; it is not a braking input.
Reliable detection at 60 m has not been established. The MuJoCo Studio
changes are maintained in the companion `feature/f1-rgb-yolo-perception`
branch; the two repositories must be built together.

A standalone point-estimate test can be run with:

```sh
clang++ -std=c++17 -I src/perception tests/camera/sign_point_estimate_test.cpp -o /tmp/f1-sign-test && /tmp/f1-sign-test
```
