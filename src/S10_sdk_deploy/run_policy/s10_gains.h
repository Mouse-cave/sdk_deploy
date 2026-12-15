#pragma once

namespace s10 {
struct PolicyGains {
    float kp[4];
    float kd[4];
};

// Keep edits to the per-leg defaults independent of Eigen and ONNX.
extern const PolicyGains gains;
}  // namespace s10
