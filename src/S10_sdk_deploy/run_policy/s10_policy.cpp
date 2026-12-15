#include "s10_policy_runner.hpp"

namespace s10 {
std::shared_ptr<PolicyRunnerBase> make_policy(const std::string &path) {
    return std::make_shared<S10PolicyRunner>("s10_policy", path);
}
}  // namespace s10
