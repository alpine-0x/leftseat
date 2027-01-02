#include "leftseat/pilot/executive/bt.hpp"

#include "leftseat/pilot/executive/blackboard.hpp"

#include <algorithm>

namespace leftseat::pilot::executive {

const char* status_to_string(Status s) noexcept {
    switch (s) {
        case Status::SUCCESS:
            return "SUCCESS";
        case Status::FAILURE:
            return "FAILURE";
        case Status::RUNNING:
            return "RUNNING";
    }
    return "RUNNING";
}

BTNode::BTNode(std::string name_in) : name(std::move(name_in)) {}

void BTNode::reset() {
    last_status.reset();
}

std::vector<std::string> BTNode::active_path() const {
    return {name};
}

Condition::Condition(std::string name_in, std::function<bool(PilotBlackboard&)> predicate)
    : BTNode(std::move(name_in)), predicate_(std::move(predicate)) {}

Status Condition::tick(PilotBlackboard& bb) {
    last_status = predicate_(bb) ? Status::SUCCESS : Status::FAILURE;
    return *last_status;
}

Action::Action(
    std::string name_in,
    std::function<Status(PilotBlackboard&)> fn,
    std::function<void()> on_reset)
    : BTNode(std::move(name_in)), fn_(std::move(fn)), on_reset_(std::move(on_reset)) {}

BTNodePtr Action::make_void(
    std::string name_in,
    std::function<void(PilotBlackboard&)> fn,
    std::function<void()> on_reset) {
    return std::make_shared<Action>(
        std::move(name_in),
        [fn = std::move(fn)](PilotBlackboard& bb) {
            fn(bb);
            return Status::SUCCESS;
        },
        std::move(on_reset));
}

Status Action::tick(PilotBlackboard& bb) {
    last_status = fn_(bb);
    return *last_status;
}

void Action::reset() {
    BTNode::reset();
    if (on_reset_) {
        on_reset_();
    }
}

WaitDuration::WaitDuration(std::string name_in, double duration_s_in)
    : BTNode(std::move(name_in)), duration_s(duration_s_in) {}

Status WaitDuration::tick(PilotBlackboard& bb) {
    const double now = bb.sensors.sim_time_s;
    if (!start_t_.has_value()) {
        start_t_ = now;
    }
    if (now - *start_t_ >= duration_s) {
        start_t_.reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }
    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void WaitDuration::reset() {
    BTNode::reset();
    start_t_.reset();
}

Sequence::Sequence(std::string name_in, std::vector<BTNodePtr> children_in, BtMemoryPolicy memory_policy)
    : BTNode(std::move(name_in)),
      children(std::move(children_in)),
      memory(memory_policy == BtMemoryPolicy::WITH_MEMORY) {}

Status Sequence::tick(PilotBlackboard& bb) {
    const std::size_t start_idx = memory ? idx_ : 0U;
    for (std::size_t i = start_idx; i < children.size(); ++i) {
        const auto& child = children[i];
        active_child_ = child;
        const Status status = child->tick(bb);
        if (status == Status::RUNNING) {
            if (memory) {
                idx_ = i;
            }
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
        if (status == Status::FAILURE) {
            idx_ = 0;
            if (!memory) {
                for (std::size_t j = i + 1; j < children.size(); ++j) {
                    children[j]->reset();
                }
            }
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
    }
    idx_ = 0;
    last_status = Status::SUCCESS;
    return Status::SUCCESS;
}

void Sequence::reset() {
    BTNode::reset();
    idx_ = 0;
    active_child_.reset();
    for (const auto& child : children) {
        child->reset();
    }
}

std::vector<std::string> Sequence::active_path() const {
    if (active_child_) {
        std::vector<std::string> out = {name};
        auto sub = active_child_->active_path();
        out.insert(out.end(), sub.begin(), sub.end());
        return out;
    }
    return {name};
}

Selector::Selector(std::string name_in, std::vector<BTNodePtr> children_in, BtMemoryPolicy memory_policy)
    : BTNode(std::move(name_in)),
      children(std::move(children_in)),
      memory(memory_policy == BtMemoryPolicy::WITH_MEMORY) {}

Status Selector::tick(PilotBlackboard& bb) {
    const std::size_t start_idx = memory ? idx_ : 0U;
    for (std::size_t i = start_idx; i < children.size(); ++i) {
        const auto& child = children[i];
        active_child_ = child;
        const Status status = child->tick(bb);
        if (status == Status::RUNNING) {
            if (memory) {
                idx_ = i;
            } else {
                for (std::size_t j = i + 1; j < children.size(); ++j) {
                    children[j]->reset();
                }
            }
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
        if (status == Status::SUCCESS) {
            idx_ = 0;
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
    }
    idx_ = 0;
    last_status = Status::FAILURE;
    return Status::FAILURE;
}

void Selector::reset() {
    BTNode::reset();
    idx_ = 0;
    active_child_.reset();
    for (const auto& child : children) {
        child->reset();
    }
}

std::vector<std::string> Selector::active_path() const {
    if (active_child_) {
        std::vector<std::string> out = {name};
        auto sub = active_child_->active_path();
        out.insert(out.end(), sub.begin(), sub.end());
        return out;
    }
    return {name};
}

Parallel::Parallel(
    std::string name_in,
    std::vector<BTNodePtr> children_in,
    std::optional<std::size_t> success_threshold_in,
    std::size_t failure_threshold_in)
    : BTNode(std::move(name_in)),
      children(std::move(children_in)),
      success_threshold(success_threshold_in.value_or(children.size())),
      failure_threshold(failure_threshold_in) {}

Status Parallel::tick(PilotBlackboard& bb) {
    std::size_t successes = 0;
    std::size_t failures = 0;
    for (const auto& child : children) {
        const Status st = child->tick(bb);
        if (st == Status::SUCCESS) {
            ++successes;
        } else if (st == Status::FAILURE) {
            ++failures;
        }
    }
    if (failures >= failure_threshold) {
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }
    if (successes >= success_threshold) {
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }
    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void Parallel::reset() {
    BTNode::reset();
    for (const auto& child : children) {
        child->reset();
    }
}

Inverter::Inverter(std::string name_in, BTNodePtr child_in)
    : BTNode(std::move(name_in)), child(std::move(child_in)) {}

Status Inverter::tick(PilotBlackboard& bb) {
    const Status st = child->tick(bb);
    if (st == Status::SUCCESS) {
        last_status = Status::FAILURE;
    } else if (st == Status::FAILURE) {
        last_status = Status::SUCCESS;
    } else {
        last_status = Status::RUNNING;
    }
    return *last_status;
}

void Inverter::reset() {
    BTNode::reset();
    child->reset();
}

std::vector<std::string> Inverter::active_path() const {
    std::vector<std::string> out = {name};
    auto sub = child->active_path();
    out.insert(out.end(), sub.begin(), sub.end());
    return out;
}

Succeeder::Succeeder(std::string name_in, BTNodePtr child_in)
    : BTNode(std::move(name_in)), child(std::move(child_in)) {}

Status Succeeder::tick(PilotBlackboard& bb) {
    const Status st = child->tick(bb);
    last_status = (st == Status::RUNNING) ? Status::RUNNING : Status::SUCCESS;
    return *last_status;
}

void Succeeder::reset() {
    BTNode::reset();
    child->reset();
}

std::vector<std::string> Succeeder::active_path() const {
    std::vector<std::string> out = {name};
    auto sub = child->active_path();
    out.insert(out.end(), sub.begin(), sub.end());
    return out;
}

Timeout::Timeout(std::string name_in, BTNodePtr child_in, double duration_s_in)
    : BTNode(std::move(name_in)), child(std::move(child_in)), duration_s(duration_s_in) {}

Status Timeout::tick(PilotBlackboard& bb) {
    const double now = bb.sensors.sim_time_s;
    if (!start_t_.has_value()) {
        start_t_ = now;
    }
    const Status st = child->tick(bb);
    if (st != Status::RUNNING) {
        start_t_.reset();
        last_status = st;
        return st;
    }
    if (now - *start_t_ >= duration_s) {
        child->reset();
        start_t_.reset();
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }
    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void Timeout::reset() {
    BTNode::reset();
    start_t_.reset();
    child->reset();
}

std::vector<std::string> Timeout::active_path() const {
    std::vector<std::string> out = {name};
    auto sub = child->active_path();
    out.insert(out.end(), sub.begin(), sub.end());
    return out;
}

Retry::Retry(std::string name_in, BTNodePtr child_in, int max_attempts_in)
    : BTNode(std::move(name_in)), child(std::move(child_in)), max_attempts(std::max(1, max_attempts_in)) {}

Status Retry::tick(PilotBlackboard& bb) {
    const Status st = child->tick(bb);
    if (st == Status::SUCCESS) {
        attempts_ = 0;
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }
    if (st == Status::RUNNING) {
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    ++attempts_;
    child->reset();
    if (attempts_ >= max_attempts) {
        attempts_ = 0;
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }
    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void Retry::reset() {
    BTNode::reset();
    attempts_ = 0;
    child->reset();
}

std::vector<std::string> Retry::active_path() const {
    std::vector<std::string> out = {name};
    auto sub = child->active_path();
    out.insert(out.end(), sub.begin(), sub.end());
    return out;
}

}  // namespace leftseat::pilot::executive
