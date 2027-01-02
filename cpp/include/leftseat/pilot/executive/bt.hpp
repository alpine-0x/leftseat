#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::pilot::executive {

struct PilotBlackboard;

enum class BtMemoryPolicy : std::uint8_t {
    STATELESS = 0,
    WITH_MEMORY = 1,
};

enum class Status {
    SUCCESS,
    FAILURE,
    RUNNING,
};

[[nodiscard]] const char* status_to_string(Status s) noexcept;

class BTNode {
public:
    explicit BTNode(std::string node_name);
    virtual ~BTNode() = default;

    BTNode(const BTNode&) = delete;
    BTNode& operator=(const BTNode&) = delete;

    virtual Status tick(PilotBlackboard& bb) = 0;

    virtual void reset();

    [[nodiscard]] virtual std::vector<std::string> active_path() const;

    std::string name;
    std::optional<Status> last_status;
};

using BTNodePtr = std::shared_ptr<BTNode>;

class Condition : public BTNode {
public:
    Condition(std::string name, std::function<bool(PilotBlackboard&)> predicate);
    Status tick(PilotBlackboard& bb) override;

private:
    std::function<bool(PilotBlackboard&)> predicate_;
};

class Action : public BTNode {
public:
    Action(
        std::string name,
        std::function<Status(PilotBlackboard&)> fn,
        std::function<void()> on_reset = {});

    // Convenience overload matching void action (treated as SUCCESS)
    static BTNodePtr make_void(
        std::string name,
        std::function<void(PilotBlackboard&)> fn,
        std::function<void()> on_reset = {});

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    std::function<Status(PilotBlackboard&)> fn_;
    std::function<void()> on_reset_;
};

class WaitDuration : public BTNode {
public:
    WaitDuration(std::string name, double duration_s);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double duration_s = 0.0;

private:
    std::optional<double> start_t_;
};

class Sequence : public BTNode {
public:
    Sequence(
        std::string name,
        std::vector<BTNodePtr> children,
        BtMemoryPolicy memory_policy = BtMemoryPolicy::WITH_MEMORY);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;
    [[nodiscard]] std::vector<std::string> active_path() const override;

    std::vector<BTNodePtr> children;
    bool memory = true;

private:
    std::size_t idx_ = 0;
    BTNodePtr active_child_;
};

class Selector : public BTNode {
public:
    Selector(
        std::string name,
        std::vector<BTNodePtr> children,
        BtMemoryPolicy memory_policy = BtMemoryPolicy::STATELESS);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;
    [[nodiscard]] std::vector<std::string> active_path() const override;

    std::vector<BTNodePtr> children;
    bool memory = false;

private:
    std::size_t idx_ = 0;
    BTNodePtr active_child_;
};

class Parallel : public BTNode {
public:
    Parallel(
        std::string name,
        std::vector<BTNodePtr> children,
        std::optional<std::size_t> success_threshold = std::nullopt,
        std::size_t failure_threshold = 1);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    std::vector<BTNodePtr> children;
    std::size_t success_threshold = 0;
    std::size_t failure_threshold = 1;
};

class Inverter : public BTNode {
public:
    Inverter(std::string name, BTNodePtr child);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;
    [[nodiscard]] std::vector<std::string> active_path() const override;

    BTNodePtr child;
};

class Succeeder : public BTNode {
public:
    Succeeder(std::string name, BTNodePtr child);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;
    [[nodiscard]] std::vector<std::string> active_path() const override;

    BTNodePtr child;
};

class Timeout : public BTNode {
public:
    Timeout(std::string name, BTNodePtr child, double duration_s);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;
    [[nodiscard]] std::vector<std::string> active_path() const override;

    BTNodePtr child;
    double duration_s = 0.0;

private:
    std::optional<double> start_t_;
};

class Retry : public BTNode {
public:
    Retry(std::string name, BTNodePtr child, int max_attempts);
    Status tick(PilotBlackboard& bb) override;
    void reset() override;
    [[nodiscard]] std::vector<std::string> active_path() const override;

    BTNodePtr child;
    int max_attempts = 1;

private:
    int attempts_ = 0;
};

}  // namespace leftseat::pilot::executive
