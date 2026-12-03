#pragma once

#include "mini_ros/Messages.h"

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mini_ros {

class TopicChannelBase {
public:
    virtual ~TopicChannelBase() = default;
    virtual void dispatchAll() = 0;
    virtual void clear() = 0;
};

template <typename MsgT>
class TopicChannel : public TopicChannelBase {
public:
    using Callback = std::function<void(const MsgT&)>;

    void publish(const MsgT& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.size() >= max_queue_size_) {
            queue_.pop_front();
        }
        queue_.push_back(msg);
    }

    uint64_t addSubscriber(Callback cb, size_t queue_size) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_size > max_queue_size_) {
            max_queue_size_ = queue_size;
        }
        uint64_t id = next_sub_id_++;
        subscribers_.push_back({id, std::move(cb)});
        return id;
    }

    void removeSubscriber(uint64_t id) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = subscribers_.begin(); it != subscribers_.end(); ++it) {
            if (it->id == id) {
                subscribers_.erase(it);
                break;
            }
        }
    }

    void setMaxQueueSize(size_t queue_size) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_size > 0) {
            max_queue_size_ = queue_size;
        }
    }

    void dispatchAll() override {
        std::deque<MsgT> local_queue;
        std::vector<Callback> local_cbs;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (queue_.empty() || subscribers_.empty()) {
                queue_.clear();
                return;
            }
            local_queue.swap(queue_);
            local_cbs.reserve(subscribers_.size());
            for (const auto& s : subscribers_) {
                local_cbs.push_back(s.cb);
            }
        }
        for (const auto& msg : local_queue) {
            for (const auto& cb : local_cbs) {
                cb(msg);
            }
        }
    }

    void clear() override {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.clear();
    }

private:
    struct SubEntry {
        uint64_t id;
        Callback cb;
    };

    mutable std::mutex mutex_;
    size_t max_queue_size_ = 16;
    uint64_t next_sub_id_ = 1;
    std::deque<MsgT> queue_;
    std::vector<SubEntry> subscribers_;
};

class TopicBus {
public:
    template <typename MsgT>
    std::shared_ptr<TopicChannel<MsgT>> getOrCreateChannel(const std::string& topic) {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = channels_.find(topic);
        if (it != channels_.end()) {
            return std::dynamic_pointer_cast<TopicChannel<MsgT>>(it->second);
        }
        auto ch = std::make_shared<TopicChannel<MsgT>>();
        channels_.emplace(topic, ch);
        return ch;
    }

    void spinOnce() {
        std::vector<std::shared_ptr<TopicChannelBase>> snapshot;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            snapshot.reserve(channels_.size());
            for (const auto& kv : channels_) {
                snapshot.push_back(kv.second);
            }
        }
        for (const auto& ch : snapshot) {
            ch->dispatchAll();
        }
    }

    void clearQueues() {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& kv : channels_) {
            kv.second->clear();
        }
    }

    void setSimTime(double t) { sim_time_sec_.store(t, std::memory_order_relaxed); }
    double simTime() const { return sim_time_sec_.load(std::memory_order_relaxed); }

private:
    mutable std::mutex mutex_;
    std::unordered_map<std::string, std::shared_ptr<TopicChannelBase>> channels_;
    std::atomic<double> sim_time_sec_{0.0};
};

template <typename MsgT>
class Publisher {
public:
    Publisher() = default;
    explicit Publisher(std::shared_ptr<TopicChannel<MsgT>> channel) : channel_(std::move(channel)) {}

    void publish(const MsgT& msg) const {
        if (channel_) {
            channel_->publish(msg);
        }
    }

    explicit operator bool() const { return static_cast<bool>(channel_); }

private:
    std::shared_ptr<TopicChannel<MsgT>> channel_;
};

class Subscriber {
public:
    Subscriber() = default;
    Subscriber(std::function<void()> unsubscribe_fn) : unsubscribe_fn_(std::move(unsubscribe_fn)) {}
    Subscriber(const Subscriber&) = delete;
    Subscriber& operator=(const Subscriber&) = delete;
    Subscriber(Subscriber&& other) noexcept : unsubscribe_fn_(std::move(other.unsubscribe_fn_)) {
        other.unsubscribe_fn_ = nullptr;
    }
    Subscriber& operator=(Subscriber&& other) noexcept {
        if (this != &other) {
            shutdown();
            unsubscribe_fn_ = std::move(other.unsubscribe_fn_);
            other.unsubscribe_fn_ = nullptr;
        }
        return *this;
    }
    ~Subscriber() { shutdown(); }

    void shutdown() {
        if (unsubscribe_fn_) {
            unsubscribe_fn_();
            unsubscribe_fn_ = nullptr;
        }
    }

private:
    std::function<void()> unsubscribe_fn_;
};

class NodeHandle {
public:
    explicit NodeHandle(std::shared_ptr<TopicBus> bus) : bus_(std::move(bus)) {}

    template <typename MsgT>
    Publisher<MsgT> advertise(const std::string& topic, size_t queue_size = 10) {
        auto ch = bus_->getOrCreateChannel<MsgT>(topic);
        if (ch) ch->setMaxQueueSize(queue_size);
        return Publisher<MsgT>(ch);
    }

    template <typename MsgT>
    Subscriber subscribe(const std::string& topic, size_t queue_size,
                           std::function<void(const MsgT&)> cb) {
        auto ch = bus_->getOrCreateChannel<MsgT>(topic);
        if (!ch) return Subscriber{};
        uint64_t id = ch->addSubscriber(std::move(cb), queue_size);
        std::weak_ptr<TopicChannel<MsgT>> weak_ch = ch;
        return Subscriber([weak_ch, id]() {
            if (auto locked = weak_ch.lock()) {
                locked->removeSubscriber(id);
            }
        });
    }

    Time now() const { return Time::fromSec(bus_ ? bus_->simTime() : 0.0); }

private:
    std::shared_ptr<TopicBus> bus_;
};

}  // namespace mini_ros
