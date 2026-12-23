// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// One reusable worker for independent public reads. A ticket owns the lifetime
// of borrowed callback state and always waits before that state can retire.
#pragma once
#include <condition_variable>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace ovr::source {
class ReadWorker {
public:
    class Ticket {
    public:
        Ticket() = default;
        Ticket(const Ticket&) = delete;
        Ticket& operator=(const Ticket&) = delete;
        Ticket(Ticket&& other) noexcept : owner_(std::exchange(other.owner_, nullptr)) {}
        Ticket& operator=(Ticket&& other) noexcept {
            if (this != &other) {
                discard();
                owner_ = std::exchange(other.owner_, nullptr);
            }
            return *this;
        }
        ~Ticket() { discard(); }
        explicit operator bool() const { return owner_ != nullptr; }
        void wait() {
            if (auto* owner = std::exchange(owner_, nullptr)) owner->finish(true);
        }
    private:
        friend class ReadWorker;
        explicit Ticket(ReadWorker* owner) : owner_(owner) {}
        void discard() noexcept {
            if (auto* owner = std::exchange(owner_, nullptr)) owner->finish(false);
        }
        ReadWorker* owner_{};
    };

    ReadWorker() : thread_([this] { run(); }) {}
    ReadWorker(const ReadWorker&) = delete;
    ReadWorker& operator=(const ReadWorker&) = delete;
    ~ReadWorker() {
        {
            std::lock_guard lock(mutex_);
            stopping_ = true;
        }
        condition_.notify_all();
        thread_.join();
    }
    // The worker must outlive its tickets. start borrows context until the
    // ticket waits or retires; it creates no per-read thread or task allocation.
    Ticket start(void (*callback)(void*), void* context) {
        if (!callback) throw std::invalid_argument("Missing read callback");
        {
            std::lock_guard lock(mutex_);
            if (state_ != State::Idle || stopping_)
                throw std::logic_error("Read worker already borrowed");
            callback_ = callback;
            context_ = context;
            state_ = State::Pending;
        }
        condition_.notify_all();
        return Ticket(this);
    }
private:
    enum class State { Idle, Pending, Running, Done };
    void finish(bool rethrow) {
        std::exception_ptr error;
        {
            std::unique_lock lock(mutex_);
            condition_.wait(lock, [this] { return state_ == State::Done; });
            error = std::exchange(error_, {});
            state_ = State::Idle;
        }
        if (rethrow && error) std::rethrow_exception(error);
    }
    void run() {
        std::unique_lock lock(mutex_);
        for (;;) {
            condition_.wait(lock, [this] { return stopping_ || state_ == State::Pending; });
            if (state_ != State::Pending) return;
            const auto callback = callback_;
            void* context = context_;
            state_ = State::Running;
            lock.unlock();
            std::exception_ptr error;
            try { callback(context); }
            catch (...) { error = std::current_exception(); }
            lock.lock();
            callback_ = nullptr;
            context_ = nullptr;
            error_ = std::move(error);
            state_ = State::Done;
            condition_.notify_all();
        }
    }
    std::mutex mutex_;
    std::condition_variable condition_;
    State state_{State::Idle};
    bool stopping_{};
    void (*callback_)(void*){};
    void* context_{};
    std::exception_ptr error_;
    std::thread thread_;
};
} // namespace ovr::source
