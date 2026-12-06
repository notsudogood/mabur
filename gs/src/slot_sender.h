#pragma once
// Uplink-slot experiment: hands each RCF to its card at the host time the
// card's beacon grid picked (LinkCard::slot_submit_us), on its own thread
// so the core loop never sleeps for a slot. One pending frame per card:
// an RCF is state, so a newer one for the same window replaces the older
// (superseded counts it). The send itself is the card's
// send_control_slot (VO queue), outside the lock.
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

namespace maburgs {

class SlotSender {
 public:
  using SendFn = std::function<bool(int card, const std::vector<uint8_t>& frame)>;
  using Clock = std::chrono::steady_clock;

  explicit SlotSender(SendFn send) : send_(std::move(send)), th_([this] { run_(); }) {}
  ~SlotSender() {
    {
      std::lock_guard<std::mutex> lk(mu_);
      stop_ = true;
    }
    cv_.notify_all();
    th_.join();
  }
  SlotSender(const SlotSender&) = delete;
  SlotSender& operator=(const SlotSender&) = delete;

  // at_us: CLOCK_MONOTONIC microseconds (steady_clock), as mono_us().
  void post(int card, std::vector<uint8_t> frame, uint64_t at_us) {
    {
      std::lock_guard<std::mutex> lk(mu_);
      auto it = pending_.find(card);
      if (it != pending_.end()) ++superseded_;
      pending_[card] = Item{std::move(frame), at_us};
    }
    cv_.notify_all();
  }

  uint64_t sent() const { std::lock_guard<std::mutex> lk(mu_); return sent_; }
  uint64_t failed() const { std::lock_guard<std::mutex> lk(mu_); return failed_; }
  uint64_t superseded() const { std::lock_guard<std::mutex> lk(mu_); return superseded_; }
  // Sends handed to the card more than 200 us after their planned time
  // (the thread woke late): the bench's first suspect when RCFs miss the window.
  uint64_t late() const { std::lock_guard<std::mutex> lk(mu_); return late_; }

 private:
  struct Item {
    std::vector<uint8_t> frame;
    uint64_t at_us = 0;
  };
  static uint64_t now_us_() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                                     Clock::now().time_since_epoch())
                                     .count());
  }
  void run_() {
    std::unique_lock<std::mutex> lk(mu_);
    while (!stop_) {
      if (pending_.empty()) {
        cv_.wait(lk);
        continue;
      }
      auto first = pending_.begin();
      for (auto it = pending_.begin(); it != pending_.end(); ++it)
        if (it->second.at_us < first->second.at_us) first = it;
      const uint64_t at = first->second.at_us;
      const uint64_t now = now_us_();
      if (now + 50 < at) {
        cv_.wait_until(lk, Clock::time_point(std::chrono::microseconds(at - 50)));
        continue;  // re-pick: a post may have changed the earliest
      }
      while (now_us_() < at) {
      }  // the last <= 50 us: spin, the sleep cannot hit it
      const int card = first->first;
      Item item = std::move(first->second);
      pending_.erase(first);
      const bool late = now_us_() > item.at_us + 200;
      lk.unlock();
      const bool ok = send_(card, item.frame);
      lk.lock();
      if (ok) ++sent_; else ++failed_;
      if (late) ++late_;
    }
  }

  SendFn send_;
  mutable std::mutex mu_;
  std::condition_variable cv_;
  std::map<int, Item> pending_;
  bool stop_ = false;
  uint64_t sent_ = 0, failed_ = 0, superseded_ = 0, late_ = 0;
  std::thread th_;
};

}  // namespace maburgs
