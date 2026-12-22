#include "physts_log.h"

#include <pthread.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace maburgs {

namespace {

uint64_t steady_ms() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
}

}  // namespace

PhystsLog::PhystsLog(int hunt_card, std::string page, int max_mb)
    : page_(std::move(page)), hunt_card_(hunt_card), max_mb_(max_mb) {
  pending_.reserve(4096);
}

void PhystsLog::set_dir(const std::string& dir) {
  dir_ = dir;
  armed_.store(true, std::memory_order_release);
}

PhystsLog::~PhystsLog() { shutdown(); }

void PhystsLog::start_thread() {
  thr_ = std::thread([this] {
    pthread_setname_np(pthread_self(), "mbr-physts");
    ::setpriority(PRIO_PROCESS, static_cast<id_t>(::syscall(SYS_gettid)), 19);
    for (;;) {
      {
        std::unique_lock<std::mutex> lk(mx_);
        cv_.wait_for(lk, std::chrono::milliseconds(200), [this] { return quit_; });
        if (quit_) break;
      }
      service(steady_ms());
    }
  });
}

void PhystsLog::shutdown() {
  if (shut_) return;
  shut_ = true;
  {
    std::lock_guard<std::mutex> lk(mx_);
    quit_ = true;
  }
  cv_.notify_all();
  if (thr_.joinable()) thr_.join();
  service(steady_ms());
  if (f_) {
    sync_now();
    std::fclose(f_);
    f_ = nullptr;
  }
}

void PhystsLog::push(const PhystsSample& s) {
  if (!armed_.load(std::memory_order_acquire)) return;
  std::lock_guard<std::mutex> lk(mx_);
  if (pending_.size() >= kMaxPending) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  pending_.push_back(s);
}

bool PhystsLog::try_open() {
  const std::string p = dir_ + "/physts.log";
  f_ = std::fopen(p.c_str(), "a");
  if (!f_) {
    std::fprintf(stderr, "physts_hunt: cannot open %s: %s -- not logging\n", p.c_str(),
                 std::strerror(errno));
    return false;
  }
  path_ = p;
  char hdr[200];
  const int n = std::snprintf(hdr, sizeof hdr, "physts 1 card=%d page=%s max_mb=%d\n", hunt_card_,
                              page_.c_str(), max_mb_);
  write_line(hdr, static_cast<size_t>(n));
  std::fprintf(stderr, "physts_hunt: writing %s\n", p.c_str());
  return true;
}

void PhystsLog::write_line(const char* s, size_t n) {
  if (!f_) return;
  if (std::fwrite(s, 1, n, f_) != n) {
    std::fprintf(stderr, "physts_hunt: write failed, log closed: %s\n", std::strerror(errno));
    std::fclose(f_);
    f_ = nullptr;
    capped_ = true;
    return;
  }
  bytes_ += n;
  dirty_ = true;
}

void PhystsLog::sync_now() {
  if (!f_ || !dirty_) return;
  std::fflush(f_);
  ::fsync(::fileno(f_));
  dirty_ = false;
}

bool PhystsLog::service(uint64_t now_ms) {
  std::vector<PhystsSample> batch;
  {
    std::lock_guard<std::mutex> lk(mx_);
    batch.swap(pending_);
  }
  if (capped_ || open_failed_ || !armed_.load(std::memory_order_acquire)) return false;
  if (!f_) {
    if (!try_open()) {
      open_failed_ = true;
      return false;
    }
    last_sync_ms_ = now_ms;
  }
  static const char kHex[] = "0123456789abcdef";
  const uint64_t cap = static_cast<uint64_t>(max_mb_) * 1024 * 1024;
  char line[192];
  bool wrote = false;
  for (const PhystsSample& s : batch) {
    int n = std::snprintf(line, sizeof line, "F %llu %u %u %u %u %u %u ",
                          static_cast<unsigned long long>(s.t_us), static_cast<unsigned>(s.card),
                          static_cast<unsigned>(s.crc), static_cast<unsigned>(s.rate),
                          static_cast<unsigned>(s.bw), static_cast<unsigned>(s.len),
                          static_cast<unsigned>(s.ch));
    const uint8_t rl = s.raw_len > 32 ? 32 : s.raw_len;
    for (uint8_t i = 0; i < rl; ++i) {
      line[n++] = kHex[s.raw[i] >> 4];
      line[n++] = kHex[s.raw[i] & 0xF];
    }
    line[n++] = '\n';
    write_line(line, static_cast<size_t>(n));
    wrote = true;
    last_t_us_ = s.t_us;
    if (!f_) return wrote;
    if (bytes_ >= cap) {
      const int m = std::snprintf(line, sizeof line, "X %llu cap\n",
                                  static_cast<unsigned long long>(s.t_us));
      write_line(line, static_cast<size_t>(m));
      sync_now();
      if (f_) std::fclose(f_);
      f_ = nullptr;
      capped_ = true;
      std::fprintf(stderr, "physts_hunt: %s reached max_mb %d, stopped\n", path_.c_str(), max_mb_);
      return wrote;
    }
  }
  const uint64_t d = dropped();
  if (d != dropped_logged_) {
    const int n = std::snprintf(line, sizeof line, "D %llu %llu\n",
                                static_cast<unsigned long long>(last_t_us_),
                                static_cast<unsigned long long>(d));
    write_line(line, static_cast<size_t>(n));
    dropped_logged_ = d;
  }
  if (now_ms - last_sync_ms_ >= static_cast<uint64_t>(kSyncMs)) {
    sync_now();
    last_sync_ms_ = now_ms;
  }
  return wrote;
}

}  // namespace maburgs
