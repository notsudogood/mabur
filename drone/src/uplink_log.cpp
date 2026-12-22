#include "uplink_log.h"

#include <dirent.h>
#include <pthread.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <chrono>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

namespace mabur {

namespace {

bool is_mountpoint(const std::string& mounts, const std::string& dir) {
  std::ifstream f(mounts);
  std::string line;
  while (std::getline(f, line)) {
    std::istringstream ss(line);
    std::string dev, mnt;
    if (ss >> dev >> mnt && mnt == dir) return true;
  }
  return false;
}

// One past the highest `uplink-NNNN.log` in dir (0 when there is none).
int next_index(const std::string& dir) {
  int hi = -1;
  if (DIR* dp = ::opendir(dir.c_str())) {
    while (dirent* e = ::readdir(dp)) {
      int n = -1;
      char tail[8] = {0};
      if (std::sscanf(e->d_name, "uplink-%d.%7s", &n, tail) == 2 && std::strcmp(tail, "log") == 0 &&
          n > hi)
        hi = n;
    }
    ::closedir(dp);
  }
  return hi + 1;
}

uint64_t steady_ms() {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count());
}

}  // namespace

UplinkLog::UplinkLog(const UplinkLogCfg& cfg, UplinkLogPaths paths)
    : cfg_(cfg), paths_(std::move(paths)) {
  pending_.reserve(256);
}

UplinkLog::~UplinkLog() { shutdown(); }

void UplinkLog::start_thread() {
  thr_ = std::thread([this] {
    pthread_setname_np(pthread_self(), "mbr-uplog");
    ::setpriority(PRIO_PROCESS, static_cast<id_t>(::syscall(SYS_gettid)), 19);
    for (;;) {
      {
        std::unique_lock<std::mutex> lk(mx_);
        cv_.wait_for(lk, std::chrono::milliseconds(500), [this] { return quit_; });
        if (quit_) break;
      }
      service(steady_ms());
    }
  });
}

void UplinkLog::shutdown() {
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

void UplinkLog::push(const UplinkSample& s) {
  std::lock_guard<std::mutex> lk(mx_);
  if (pending_.size() >= kMaxPending) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  pending_.push_back(s);
}

bool UplinkLog::try_open() {
  if (!is_mountpoint(paths_.mounts, cfg_.dir)) return false;
  char name[32];
  std::snprintf(name, sizeof name, "uplink-%04d.log", next_index(cfg_.dir));
  const std::string p = cfg_.dir + "/" + name;
  f_ = std::fopen(p.c_str(), "w");
  if (!f_) {
    std::fprintf(stderr, "maburd: uplink_log: cannot open %s: %s\n", p.c_str(), std::strerror(errno));
    return false;
  }
  path_ = p;
  char hdr[160];
  const int n = std::snprintf(hdr, sizeof hdr, "uplinklog 1 dir=%s max_mb=%d\n", cfg_.dir.c_str(),
                              cfg_.max_mb);
  write_line(hdr, static_cast<size_t>(n));
  std::fprintf(stderr, "maburd: uplink_log: writing %s\n", p.c_str());
  return true;
}

void UplinkLog::write_line(const char* s, size_t n) {
  if (!f_) return;
  if (std::fwrite(s, 1, n, f_) != n) {
    std::fprintf(stderr, "maburd: uplink_log: write failed, log closed: %s\n", std::strerror(errno));
    std::fclose(f_);
    f_ = nullptr;
    capped_ = true;  // a failing card: stop, as at the cap
    return;
  }
  bytes_ += n;
  dirty_ = true;
}

void UplinkLog::sync_now() {
  if (!f_ || !dirty_) return;
  std::fflush(f_);
  ::fsync(::fileno(f_));
  dirty_ = false;
}

bool UplinkLog::service(uint64_t now_ms) {
  std::vector<UplinkSample> batch;
  if (capped_) {
    std::lock_guard<std::mutex> lk(mx_);
    pending_.clear();
    return false;
  }
  if (!f_) {
    // The card can be mounted after maburd starts: retry once a second.
    // Samples wait in pending_ meanwhile (bounded: past kMaxPending they
    // are dropped and counted).
    if (open_tried_ && now_ms - last_open_try_ms_ < 1000) return false;
    open_tried_ = true;
    last_open_try_ms_ = now_ms;
    if (!try_open()) return false;
    last_sync_ms_ = now_ms;
  }
  {
    std::lock_guard<std::mutex> lk(mx_);
    batch.swap(pending_);
  }
  const uint64_t cap = static_cast<uint64_t>(cfg_.max_mb) * 1024 * 1024;
  char line[160];
  bool wrote = false;
  for (const UplinkSample& s : batch) {
    if (!t0_set_) {
      t0_set_ = true;
      t0_us_ = s.t_us;
    }
    const uint64_t t = s.t_us >= t0_us_ ? s.t_us - t0_us_ : 0;
    char seq[8] = "-", prof[8] = "-";
    if (s.rcf) {
      std::snprintf(seq, sizeof seq, "%u", static_cast<unsigned>(s.seq));
      std::snprintf(prof, sizeof prof, "%u", static_cast<unsigned>(s.prof));
    }
    const int n = std::snprintf(line, sizeof line, "U %llu %u %s %s %u %u %d %d %u %u %u %u\n",
                                static_cast<unsigned long long>(t), static_cast<unsigned>(s.type), seq,
                                prof, static_cast<unsigned>(s.rssi[0]), static_cast<unsigned>(s.rssi[1]),
                                static_cast<int>(s.snr[0]), static_cast<int>(s.snr[1]),
                                static_cast<unsigned>(s.rate), static_cast<unsigned>(s.bw),
                                static_cast<unsigned>(s.tuned_w), static_cast<unsigned>(s.ch));
    write_line(line, static_cast<size_t>(n));
    wrote = true;
    if (!f_) return wrote;
    if (bytes_ >= cap) {
      const int m = std::snprintf(line, sizeof line, "X %llu cap\n", static_cast<unsigned long long>(t));
      write_line(line, static_cast<size_t>(m));
      sync_now();
      if (f_) std::fclose(f_);
      f_ = nullptr;
      capped_ = true;
      std::fprintf(stderr, "maburd: uplink_log: %s reached max_mb %d, stopped\n", path_.c_str(),
                   cfg_.max_mb);
      return wrote;
    }
  }
  const uint64_t d = dropped();
  if (d != dropped_logged_ && t0_set_) {
    const int n = std::snprintf(line, sizeof line, "D %llu %llu\n",
                                static_cast<unsigned long long>(batch.empty() ? 0 : batch.back().t_us - t0_us_),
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

}  // namespace mabur
