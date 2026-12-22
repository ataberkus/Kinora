#include "workers.h"
#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include "kinora/parallel.h"
#ifdef __linux__
#include <csignal>
#include <cstring>
#include <ctime>
#include <new>
#include <semaphore.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace kinora {
#ifdef __linux__
namespace {
struct Slot {
  sem_t empty, full;
  bool failed;
  char error[500];
};

class Forked : public FrameWorkers {
 public:
  Forked(std::vector<int> frames, size_t bytes, int workers, Draw draw)
      : frames_(std::move(frames)), draw_(std::move(draw)), bytes_((bytes + 63) / 64 * 64), slots_(size_t(workers) * 2), threads_(threadCount()) {
    head_ = (sizeof(Slot) * slots_ + 63) / 64 * 64;
    void* p = mmap(nullptr, head_ + bytes_ * slots_, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (p == MAP_FAILED) throw std::bad_alloc();
    mem_ = static_cast<uint8_t*>(p);
    for (size_t i = 0; i < slots_; i++) { Slot* s = new (mem_ + sizeof(Slot) * i) Slot{}; sem_init(&s->empty, 1, 1); sem_init(&s->full, 1, 0); }
    setThreads(1);   // a fork copies only the calling thread, so the pool must be gone first
    std::fflush(nullptr);
    pid_t parent = getpid();
    pids_.assign(size_t(workers), 0);
    for (int w = 0; w < workers; w++) {
      pid_t pid = fork();
      if (pid == 0) work(w, workers, parent);
      pids_[size_t(w)] = pid;    // -1: next() finds nobody there
    }
  }
  ~Forked() override {
    for (pid_t p : pids_) if (p > 0) { kill(p, SIGKILL); waitpid(p, nullptr, 0); }
    munmap(mem_, head_ + bytes_ * slots_);
    setThreads(threads_);
  }
  const uint8_t* next() override {
    if (at_ > 0) sem_post(&slot(at_ - 1).empty);
    size_t i = at_++;
    pid_t& pid = pids_[i % pids_.size()];
    Slot& s = slot(i);
    while (pid > 0 ? !take(s.full) : sem_trywait(&s.full) != 0) {
      if (pid <= 0) return nullptr;
      int status = 0;
      if (waitpid(pid, &status, WNOHANG) != pid) continue;
      if (WIFSIGNALED(status)) std::fprintf(stderr, "\na render process was stopped by signal %d; the rest is drawn in one process, with less memory\n", WTERMSIG(status));
      pid = -1;   // it may have finished this frame just before it ended: look once more
    }
    if (s.failed) throw std::runtime_error(s.error);
    return pixels(i);
  }

 private:
  Slot& slot(size_t i) { return *reinterpret_cast<Slot*>(mem_ + sizeof(Slot) * (i % slots_)); }
  uint8_t* pixels(size_t i) { return mem_ + head_ + bytes_ * (i % slots_); }
  static bool take(sem_t& s) {
    timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_nsec += 200000000;
    if (t.tv_nsec >= 1000000000) { t.tv_sec++; t.tv_nsec -= 1000000000; }
    return sem_timedwait(&s, &t) == 0;
  }
  // Frame i belongs to worker i % workers: neighbours cost about the same, so the load stays even. Never returns.
  [[noreturn]] void work(int w, int workers, pid_t parent) {
    prctl(PR_SET_PDEATHSIG, SIGKILL);
    if (getppid() != parent) _exit(1);
    // Out of memory, the kernel should take a worker, which can be replaced, not the render or the program behind it.
    if (FILE* f = std::fopen("/proc/self/oom_score_adj", "w")) { std::fputs("800", f); std::fclose(f); }
    if (threads_ > workers) setThreads(threads_ / workers);
    for (size_t i = size_t(w); i < frames_.size(); i += size_t(workers)) {
      Slot& s = slot(i);
      while (sem_wait(&s.empty) != 0) {}
      try { draw_(frames_[i], pixels(i)); }
      catch (const std::exception& e) { s.failed = true; std::snprintf(s.error, sizeof s.error, "%s", e.what()); }
      catch (...) { s.failed = true; std::snprintf(s.error, sizeof s.error, "unknown exception"); }
      sem_post(&s.full);
      if (s.failed) _exit(1);
    }
    _exit(0);
  }
  std::vector<int> frames_;
  Draw draw_;
  size_t bytes_, slots_, head_ = 0, at_ = 0;
  int threads_;
  uint8_t* mem_ = nullptr;
  std::vector<pid_t> pids_;
};
}  // namespace

std::unique_ptr<FrameWorkers> FrameWorkers::start(std::vector<int> frames, size_t bytes, Draw draw) {
  int workers = std::min(threadCount(), 4);   // each holds its own frame buffers
  if (workers < 2 || frames.size() < size_t(workers) * 2) return nullptr;
  return std::make_unique<Forked>(std::move(frames), bytes, workers, std::move(draw));
}
#else
std::unique_ptr<FrameWorkers> FrameWorkers::start(std::vector<int>, size_t, Draw) { return nullptr; }
#endif
}  // namespace kinora
