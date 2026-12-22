#include "process.h"
#include <cstdio>
#include <cstdlib>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#else
#include <csignal>
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace kinora {

#ifdef _WIN32
static std::string quoted(const std::vector<std::string>& a) {
  std::string s = "\"";      // cmd strips one outer pair
  for (auto& x : a) { s += "\""; for (char c : x) { if (c == '"') s += '\\'; s += c; } s += "\" "; }
  return s + "\"";
}
Pipe::Pipe(const std::vector<std::string>& a, bool w) { f_ = _popen(quoted(a).c_str(), w ? "wb" : "rb"); }
int Pipe::close() { if (!f_) return -1; int r = _pclose(static_cast<FILE*>(f_)); f_ = nullptr; return r; }
#else
Pipe::Pipe(const std::vector<std::string>& a, bool w) {
  std::signal(SIGPIPE, SIG_IGN);
  int fd[2];
  if (pipe(fd) != 0) return;
  std::vector<char*> v;
  for (auto& s : a) v.push_back(const_cast<char*>(s.c_str()));
  v.push_back(nullptr);
  pid_t p = fork();
  if (p == 0) {
    dup2(w ? fd[0] : fd[1], w ? 0 : 1);
    if (!w) { int z = open("/dev/null", O_RDONLY); if (z >= 0) dup2(z, 0); }
    ::close(fd[0]); ::close(fd[1]);
    std::signal(SIGPIPE, SIG_DFL);
    execvp(v[0], v.data());
    _exit(127);
  }
  if (p < 0) { ::close(fd[0]); ::close(fd[1]); return; }
  ::close(w ? fd[0] : fd[1]);
  int mine = w ? fd[1] : fd[0];
  fcntl(mine, F_SETFD, FD_CLOEXEC);
  f_ = fdopen(mine, w ? "wb" : "rb");
  pid_ = p;
}
int Pipe::close() {
  if (!f_) return -1;
  bool ok = std::fclose(static_cast<FILE*>(f_)) == 0;
  f_ = nullptr;
  int st = 0;
  if (waitpid(pid_t(pid_), &st, 0) < 0) return -1;
  int code = WIFEXITED(st) ? WEXITSTATUS(st) : 128;
  return code == 0 && !ok ? 1 : code;
}
#endif
Pipe::~Pipe() { if (f_) close(); }
bool Pipe::write(const void* p, size_t n) { return f_ && std::fwrite(p, 1, n, static_cast<FILE*>(f_)) == n; }
size_t Pipe::read(void* p, size_t n) { return f_ ? std::fread(p, 1, n, static_cast<FILE*>(f_)) : 0; }

std::string findFfmpeg() { const char* e = std::getenv("KINORA_FFMPEG"); return e && *e ? e : "ffmpeg"; }
int runProcess(const std::vector<std::string>& a) { Pipe p(a, false); char b[4096]; while (p.read(b, sizeof b) > 0) {} return p.close(); }
bool haveFfmpeg() { static const bool ok = runProcess({findFfmpeg(), "-hide_banner", "-loglevel", "quiet", "-version"}) == 0; return ok; }

}  // namespace kinora
