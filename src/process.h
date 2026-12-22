#pragma once
#include <cstddef>
#include <string>
#include <vector>
namespace kinora {
// A child process with one pipe: we write to its input, or read its output.
class Pipe {
 public:
  Pipe(const std::vector<std::string>& argv, bool write);
  ~Pipe();
  Pipe(const Pipe&) = delete;
  Pipe& operator=(const Pipe&) = delete;
  bool write(const void* p, size_t n);
  size_t read(void* p, size_t n);
  int close();                 // exit code, -1 if it could not run
 private:
  void* f_ = nullptr;
  [[maybe_unused]] long pid_ = -1;
};
std::string findFfmpeg();      // KINORA_FFMPEG, or ffmpeg from PATH
bool haveFfmpeg();
int runProcess(const std::vector<std::string>& argv);
}  // namespace kinora
