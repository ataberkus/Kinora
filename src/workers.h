#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>
namespace kinora {
// Draws frames in several processes at once and hands them back in order. A frame keeps one core busy far better than
// it keeps two, and forked copies share nothing, so a film's scene functions need not be thread-safe.
class FrameWorkers {
 public:
  using Draw = std::function<void(int frame, uint8_t* out)>;  // writes one packed frame of `bytes` bytes
  // nullptr where it would not help or cannot work (one thread, a few frames, no fork): draw in this process then.
  static std::unique_ptr<FrameWorkers> start(std::vector<int> frames, size_t bytes, Draw draw);
  virtual ~FrameWorkers() = default;
  // The next of `frames`, valid until the following call. nullptr when the process drawing it died (out of memory,
  // say): destroy this object, which frees the others' memory, and draw the rest. Throws what the drawing threw.
  virtual const uint8_t* next() = 0;
};
}  // namespace kinora
