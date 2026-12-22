#pragma once
#include <memory>
#include <string>
#include "kinora/audio.h"
#include "kinora/canvas.h"
namespace kinora {
struct EncodeSettings {
  std::string codec;           // h264, h265, prores, vp9; empty = from the file extension
  std::string preset = "fast";
  int crf = -1;                // -1 = the codec's good default
  double fps = 30;
  bool alpha = false;
};
// One frame the way openVideo feeds it to ffmpeg (not for .gif).
size_t packedSize(int w, int h, const EncodeSettings& s);
void packFrame(const Canvas& c, const EncodeSettings& s, uint8_t* out);
class VideoWriter {
 public:
  virtual ~VideoWriter() = default;
  virtual void frame(const Canvas& c) = 0;
  virtual void finish() = 0;   // throws if the file is not complete
  virtual void packed(const uint8_t* frame, size_t bytes) = 0;   // a frame from packFrame
};
std::unique_ptr<VideoWriter> openVideo(const std::string& path, int w, int h, const EncodeSettings& s);   // through ffmpeg
std::unique_ptr<VideoWriter> openAvi(const std::string& path, int w, int h, double fps, const Sound* audio); // built in, needs nothing
// Joins finished parts without re-encoding and adds the soundtrack.
void joinParts(const std::vector<std::string>& parts, const std::string& wav, const std::string& out);
}  // namespace kinora
