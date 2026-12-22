#pragma once
#include <functional>
namespace kinora {
// Runs fn(begin, end) over [0, n) in chunks on every core. Nested calls run inline.
void parallelFor(int n, int chunk, const std::function<void(int, int)>& fn);
void setThreads(int n);
int threadCount();
}  // namespace kinora
