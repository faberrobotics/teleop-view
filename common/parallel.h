#pragma once
#include <algorithm>
#include <atomic>
#include <thread>
#include <vector>
// f(row) for every row; stands in for the headset's GPU
template <class F> void parallelRows(int n, F f) {
  if (n < 100) { for (int i = 0; i < n; i++) f(i); return; }
  std::atomic<int> i{0};
  std::vector<std::thread> t;
  for (unsigned k = 0; k < std::clamp(std::thread::hardware_concurrency(), 1u, 6u); k++) t.emplace_back([&] { for (int a; (a = i++) < n;) f(a); });
  for (auto& x : t) x.join();
}
