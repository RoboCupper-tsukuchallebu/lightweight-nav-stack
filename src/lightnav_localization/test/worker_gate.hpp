#pragma once

#include <atomic>
#include <functional>
#include <future>

// 動いている探索の worker を止めておき、テストが終わるとき（失敗した検査のときも）放す。node のデストラクタが worker を待つため。
class WorkerGate {
 public:
  WorkerGate() : released_(promise_.get_future().share()) {}
  ~WorkerGate() { release(); }
  std::function<void()> hook() {
    const std::shared_future<void> released = released_;
    std::atomic<int>* entered_count = &entered_count_;
    return [released, entered_count]() {
      entered_count->fetch_add(1);
      released.wait();
    };
  }
  void release() {
    if (is_released_) return;
    is_released_ = true;
    promise_.set_value();
  }
  int entered_count() const { return entered_count_.load(); }

 private:
  std::promise<void> promise_;
  std::shared_future<void> released_;
  std::atomic<int> entered_count_{0};
  bool is_released_ = false;
};

