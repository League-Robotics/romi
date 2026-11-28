// Fixed-size ring of pending segments (no heap).
#ifndef ROMI_FW_SEGMENT_QUEUE_H
#define ROMI_FW_SEGMENT_QUEUE_H

#include <stdint.h>

#include "motion/motion_params.h"

namespace romi_fw {
namespace motion {

struct QSeg {
  int16_t vl;
  int16_t vr;
  uint32_t s;       // 0.1 mm
  uint16_t time;    // ms, advisory
  uint8_t id;
};

class SegQueue {
 public:
  SegQueue() : head_(0), count_(0) {}
  uint8_t size() const { return count_; }
  bool full() const { return count_ >= kQueueCapacity; }
  void clear() { head_ = 0; count_ = 0; }
  bool push(const QSeg& s) {
    if (full()) return false;
    items_[(head_ + count_) % kQueueCapacity] = s;
    ++count_;
    return true;
  }
  bool pop(QSeg* out) {
    if (count_ == 0) return false;
    *out = items_[head_];
    head_ = (head_ + 1) % kQueueCapacity;
    --count_;
    return true;
  }
  // Last (most recently pushed) item; only valid when size() > 0.
  const QSeg& back() const {
    return items_[(head_ + count_ - 1) % kQueueCapacity];
  }

 private:
  QSeg items_[kQueueCapacity];
  uint8_t head_;
  uint8_t count_;
};

}  // namespace motion
}  // namespace romi_fw

#endif  // ROMI_FW_SEGMENT_QUEUE_H
