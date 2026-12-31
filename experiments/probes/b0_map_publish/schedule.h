#pragma once
#include <cstdint>

// One full-snapshot publisher. Navigation and cache updates bypass this gate.
class SnapshotSchedule {
    const void *owner_ = nullptr;
    int64_t last_ = -1, seen_ = -1, pending_ = -1;
public:
    bool due(const void *owner, int64_t now, bool flush, bool changed = true)
    {
        if(owner != owner_ || now < seen_) {
            last_ = pending_ = -1;
            owner_ = owner;
        }
        seen_ = now;
        if(changed) pending_ = now;
        return pending_ >= 0 && (flush || last_ < 0 || now - last_ >= 3000000000LL);
    }
    int64_t stamp() const { return pending_; }
    void sent(int64_t now) { last_ = now; pending_ = -1; }
};
