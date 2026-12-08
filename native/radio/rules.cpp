#include "rules.h"

#include <algorithm>
#include <cmath>

namespace kp {

int Pilot::bars() const { return kind == Kind::Hdz ? evm_bars(evm_db) : snr_bars(snr_db); }

void merge_pilots(std::vector<Pilot> &list, const std::vector<Pilot> &found) {
  for (const auto &f : found) {
    auto it = std::find_if(list.begin(), list.end(),
                           [&](const Pilot &p) { return p.kind == f.kind && std::fabs(p.hz - f.hz) < 4e6; });
    const bool much_worse = it != list.end() && (f.kind == Kind::Hdz ? f.evm_db > it->evm_db + 3 : f.snr_db < it->snr_db - 3);
    if (it == list.end()) list.push_back(f);
    else if (much_worse) it->seen_ms = f.seen_ms;
    else *it = f;
  }
  list.erase(std::remove_if(list.begin(), list.end(), [&](const Pilot &a) {
    if (a.kind != Kind::Analog) return false;
    return std::any_of(list.begin(), list.end(), [&](const Pilot &h) {
      return h.kind == Kind::Hdz && std::fabs(h.hz - a.hz) < 8e6 && h.seen_ms >= a.seen_ms - 60000;
    });
  }), list.end());
  std::stable_sort(list.begin(), list.end(), [](const Pilot &a, const Pilot &b) {
    if (a.bars() != b.bars()) return a.bars() > b.bars();
    if (a.kind != b.kind) return a.kind == Kind::Hdz;
    return a.kind == Kind::Hdz ? a.evm_db < b.evm_db : a.snr_db > b.snr_db;
  });
}

Next next_watch(const std::vector<Pilot> &list, double resume_hz, Kind resume_kind, int64_t scan_t0_ms) {
  if (resume_hz > 0)
    for (const auto &p : list)
      if (p.kind == resume_kind && std::fabs(p.hz - resume_hz) < 4e6) return {p.hz, p.kind};
  for (const auto &p : list)
    if (p.seen_ms >= scan_t0_ms) return {p.hz, p.kind};
  return {resume_hz > 0 ? resume_hz : 0, resume_kind};
}

bool drop_gone(std::vector<Pilot> &list, double resume_hz, Kind resume_kind, int systems, int64_t scan_t0_ms) {
  if (resume_hz <= 0 || !(systems & (resume_kind == Kind::Hdz ? kHdz : kAnalog))) return false;
  const auto same = [&](const Pilot &p) { return p.kind == resume_kind && std::fabs(p.hz - resume_hz) < 4e6; };
  if (std::any_of(list.begin(), list.end(), [&](const Pilot &p) { return same(p) && p.seen_ms >= scan_t0_ms; }))
    return false;
  list.erase(std::remove_if(list.begin(), list.end(), same), list.end());
  return true;
}

void FaultWindow::add(int64_t now_ms) {
  t_.push_back(now_ms);
  while (t_.size() > 3) t_.pop_front();
}

bool FaultWindow::unstable(int64_t now_ms) const {
  return t_.size() >= 3 && now_ms - t_.front() <= 5000;
}

double GainControl::update(double rms, bool clipped) {
  if (skip_) {
    skip_ = false;
    return gain_;
  }
  const bool hot = law_.clip_down > 0 && clipped;
  if (!hot && rms >= law_.low && rms <= law_.high) {
    low_n_ = high_n_ = 0;
    return gain_;
  }
  const bool low = !hot && rms < law_.low;
  low_n_ = low ? low_n_ + 1 : 0;
  high_n_ = low ? 0 : high_n_ + 1;
  if (!hot && (low ? low_n_ < law_.up_hold : high_n_ < law_.down_hold)) return gain_;
  low_n_ = high_n_ = 0;
  const double want = 20 * std::log10(law_.target / std::max(rms, 1e-3));
  const double step = hot ? -law_.clip_down : std::round(std::clamp(want, -law_.down, law_.up));
  const double g = std::clamp(gain_ + step, 0.0, max_);
  skip_ = g != gain_;
  changes_ += skip_;
  return gain_ = g;
}

int snr_bars(float snr_db) { return snr_db >= 35 ? 4 : snr_db >= 25 ? 3 : snr_db >= 15 ? 2 : 1; }

int evm_bars(float evm_db) {
  return std::clamp(static_cast<int>(std::floor((-evm_db - 10) / 3)), 1, 4);
}

}  // namespace kp
