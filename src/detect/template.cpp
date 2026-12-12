#include "detect/template.h"

#include <math.h>

#include "detect/dsp.h"

namespace {

float widen(float x, float lo, float hi) { return dsp::clamp((x - lo) / (2.0f * (hi - lo)), 0.0f, 1.0f); }

}  // namespace

Template makeTemplate(const FeatureVector& features) {
  Template t{};
  t.value[0] = widen(features.accRms, cfg::ACC_RMS_LO_G, cfg::ACC_RMS_HI_G);
  t.value[1] = widen(features.varRate, cfg::VAR_RATE_LO_GPS, cfg::VAR_RATE_HI_GPS);
  t.value[2] = widen(features.gyroRms, cfg::GYRO_RMS_LO_DPS, cfg::GYRO_RMS_HI_DPS);
  t.value[3] = dsp::clamp(features.domFreq / cfg::DOM_SEARCH_HI_HZ, 0.0f, 1.0f);
  return t;
}

float similarity(const Template& a, const Template& b) {
  float sum = 0.0f;
  for (size_t i = 0; i < TEMPLATE_DIM; ++i) {
    const float d = a.value[i] - b.value[i];
    sum += d * d;
  }
  return 1.0f - sqrtf(sum / static_cast<float>(TEMPLATE_DIM));
}

// ------------------------------------------------------------ TemplateAccumulator

void TemplateAccumulator::clear() { *this = TemplateAccumulator(); }

void TemplateAccumulator::add(const Template& vector, float windowScore) {
  for (size_t i = 0; i < TEMPLATE_DIM; ++i) {
    sum_[i] += vector.value[i];
  }
  scoreSum_ += windowScore;
  if (count_ < UINT16_MAX) {
    ++count_;
  }
}

Template TemplateAccumulator::mean() const {
  Template t{};
  if (count_ == 0) {
    return t;
  }
  for (size_t i = 0; i < TEMPLATE_DIM; ++i) {
    t.value[i] = sum_[i] / static_cast<float>(count_);
  }
  return t;
}

float TemplateAccumulator::meanScore() const { return count_ == 0 ? 0.0f : scoreSum_ / static_cast<float>(count_); }

// ------------------------------------------------------------ TemplateStore

void TemplateStore::clear() { *this = TemplateStore(); }

void TemplateStore::learn(const Template& vector) {
  ++sequence_;

  // 1. Find the most similar stored template, and merge if it is similar enough
  int   best    = -1;
  float bestSim = -1.0f;
  for (size_t i = 0; i < cfg::TEMPLATE_SLOTS; ++i) {
    if (!slots_[i].used) {
      continue;
    }
    const float sim = similarity(slots_[i].vector, vector);
    if (sim > bestSim) {
      bestSim = sim;
      best    = static_cast<int>(i);
    }
  }
  if (best >= 0 && bestSim >= cfg::TEMPLATE_MERGE_SIM) {
    Slot&       slot   = slots_[best];
    const float weight = static_cast<float>(slot.count);
    for (size_t d = 0; d < TEMPLATE_DIM; ++d) {
      slot.vector.value[d] = (slot.vector.value[d] * weight + vector.value[d]) / (weight + 1.0f);
    }
    if (slot.count < UINT16_MAX) {
      ++slot.count;
    }
    slot.lastUpdate = sequence_;
    return;
  }

  // 2. Not similar enough: use a free slot; if there is none, replace the one with the fewest merges,
  //    then the least recently updated
  size_t target = 0;
  for (size_t i = 0; i < cfg::TEMPLATE_SLOTS; ++i) {
    if (!slots_[i].used) {
      target = i;
      break;
    }
    const Slot& candidate = slots_[i];
    const Slot& current   = slots_[target];
    if (candidate.count < current.count ||
        (candidate.count == current.count && candidate.lastUpdate < current.lastUpdate)) {
      target = i;
    }
  }
  slots_[target].vector     = vector;
  slots_[target].count      = 1;
  slots_[target].lastUpdate = sequence_;
  slots_[target].used       = true;
}

float TemplateStore::bestSimilarity(const Template& vector) const {
  float best = 0.0f;
  for (const Slot& slot : slots_) {
    if (slot.used) {
      const float sim = similarity(slot.vector, vector);
      if (sim > best) {
        best = sim;
      }
    }
  }
  return best;
}

size_t TemplateStore::size() const {
  size_t n = 0;
  for (const Slot& slot : slots_) {
    if (slot.used) {
      ++n;
    }
  }
  return n;
}

// ------------------------------------------------------------ TemplateMemory

void TemplateMemory::addHit(const FeatureVector& features, float windowScore) {
  candidate_.add(makeTemplate(features), windowScore);
}

float TemplateMemory::similarityToPositive() const {
  return hasCandidate() ? positive_.bestSimilarity(candidate_.mean()) : 0.0f;
}

float TemplateMemory::similarityToNegative() const {
  return hasCandidate() ? negative_.bestSimilarity(candidate_.mean()) : 0.0f;
}

void TemplateMemory::review(bool alarmed) {
  if (hasCandidate()) {
    (alarmed ? positive_ : negative_).learn(candidate_.mean());
  }
  candidate_.clear();
}

void TemplateMemory::restore(const TemplateStore& positive, const TemplateStore& negative) {
  positive_ = positive;
  negative_ = negative;
  candidate_.clear();
}
