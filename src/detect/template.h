// Template learning: each event's features are stored as a template, keeping the 3 most representative
// positive and negative templates. The confirmation stage in the project description compares the pattern
// with a learned user-specific signature; these templates are that signature. Standard C++ only.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "types.h"

constexpr size_t TEMPLATE_DIM = 4;

// Template vector: acc_rms, var_rate, gyro_rms and dom_freq, each mapped to 0–1
struct Template {
  float value[TEMPLATE_DIM];
};

// Map a window's features to a template vector. Intensity features map as (x − lo) ÷ 2(hi − lo), twice the
// range used for scoring, so two events that are both intense but to different degrees can still be told apart.
Template makeTemplate(const FeatureVector& features);

// Similarity = 1 − RMS of the difference between the two vectors; 1 means identical.
// Not cosine similarity: cosine compares only direction, not size, so mild and violent shaking would look the same.
float similarity(const Template& a, const Template& b);

// Average of all hit windows in one event; the review at the end of the event turns it into the event's template
class TemplateAccumulator {
 public:
  void clear();
  void add(const Template& vector, float windowScore);
  bool empty() const { return count_ == 0; }
  Template mean() const;       // all zeros when empty()
  float    meanScore() const;  // mean score of the hit windows, 0 when empty()

 private:
  float    sum_[TEMPLATE_DIM] = {};
  float    scoreSum_          = 0.0f;
  uint16_t count_             = 0;
};

class TemplateStore {
 public:
  void clear();

  // Learn one vector: if its similarity to a stored template is ≥ TEMPLATE_MERGE_SIM, merge it in by a
  // count-weighted average; otherwise add a new template. When all slots are used, replace the one merged
  // the fewest times, and among equals the least recently updated (top-3).
  void learn(const Template& vector);

  // Best similarity to any stored template; 0 when there are none yet
  float bestSimilarity(const Template& vector) const;

  size_t size() const;

 private:
  struct Slot {
    Template vector{};
    uint16_t count      = 0;  // how many events have been merged into it
    uint32_t lastUpdate = 0;  // sequence number of the last update; larger is newer
    bool     used       = false;
  };

  Slot     slots_[cfg::TEMPLATE_SLOTS];
  uint32_t sequence_ = 0;
};

// All template state the classifier uses: the candidate being accumulated, and the learned positive and
// negative templates
class TemplateMemory {
 public:
  // Start a new candidate, discarding what was accumulated
  void clearCandidate() { candidate_.clear(); }

  // Add a hit window to the current candidate
  void addHit(const FeatureVector& features, float windowScore);

  bool  hasCandidate() const { return !candidate_.empty(); }
  float candidateMeanScore() const { return candidate_.meanScore(); }

  // Best similarity of the current candidate to the positive templates (past alarms) and the negative
  // templates (past cancels); 0 when there is no candidate
  float similarityToPositive() const;
  float similarityToNegative() const;

  // Review, called when an event ends: an alarm that was not cancelled is learned as a positive template,
  // a pre-alert cancelled with the button as a negative one; then the candidate is cleared.
  // The prototype has no other source of labels.
  void review(bool alarmed);

  size_t positiveCount() const { return positive_.size(); }
  size_t negativeCount() const { return negative_.size(); }

  // Learned templates, read when they are saved and written back when they are restored at power-on
  const TemplateStore& positive() const { return positive_; }
  const TemplateStore& negative() const { return negative_; }
  void restore(const TemplateStore& positive, const TemplateStore& negative);

 private:
  TemplateAccumulator candidate_;  // hit windows of the current candidate or event
  TemplateStore       positive_;   // positive templates: events that became alarms and were not cancelled
  TemplateStore       negative_;   // negative templates: events cancelled with the button during the pre-alert
};
