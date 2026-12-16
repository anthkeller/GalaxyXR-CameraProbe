#include "PoseHistory.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace xrprobe {

const char* poseLookupSourceName(PoseLookupSource source) {
  switch (source) {
    case PoseLookupSource::RuntimeLocate:
      return "runtime_locate";
    case PoseLookupSource::HistoryExact:
      return "history_exact";
    case PoseLookupSource::HistoryInterpolated:
      return "history_interpolated";
    case PoseLookupSource::HistoryExtrapolatedClamped:
      return "history_extrapolated_clamped";
    case PoseLookupSource::HistorySpanExceeded:
      return "history_span_exceeded";
    case PoseLookupSource::InvalidPose:
      return "invalid_pose";
    case PoseLookupSource::Unavailable:
    default:
      return "unavailable";
  }
}

double PoseHistoryStats::effectiveHz() const {
  if (dtCount == 0 || sumSampleDtNs <= 0) return 0.0;
  return static_cast<double>(dtCount) / (static_cast<double>(sumSampleDtNs) * 1e-9);
}

double PoseHistoryStats::meanSampleDtMs() const {
  if (dtCount == 0) return 0.0;
  return (static_cast<double>(sumSampleDtNs) / static_cast<double>(dtCount)) * 1e-6;
}

bool normalizeQuat(const PoseQuat& in, PoseQuat& out) {
  if (!std::isfinite(in.x) || !std::isfinite(in.y) || !std::isfinite(in.z) ||
      !std::isfinite(in.w)) {
    return false;
  }
  const double norm2 = static_cast<double>(in.x) * in.x + static_cast<double>(in.y) * in.y +
                       static_cast<double>(in.z) * in.z + static_cast<double>(in.w) * in.w;
  if (!std::isfinite(norm2) || norm2 < 0.25 || norm2 > 2.25) {
    return false;
  }
  const double invNorm = 1.0 / std::sqrt(norm2);
  out.x = static_cast<float>(in.x * invNorm);
  out.y = static_cast<float>(in.y * invNorm);
  out.z = static_cast<float>(in.z * invNorm);
  out.w = static_cast<float>(in.w * invNorm);
  return true;
}

bool isFinitePose(const Pose6D& pose) {
  if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y) ||
      !std::isfinite(pose.position.z)) {
    return false;
  }
  PoseQuat unit{};
  return normalizeQuat(pose.orientation, unit);
}

PoseQuat slerpShortestPath(const PoseQuat& q0In, const PoseQuat& q1In, double alpha) {
  const double t = std::clamp(alpha, 0.0, 1.0);
  PoseQuat a{};
  PoseQuat b{};
  if (!normalizeQuat(q0In, a)) a = {0.f, 0.f, 0.f, 1.f};
  if (!normalizeQuat(q1In, b)) b = a;

  double dot = static_cast<double>(a.x) * b.x + static_cast<double>(a.y) * b.y +
               static_cast<double>(a.z) * b.z + static_cast<double>(a.w) * b.w;
  if (dot < 0.0) {
    dot = -dot;
    b.x = -b.x;
    b.y = -b.y;
    b.z = -b.z;
    b.w = -b.w;
  }
  dot = std::clamp(dot, 0.0, 1.0);

  double s0 = 1.0 - t;
  double s1 = t;
  if (dot < 0.999995) {
    const double theta = std::acos(dot);
    const double sinTheta = std::sin(theta);
    if (sinTheta > 1e-12) {
      s0 = std::sin((1.0 - t) * theta) / sinTheta;
      s1 = std::sin(t * theta) / sinTheta;
    }
  }

  const double rx = s0 * a.x + s1 * b.x;
  const double ry = s0 * a.y + s1 * b.y;
  const double rz = s0 * a.z + s1 * b.z;
  const double rw = s0 * a.w + s1 * b.w;
  const double rNorm = std::sqrt(rx * rx + ry * ry + rz * rz + rw * rw);
  if (rNorm > 1e-12) {
    return {static_cast<float>(rx / rNorm), static_cast<float>(ry / rNorm),
            static_cast<float>(rz / rNorm), static_cast<float>(rw / rNorm)};
  }
  return a;
}

Pose6D interpolatePose(const Pose6D& p0, const Pose6D& p1, double alpha) {
  const double t = std::clamp(alpha, 0.0, 1.0);
  const double u = 1.0 - t;
  Pose6D out{};
  out.position.x = static_cast<float>(u * p0.position.x + t * p1.position.x);
  out.position.y = static_cast<float>(u * p0.position.y + t * p1.position.y);
  out.position.z = static_cast<float>(u * p0.position.z + t * p1.position.z);
  out.orientation = slerpShortestPath(p0.orientation, p1.orientation, t);
  return out;
}

std::string formatPoseSampleCsvRow(uint64_t seq, const PoseSample& sample) {
  std::ostringstream ss;
  ss << std::setprecision(9);
  const int posValid = (sample.locationFlags & kPosePositionValidBit) ? 1 : 0;
  const int oriValid = (sample.locationFlags & kPoseOrientationValidBit) ? 1 : 0;
  const int posTracked = (sample.locationFlags & kPosePositionTrackedBit) ? 1 : 0;
  const int oriTracked = (sample.locationFlags & kPoseOrientationTrackedBit) ? 1 : 0;
  ss << seq << ',' << sample.xrTimeNs << ',' << sample.hostSteadyNs << ','
     << sample.locationFlags << ',' << posValid << ',' << oriValid << ',' << posTracked << ','
     << oriTracked << ',' << sample.pose.position.x << ',' << sample.pose.position.y << ','
     << sample.pose.position.z << ',' << sample.pose.orientation.x << ','
     << sample.pose.orientation.y << ',' << sample.pose.orientation.z << ','
     << sample.pose.orientation.w;
  return ss.str();
}

std::string formatPoseLookupDiagnostic(const PoseLookupResult& result) {
  std::ostringstream ss;
  ss << std::setprecision(6) << "source=" << poseLookupSourceName(result.source)
     << " valid=" << (result.valid ? 1 : 0) << " targetNs=" << result.targetTimeNs
     << " resolvedNs=" << result.resolvedTimeNs << " lowerNs=" << result.lowerSampleTimeNs
     << " upperNs=" << result.upperSampleTimeNs << " xrResult=" << result.runtimeXrResult
     << " flags=" << result.locationFlags << " bracketSpanNs=" << result.bracketSpanNs
     << " offsetBeforeNs=" << result.offsetBeforeNs << " offsetAfterNs=" << result.offsetAfterNs
     << " nearestOffsetNs=" << result.nearestOffsetNs
     << " boundaryOffsetNs=" << result.signedBoundaryOffsetNs << " alpha=" << result.interpAlpha;
  return ss.str();
}

PoseHistory::PoseHistory(PoseHistoryConfig config) : config_(config) {
  if (config_.capacity < 2) {
    config_.capacity = 2;
  }
  ring_.resize(config_.capacity);
}

const PoseSample& PoseHistory::atLogical(size_t logicalIndex) const {
  return ring_[(head_ + logicalIndex) % ring_.size()];
}

PoseSample& PoseHistory::atLogical(size_t logicalIndex) {
  return ring_[(head_ + logicalIndex) % ring_.size()];
}

bool PoseHistory::recordSample(const PoseSample& sample) {
  std::lock_guard<std::mutex> lock(mutex_);
  stats_.totalSamplesReceived++;

  PoseSample normalized = sample;
  if (sample.xrTimeNs <= 0 || (sample.locationFlags & kPoseValidMask) != kPoseValidMask ||
      !std::isfinite(sample.pose.position.x) || !std::isfinite(sample.pose.position.y) ||
      !std::isfinite(sample.pose.position.z) ||
      !normalizeQuat(sample.pose.orientation, normalized.pose.orientation)) {
    stats_.invalidSamplesRejected++;
    return false;
  }

  if (count_ > 0) {
    const int64_t prevTime = atLogical(count_ - 1).xrTimeNs;
    if (normalized.xrTimeNs < prevTime) {
      stats_.nonMonotonicSamples++;
      return false;
    }
    if (normalized.xrTimeNs == prevTime) {
      stats_.nonMonotonicSamples++;
      atLogical(count_ - 1) = normalized;
      return true;
    }
    const int64_t dt = normalized.xrTimeNs - prevTime;
    if (stats_.dtCount == 0) {
      stats_.minSampleDtNs = dt;
      stats_.maxSampleDtNs = dt;
    } else {
      stats_.minSampleDtNs = std::min(stats_.minSampleDtNs, dt);
      stats_.maxSampleDtNs = std::max(stats_.maxSampleDtNs, dt);
    }
    stats_.sumSampleDtNs += dt;
    stats_.dtCount++;
  } else {
    stats_.firstTimeNs = normalized.xrTimeNs;
  }

  if (count_ < ring_.size()) {
    atLogical(count_) = normalized;
    count_++;
  } else {
    ring_[head_] = normalized;
    head_ = (head_ + 1) % ring_.size();
  }

  stats_.validSamplesStored++;
  stats_.currentBuffered = count_;
  stats_.lastTimeNs = normalized.xrTimeNs;
  return true;
}

PoseLookupResult PoseHistory::lookupPose(int64_t targetTimeNs,
                                         const RuntimeLocateFn& runtimeLocate) {
  PoseLookupResult out{};
  out.targetTimeNs = targetTimeNs;

  // Never silently substitute the current headset pose when exposure timestamp
  // is missing or non-positive.
  if (targetTimeNs <= 0) {
    out.valid = false;
    out.source = PoseLookupSource::InvalidPose;
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.lookupTotal++;
    stats_.lookupInvalidPose++;
    return out;
  }

  // Stage 1: Attempt runtime historical xrLocateSpace outside mutex_.
  bool runtimeReturnedInvalidPose = false;
  if (runtimeLocate) {
    out.runtimeAttempted = true;
    const RuntimeLocateResult rt = runtimeLocate(targetTimeNs);
    out.runtimeXrResult = rt.xrResult;
    out.locationFlags = rt.locationFlags;
    const uint64_t requiredMask = config_.requireTrackedForRuntimeLocate
                                      ? (kPoseValidMask | kPoseTrackedMask)
                                      : kPoseValidMask;
    PoseQuat unitQ{};
    if (rt.xrResult >= 0) {
      if ((rt.locationFlags & requiredMask) == requiredMask &&
          std::isfinite(rt.pose.position.x) && std::isfinite(rt.pose.position.y) &&
          std::isfinite(rt.pose.position.z) && normalizeQuat(rt.pose.orientation, unitQ)) {
        out.valid = true;
        out.source = PoseLookupSource::RuntimeLocate;
        out.pose.position = rt.pose.position;
        out.pose.orientation = unitQ;
        out.resolvedTimeNs = targetTimeNs;
        out.lowerSampleTimeNs = targetTimeNs;
        out.upperSampleTimeNs = targetTimeNs;
        out.bracketSpanNs = 0;
        out.offsetBeforeNs = 0;
        out.offsetAfterNs = 0;
        out.nearestOffsetNs = 0;
        out.signedBoundaryOffsetNs = 0;
        out.interpAlpha = -1.0;

        std::lock_guard<std::mutex> lock(mutex_);
        stats_.lookupTotal++;
        stats_.lookupRuntimeHits++;
        return out;
      }
      runtimeReturnedInvalidPose = true;
    }
  }

  // Stage 2: Ring-buffer lookup with SLERP/LERP fallback and explicit
  // bracket-span / offset diagnostics.
  std::lock_guard<std::mutex> lock(mutex_);
  stats_.lookupTotal++;

  if (count_ == 0) {
    out.valid = false;
    out.source =
        runtimeReturnedInvalidPose ? PoseLookupSource::InvalidPose : PoseLookupSource::Unavailable;
    if (out.source == PoseLookupSource::InvalidPose) {
      stats_.lookupInvalidPose++;
    } else {
      stats_.lookupUnavailable++;
    }
    return out;
  }

  const PoseSample& oldest = atLogical(0);
  const PoseSample& newest = atLogical(count_ - 1);

  if (targetTimeNs < oldest.xrTimeNs) {
    const int64_t diff = oldest.xrTimeNs - targetTimeNs;
    out.upperSampleTimeNs = oldest.xrTimeNs;
    out.bracketSpanNs = -1;
    out.offsetBeforeNs = -1;
    out.offsetAfterNs = diff;
    out.nearestOffsetNs = diff;
    out.signedBoundaryOffsetNs = -diff;
    stats_.maxFallbackNearestOffsetNs = std::max(stats_.maxFallbackNearestOffsetNs, diff);
    if (config_.maxBoundaryClampOffsetNs > 0 && diff <= config_.maxBoundaryClampOffsetNs) {
      out.valid = true;
      out.source = PoseLookupSource::HistoryExtrapolatedClamped;
      out.pose = oldest.pose;
      out.resolvedTimeNs = oldest.xrTimeNs;
      out.locationFlags = oldest.locationFlags;
      stats_.lookupHistoryExtrapolatedClamped++;
    } else {
      out.valid = false;
      out.source = PoseLookupSource::Unavailable;
      stats_.lookupUnavailable++;
    }
    return out;
  }

  if (targetTimeNs > newest.xrTimeNs) {
    const int64_t diff = targetTimeNs - newest.xrTimeNs;
    out.lowerSampleTimeNs = newest.xrTimeNs;
    out.bracketSpanNs = -1;
    out.offsetBeforeNs = diff;
    out.offsetAfterNs = -1;
    out.nearestOffsetNs = diff;
    out.signedBoundaryOffsetNs = diff;
    stats_.maxFallbackNearestOffsetNs = std::max(stats_.maxFallbackNearestOffsetNs, diff);
    if (config_.maxBoundaryClampOffsetNs > 0 && diff <= config_.maxBoundaryClampOffsetNs) {
      out.valid = true;
      out.source = PoseLookupSource::HistoryExtrapolatedClamped;
      out.pose = newest.pose;
      out.resolvedTimeNs = newest.xrTimeNs;
      out.locationFlags = newest.locationFlags;
      stats_.lookupHistoryExtrapolatedClamped++;
    } else {
      out.valid = false;
      out.source = PoseLookupSource::Unavailable;
      stats_.lookupUnavailable++;
    }
    return out;
  }

  // Binary search for first logical index whose xrTimeNs >= targetTimeNs.
  size_t lo = 0;
  size_t hi = count_ - 1;
  while (lo < hi) {
    const size_t mid = lo + (hi - lo) / 2;
    if (atLogical(mid).xrTimeNs < targetTimeNs) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }

  const PoseSample& upper = atLogical(lo);
  if (upper.xrTimeNs == targetTimeNs) {
    out.valid = true;
    out.source = PoseLookupSource::HistoryExact;
    out.pose = upper.pose;
    out.resolvedTimeNs = upper.xrTimeNs;
    out.lowerSampleTimeNs = upper.xrTimeNs;
    out.upperSampleTimeNs = upper.xrTimeNs;
    out.locationFlags = upper.locationFlags;
    out.bracketSpanNs = 0;
    out.offsetBeforeNs = 0;
    out.offsetAfterNs = 0;
    out.nearestOffsetNs = 0;
    out.signedBoundaryOffsetNs = 0;
    out.interpAlpha = 0.0;
    stats_.lookupHistoryExact++;
    return out;
  }

  const PoseSample& lower = atLogical(lo - 1);
  const int64_t span = upper.xrTimeNs - lower.xrTimeNs;
  const int64_t dtBefore = targetTimeNs - lower.xrTimeNs;
  const int64_t dtAfter = upper.xrTimeNs - targetTimeNs;
  const int64_t nearest = std::min(dtBefore, dtAfter);
  const double alpha =
      span > 0 ? static_cast<double>(dtBefore) / static_cast<double>(span) : 0.0;

  out.lowerSampleTimeNs = lower.xrTimeNs;
  out.upperSampleTimeNs = upper.xrTimeNs;
  out.bracketSpanNs = span;
  out.offsetBeforeNs = dtBefore;
  out.offsetAfterNs = dtAfter;
  out.nearestOffsetNs = nearest;
  out.signedBoundaryOffsetNs = 0;
  out.interpAlpha = alpha;
  out.locationFlags = lower.locationFlags & upper.locationFlags;

  stats_.maxFallbackBracketSpanNs = std::max(stats_.maxFallbackBracketSpanNs, span);
  stats_.maxFallbackNearestOffsetNs = std::max(stats_.maxFallbackNearestOffsetNs, nearest);

  if (span <= 0 || span > config_.maxBracketSpanNs) {
    out.valid = false;
    out.source = PoseLookupSource::HistorySpanExceeded;
    stats_.lookupHistorySpanExceeded++;
    return out;
  }

  out.valid = true;
  out.source = PoseLookupSource::HistoryInterpolated;
  out.pose = interpolatePose(lower.pose, upper.pose, alpha);
  out.resolvedTimeNs = targetTimeNs;
  stats_.lookupHistoryInterpolated++;
  return out;
}

PoseHistoryStats PoseHistory::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

void PoseHistory::clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  head_ = 0;
  count_ = 0;
  stats_ = PoseHistoryStats{};
}

}  // namespace xrprobe
