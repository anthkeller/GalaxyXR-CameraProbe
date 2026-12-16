#pragma once
// V5.1 P0: Thread-safe 90+ Hz VIEW-in-LOCAL pose ring buffer and historical
// timestamp lookup with runtime xrLocateSpace primary query, shortest-path
// SLERP/LERP interpolation fallback, and explicit bracket-span/offset logging.
//
// Design notes & assumptions:
// - Kept header-independent of <openxr/openxr.h> so host unit tests compile
//   without the Android OpenXR SDK. Bitmask constants below match OpenXR 1.0
//   XrSpaceLocationFlags values verbatim.
// - Stage 1 queries the OpenXR runtime directly via RuntimeLocateFn
//   (wrapping xrLocateSpace(viewSpace, localSpace, targetTime, &loc)).
// - Stage 2 searches the strictly monotonic VIEW-in-LOCAL ring buffer and
//   computes shortest-path quaternion SLERP + linear position LERP, explicitly
//   reporting bracket span, lower/upper sample timestamps, and offsets.
// - Never silently substitutes the current headset pose for a missing or
//   invalid historical exposure timestamp (targetTimeNs <= 0 returns InvalidPose).
// - Boundary clamping (zero-order extrapolation) is DISABLED by default
//   (maxBoundaryClampOffsetNs = 0); if explicitly enabled by config, clamped
//   results are explicitly labeled HistoryExtrapolatedClamped.

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace xrprobe {

// Matches OpenXR 1.0 XrSpaceLocationFlagBits verbatim.
constexpr uint64_t kPoseOrientationValidBit = 0x00000001ULL;
constexpr uint64_t kPosePositionValidBit = 0x00000002ULL;
constexpr uint64_t kPoseOrientationTrackedBit = 0x00000004ULL;
constexpr uint64_t kPosePositionTrackedBit = 0x00000008ULL;
constexpr uint64_t kPoseValidMask = kPoseOrientationValidBit | kPosePositionValidBit;
constexpr uint64_t kPoseTrackedMask = kPoseOrientationTrackedBit | kPosePositionTrackedBit;

struct PoseVec3 {
  float x = 0.f;
  float y = 0.f;
  float z = 0.f;
};

struct PoseQuat {
  float x = 0.f;
  float y = 0.f;
  float z = 0.f;
  float w = 1.f;
};

struct Pose6D {
  PoseVec3 position{};
  PoseQuat orientation{};
};

struct PoseSample {
  int64_t xrTimeNs = 0;
  int64_t hostSteadyNs = 0;
  uint64_t locationFlags = 0;
  Pose6D pose{};
};

struct RuntimeLocateResult {
  int32_t xrResult = 0;  // 0 == XR_SUCCESS
  uint64_t locationFlags = 0;
  Pose6D pose{};
};

using RuntimeLocateFn = std::function<RuntimeLocateResult(int64_t targetTimeNs)>;

enum class PoseLookupSource {
  RuntimeLocate = 0,               // Runtime historical xrLocateSpace resolved
  HistoryExact = 1,                // Exact timestamp match in VIEW ring buffer
  HistoryInterpolated = 2,         // Bracketed SLERP/LERP interpolation within maxBracketSpanNs
  HistoryExtrapolatedClamped = 3,  // Boundary hold (only when maxBoundaryClampOffsetNs > 0)
  HistorySpanExceeded = 4,         // Invalid: bracket span exceeded maxBracketSpanNs
  InvalidPose = 5,                 // Invalid: missing/zero target timestamp or invalid pose flags
  Unavailable = 6,                 // Unavailable: history empty or target outside history range
};

const char* poseLookupSourceName(PoseLookupSource source);

struct PoseLookupResult {
  bool valid = false;
  PoseLookupSource source = PoseLookupSource::Unavailable;
  Pose6D pose{};
  int64_t targetTimeNs = 0;
  int64_t resolvedTimeNs = 0;
  int64_t lowerSampleTimeNs = 0;
  int64_t upperSampleTimeNs = 0;
  int32_t runtimeXrResult = 0;
  bool runtimeAttempted = false;
  uint64_t locationFlags = 0;

  // Explicit bracket-span and offset diagnostics (in nanoseconds).
  // - bracketSpanNs: (t1 - t0) for bracketed lookups; 0 for runtime/exact; -1 if unbracketed.
  // - offsetBeforeNs: (target - t0) when lower bracket exists; -1 otherwise.
  // - offsetAfterNs: (t1 - target) when upper bracket exists; -1 otherwise.
  // - nearestOffsetNs: 0 for runtime/exact; min(|dt|) for bracketed or boundary; -1 if empty/invalid.
  // - signedBoundaryOffsetNs: <0 if target < oldest sample; >0 if target > newest; 0 otherwise.
  // - interpAlpha: interpolation parameter in [0, 1] for SLERP/LERP; -1.0 otherwise.
  int64_t bracketSpanNs = -1;
  int64_t offsetBeforeNs = -1;
  int64_t offsetAfterNs = -1;
  int64_t nearestOffsetNs = -1;
  int64_t signedBoundaryOffsetNs = 0;
  double interpAlpha = -1.0;
};

struct PoseHistoryConfig {
  // 8192 samples ~= 91 seconds at 90 Hz (~512 KiB).
  size_t capacity = 8192;
  // Maximum allowed bracket span (t1 - t0) for SLERP/LERP fallback (default 50 ms).
  int64_t maxBracketSpanNs = 50LL * 1000LL * 1000LL;
  // Maximum allowed boundary clamp (zero-order extrapolation) offset.
  // Default 0: never extrapolate outside the recorded pose history.
  int64_t maxBoundaryClampOffsetNs = 0;
  // If true, Stage 1 runtime lookup requires both VALID and TRACKED bits;
  // otherwise VALID bits suffice (locationFlags are always logged verbatim).
  bool requireTrackedForRuntimeLocate = false;
};

struct PoseHistoryStats {
  uint64_t totalSamplesReceived = 0;
  uint64_t validSamplesStored = 0;
  uint64_t invalidSamplesRejected = 0;
  uint64_t nonMonotonicSamples = 0;
  size_t currentBuffered = 0;
  int64_t firstTimeNs = 0;
  int64_t lastTimeNs = 0;
  int64_t minSampleDtNs = 0;
  int64_t maxSampleDtNs = 0;
  int64_t sumSampleDtNs = 0;
  uint64_t dtCount = 0;
  uint64_t lookupTotal = 0;
  uint64_t lookupRuntimeHits = 0;
  uint64_t lookupHistoryExact = 0;
  uint64_t lookupHistoryInterpolated = 0;
  uint64_t lookupHistoryExtrapolatedClamped = 0;
  uint64_t lookupHistorySpanExceeded = 0;
  uint64_t lookupInvalidPose = 0;
  uint64_t lookupUnavailable = 0;
  int64_t maxFallbackBracketSpanNs = 0;
  int64_t maxFallbackNearestOffsetNs = 0;

  double effectiveHz() const;
  double meanSampleDtMs() const;
};

bool isFinitePose(const Pose6D& pose);
bool normalizeQuat(const PoseQuat& in, PoseQuat& out);
PoseQuat slerpShortestPath(const PoseQuat& q0, const PoseQuat& q1, double alpha);
Pose6D interpolatePose(const Pose6D& p0, const Pose6D& p1, double alpha);

std::string formatPoseSampleCsvRow(uint64_t seq, const PoseSample& sample);
std::string formatPoseLookupDiagnostic(const PoseLookupResult& result);

class PoseHistory {
 public:
  explicit PoseHistory(PoseHistoryConfig config = {});

  // Records a VIEW-in-LOCAL pose sample into the ring buffer if valid and monotonic.
  bool recordSample(const PoseSample& sample);

  // Looks up VIEW-in-LOCAL pose at targetTimeNs:
  // 0) If targetTimeNs <= 0, immediately returns InvalidPose (never substitutes current pose).
  // 1) If runtimeLocate is provided, attempts historical runtime xrLocateSpace first.
  // 2) On failure or invalid flags, falls back to ring-buffer exact/SLERP+LERP lookup.
  PoseLookupResult lookupPose(int64_t targetTimeNs,
                              const RuntimeLocateFn& runtimeLocate = nullptr);

  PoseHistoryStats stats() const;
  void clear();

 private:
  const PoseSample& atLogical(size_t logicalIndex) const;
  PoseSample& atLogical(size_t logicalIndex);

  PoseHistoryConfig config_{};
  mutable std::mutex mutex_;
  std::vector<PoseSample> ring_;
  size_t head_ = 0;
  size_t count_ = 0;
  PoseHistoryStats stats_{};
};

}  // namespace xrprobe
