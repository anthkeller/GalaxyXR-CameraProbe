// Host unit tests for V5.1 P0 PoseHistory:
// - 90+ Hz ingestion & ring-buffer wraparound
// - Runtime historical xrLocateSpace primary path and automatic fallback
// - Missing/zero exposure timestamp -> InvalidPose (never substitutes current pose)
// - Default no-extrapolation out-of-range rejection vs explicit extrapolated clamp mode
// - Shortest-path quaternion SLERP (including antipodal sign flip) + position LERP
// - Explicit bracket-span, lower/upper sample timestamps, and offset diagnostics
// - Span-exceeded rejection and concurrent writer/reader safety

#include "PoseHistory.h"

#include <atomic>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <thread>

static bool nearf(float a, float b, float eps = 1e-4f) {
  return std::abs(a - b) <= eps;
}

static xrprobe::PoseQuat yawQuat(double radians) {
  const double half = radians * 0.5;
  return {0.f, static_cast<float>(std::sin(half)), 0.f, static_cast<float>(std::cos(half))};
}

static void testSlerpAndAntipodal() {
  constexpr double kPi = 3.14159265358979323846;
  const auto q0 = yawQuat(0.0);
  const auto q1 = yawQuat(kPi * 0.5);
  const auto mid = xrprobe::slerpShortestPath(q0, q1, 0.5);
  const auto expected = yawQuat(kPi * 0.25);
  assert(nearf(mid.x, expected.x) && nearf(mid.y, expected.y) && nearf(mid.z, expected.z) &&
         nearf(mid.w, expected.w));

  const xrprobe::PoseQuat q1Neg{-q1.x, -q1.y, -q1.z, -q1.w};
  const auto midNeg = xrprobe::slerpShortestPath(q0, q1Neg, 0.5);
  const float dot =
      midNeg.x * expected.x + midNeg.y * expected.y + midNeg.z * expected.z + midNeg.w * expected.w;
  assert(std::abs(dot) > 0.9999f);
}

static void testRuntimeLocateAndFallback() {
  xrprobe::PoseHistoryConfig cfg;
  cfg.capacity = 16;
  cfg.maxBracketSpanNs = 50LL * 1000LL * 1000LL;
  // Verify default config disables extrapolation (maxBoundaryClampOffsetNs == 0).
  assert(cfg.maxBoundaryClampOffsetNs == 0);
  xrprobe::PoseHistory history(cfg);

  constexpr int64_t kStepNs = 11111111LL;  // ~90 Hz
  constexpr double kPi = 3.14159265358979323846;

  // Missing/zero exposure timestamp must return InvalidPose (never substitute latest pose).
  {
    const auto resZero = history.lookupPose(0);
    assert(!resZero.valid && resZero.source == xrprobe::PoseLookupSource::InvalidPose);
  }

  // Runtime returned invalid flags with empty history -> InvalidPose.
  {
    auto rtBadFlags = [](int64_t) {
      xrprobe::RuntimeLocateResult r{};
      r.xrResult = 0;  // XR_SUCCESS, but invalid pose flags!
      r.locationFlags = xrprobe::kPoseOrientationValidBit;  // Missing POSITION_VALID
      return r;
    };
    const auto resBad = history.lookupPose(123456789LL, rtBadFlags);
    assert(!resBad.valid && resBad.source == xrprobe::PoseLookupSource::InvalidPose);
  }

  // Ingest 24 samples into capacity-16 ring buffer -> keeps samples [8..23].
  for (int i = 0; i < 24; ++i) {
    xrprobe::PoseSample s{};
    s.xrTimeNs = 1000000000LL + i * kStepNs;
    s.hostSteadyNs = 5000000000LL + i * kStepNs;
    s.locationFlags = xrprobe::kPoseValidMask | xrprobe::kPoseTrackedMask;
    s.pose.position = {static_cast<float>(i), static_cast<float>(i) * 0.5f, -1.f};
    s.pose.orientation = yawQuat((kPi / 36.0) * i);
    assert(history.recordSample(s));
  }

  // Invalid / NaN / non-monotonic samples must be rejected cleanly.
  {
    xrprobe::PoseSample badFlags{};
    badFlags.xrTimeNs = 1000000000LL + 25 * kStepNs;
    badFlags.locationFlags = xrprobe::kPoseOrientationValidBit;
    assert(!history.recordSample(badFlags));

    xrprobe::PoseSample badNan{};
    badNan.xrTimeNs = 1000000000LL + 26 * kStepNs;
    badNan.locationFlags = xrprobe::kPoseValidMask;
    badNan.pose.position = {std::numeric_limits<float>::quiet_NaN(), 0.f, 0.f};
    assert(!history.recordSample(badNan));

    xrprobe::PoseSample older{};
    older.xrTimeNs = 1000000000LL + 10 * kStepNs;
    older.locationFlags = xrprobe::kPoseValidMask;
    assert(!history.recordSample(older));
  }

  const auto st0 = history.stats();
  assert(st0.currentBuffered == 16);
  assert(st0.effectiveHz() > 89.0 && st0.effectiveHz() < 91.0);

  // Stage 1: Runtime xrLocateSpace succeeds -> RuntimeLocate.
  const int64_t queryMid = 1000000000LL + 15 * kStepNs + kStepNs / 4;
  auto rtSuccess = [](int64_t) {
    xrprobe::RuntimeLocateResult r{};
    r.xrResult = 0;
    r.locationFlags = xrprobe::kPoseValidMask | xrprobe::kPoseTrackedMask;
    r.pose.position = {42.f, 7.f, -3.f};
    r.pose.orientation = {0.f, 0.f, 0.f, 1.f};
    return r;
  };
  const auto resRt = history.lookupPose(queryMid, rtSuccess);
  assert(resRt.valid && resRt.source == xrprobe::PoseLookupSource::RuntimeLocate);
  assert(resRt.bracketSpanNs == 0 && resRt.nearestOffsetNs == 0);
  assert(nearf(resRt.pose.position.x, 42.f));

  // Stage 1 fails (XR_ERROR_TIME_INVALID) -> falls back to HistoryInterpolated!
  auto rtFail = [](int64_t) {
    xrprobe::RuntimeLocateResult r{};
    r.xrResult = -30;
    r.locationFlags = 0;
    return r;
  };
  const auto resFallback = history.lookupPose(queryMid, rtFail);
  assert(resFallback.valid);
  assert(resFallback.source == xrprobe::PoseLookupSource::HistoryInterpolated);
  assert(resFallback.lowerSampleTimeNs == 1000000000LL + 15 * kStepNs);
  assert(resFallback.upperSampleTimeNs == 1000000000LL + 16 * kStepNs);
  assert(resFallback.bracketSpanNs == kStepNs);
  assert(resFallback.offsetBeforeNs == kStepNs / 4);
  assert(resFallback.offsetAfterNs == kStepNs - kStepNs / 4);
  assert(resFallback.nearestOffsetNs == kStepNs / 4);
  assert(std::abs(resFallback.interpAlpha - 0.25) < 1e-4);
  assert(nearf(resFallback.pose.position.x, 15.25f, 1e-3f));
  assert(nearf(resFallback.pose.position.y, 7.625f, 1e-3f));
  const auto expectedQ = yawQuat((kPi / 36.0) * 15.25);
  assert(nearf(resFallback.pose.orientation.y, expectedQ.y, 1e-3f));
  assert(nearf(resFallback.pose.orientation.w, expectedQ.w, 1e-3f));

  // Exact match
  const int64_t exactT = 1000000000LL + 16 * kStepNs;
  const auto resExact = history.lookupPose(exactT, rtFail);
  assert(resExact.valid && resExact.source == xrprobe::PoseLookupSource::HistoryExact);
  assert(resExact.lowerSampleTimeNs == exactT && resExact.upperSampleTimeNs == exactT);

  // Default config must REJECT out-of-range timestamps (no silent extrapolation!).
  const int64_t newestT = 1000000000LL + 23 * kStepNs;
  const auto resNoExtrap = history.lookupPose(newestT + 1000000LL, rtFail);
  assert(!resNoExtrap.valid && resNoExtrap.source == xrprobe::PoseLookupSource::Unavailable);
  assert(resNoExtrap.signedBoundaryOffsetNs == 1000000LL);

  // Span exceeded gap (> 50 ms) must not silently interpolate.
  xrprobe::PoseSample afterGap{};
  afterGap.xrTimeNs = newestT + 120000000LL;
  afterGap.locationFlags = xrprobe::kPoseValidMask;
  afterGap.pose.position = {100.f, 0.f, 0.f};
  afterGap.pose.orientation = {0.f, 0.f, 0.f, 1.f};
  assert(history.recordSample(afterGap));
  const auto resGap = history.lookupPose(newestT + 60000000LL, rtFail);
  assert(!resGap.valid && resGap.source == xrprobe::PoseLookupSource::HistorySpanExceeded);
  assert(resGap.bracketSpanNs == 120000000LL);

  // When boundary clamp is explicitly configured, label it explicitly as extrapolated.
  xrprobe::PoseHistoryConfig extrapCfg;
  extrapCfg.maxBoundaryClampOffsetNs = 5LL * 1000LL * 1000LL;
  xrprobe::PoseHistory extrapHistory(extrapCfg);
  xrprobe::PoseSample s0{};
  s0.xrTimeNs = 1000000000LL;
  s0.locationFlags = xrprobe::kPoseValidMask;
  assert(extrapHistory.recordSample(s0));
  const auto resExtrap = extrapHistory.lookupPose(1002000000LL, rtFail);
  assert(resExtrap.valid &&
         resExtrap.source == xrprobe::PoseLookupSource::HistoryExtrapolatedClamped);
  assert(resExtrap.signedBoundaryOffsetNs == 2000000LL);

  const std::string diag = xrprobe::formatPoseLookupDiagnostic(resFallback);
  assert(diag.find("source=history_interpolated") != std::string::npos);
  assert(diag.find("bracketSpanNs=") != std::string::npos);
}

static void testConcurrency() {
  xrprobe::PoseHistory history;
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (int i = 1; i <= 500; ++i) {
      xrprobe::PoseSample s{};
      s.xrTimeNs = static_cast<int64_t>(i) * 10000000LL;
      s.locationFlags = xrprobe::kPoseValidMask;
      s.pose.position = {static_cast<float>(i) * 0.01f, 0.f, 0.f};
      s.pose.orientation = {0.f, 0.f, 0.f, 1.f};
      history.recordSample(s);
    }
    done.store(true);
  });

  int queries = 0;
  while (!done.load() || queries < 50) {
    const auto r = history.lookupPose(250000000LL);
    (void)r;
    ++queries;
  }
  writer.join();
  const auto st = history.stats();
  assert(st.validSamplesStored == 500);
  assert(st.effectiveHz() > 99.0 && st.effectiveHz() < 101.0);
}

int main() {
  testSlerpAndAntipodal();
  testRuntimeLocateAndFallback();
  testConcurrency();
  std::cout << "PoseHistory tests passed: runtime locate, interpolated, no-extrapolation default, invalid/unavailable pose classification, concurrency\n";
  return 0;
}
