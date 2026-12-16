// Host unit tests for V5.1 P0 PoseHistory:
// - 90+ Hz ingestion & ring-buffer wraparound
// - Runtime historical xrLocateSpace primary path and automatic fallback
// - Shortest-path quaternion SLERP (including antipodal sign flip) + position LERP
// - Explicit bracket-span and signed/nearest offset diagnostics
// - Span-exceeded rejection and boundary clamp limits
// - Concurrent writer/reader safety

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
  const auto q1 = yawQuat(kPi * 0.5);  // 90 deg yaw
  const auto mid = xrprobe::slerpShortestPath(q0, q1, 0.5);
  const auto expected = yawQuat(kPi * 0.25);  // 45 deg yaw
  assert(nearf(mid.x, expected.x) && nearf(mid.y, expected.y) && nearf(mid.z, expected.z) &&
         nearf(mid.w, expected.w));

  // Antipodal representation (-q1) must still interpolate along the shortest 45-degree path.
  const xrprobe::PoseQuat q1Neg{-q1.x, -q1.y, -q1.z, -q1.w};
  const auto midNeg = xrprobe::slerpShortestPath(q0, q1Neg, 0.5);
  const float dot =
      midNeg.x * expected.x + midNeg.y * expected.y + midNeg.z * expected.z + midNeg.w * expected.w;
  assert(std::abs(dot) > 0.9999f);
}

static void testRuntimeLocateAndFallback() {
  xrprobe::PoseHistoryConfig cfg;
  cfg.capacity = 16;  // Small capacity to also test wraparound
  cfg.maxBracketSpanNs = 50LL * 1000LL * 1000LL;
  cfg.maxBoundaryClampOffsetNs = 5LL * 1000LL * 1000LL;
  xrprobe::PoseHistory history(cfg);

  constexpr int64_t kStepNs = 11111111LL;  // ~90 Hz (11.111 ms)
  constexpr double kPi = 3.14159265358979323846;

  // Ingest 24 samples into capacity-16 ring buffer -> keeps samples [8..23].
  for (int i = 0; i < 24; ++i) {
    xrprobe::PoseSample s{};
    s.xrTimeNs = 1000000000LL + i * kStepNs;
    s.hostSteadyNs = 5000000000LL + i * kStepNs;
    s.locationFlags = xrprobe::kPoseValidMask | xrprobe::kPoseTrackedMask;
    s.pose.position = {static_cast<float>(i), static_cast<float>(i) * 0.5f, -1.f};
    s.pose.orientation = yawQuat((kPi / 36.0) * i);  // 5 deg per frame
    assert(history.recordSample(s));
  }

  // Invalid / non-monotonic samples must be rejected cleanly.
  {
    xrprobe::PoseSample bad{};
    bad.xrTimeNs = 1000000000LL + 25 * kStepNs;
    bad.locationFlags = xrprobe::kPoseOrientationValidBit;  // Missing position valid bit
    assert(!history.recordSample(bad));

    xrprobe::PoseSample older{};
    older.xrTimeNs = 1000000000LL + 10 * kStepNs;
    older.locationFlags = xrprobe::kPoseValidMask;
    assert(!history.recordSample(older));
  }

  const auto st0 = history.stats();
  assert(st0.currentBuffered == 16);
  assert(st0.effectiveHz() > 89.0 && st0.effectiveHz() < 91.0);

  // Stage 1: Runtime xrLocateSpace succeeds -> must return RuntimeLocate directly.
  const int64_t queryMid = 1000000000LL + 15 * kStepNs + kStepNs / 4;
  auto rtSuccess = [](int64_t) {
    xrprobe::RuntimeLocateResult r{};
    r.xrResult = 0;  // XR_SUCCESS
    r.locationFlags = xrprobe::kPoseValidMask | xrprobe::kPoseTrackedMask;
    r.pose.position = {42.f, 7.f, -3.f};
    r.pose.orientation = {0.f, 0.f, 0.f, 1.f};
    return r;
  };
  const auto resRt = history.lookupPose(queryMid, rtSuccess);
  assert(resRt.valid);
  assert(resRt.source == xrprobe::PoseLookupSource::RuntimeLocate);
  assert(resRt.runtimeAttempted && resRt.runtimeXrResult == 0);
  assert(resRt.bracketSpanNs == 0 && resRt.nearestOffsetNs == 0);
  assert(nearf(resRt.pose.position.x, 42.f));

  // Stage 1 fails (e.g. XR_ERROR_TIME_INVALID = -30) -> falls back to SLERP/LERP!
  auto rtFail = [](int64_t) {
    xrprobe::RuntimeLocateResult r{};
    r.xrResult = -30;  // XR_ERROR_TIME_INVALID
    r.locationFlags = 0;
    return r;
  };
  const auto resFallback = history.lookupPose(queryMid, rtFail);
  assert(resFallback.valid);
  assert(resFallback.source == xrprobe::PoseLookupSource::HistorySlerpLerp);
  assert(resFallback.runtimeAttempted && resFallback.runtimeXrResult == -30);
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

  // Exact ring buffer timestamp match
  const int64_t exactT = 1000000000LL + 16 * kStepNs;
  const auto resExact = history.lookupPose(exactT, rtFail);
  assert(resExact.valid && resExact.source == xrprobe::PoseLookupSource::HistoryExact);
  assert(resExact.bracketSpanNs == 0 && resExact.nearestOffsetNs == 0);

  // Boundary clamp within 5 ms vs unavailable beyond 5 ms
  const int64_t newestT = 1000000000LL + 23 * kStepNs;
  const auto resClamp = history.lookupPose(newestT + 3000000LL, rtFail);
  assert(resClamp.valid && resClamp.source == xrprobe::PoseLookupSource::HistoryNearestClamped);
  assert(resClamp.bracketSpanNs == -1 && resClamp.nearestOffsetNs == 3000000LL);
  assert(resClamp.signedBoundaryOffsetNs == 3000000LL);

  const auto resTooFar = history.lookupPose(newestT + 20000000LL, rtFail);
  assert(!resTooFar.valid && resTooFar.source == xrprobe::PoseLookupSource::Unavailable);
  assert(resTooFar.nearestOffsetNs == 20000000LL);
  assert(resTooFar.signedBoundaryOffsetNs == 20000000LL);

  // Span exceeded gap (> 50 ms) must not silently interpolate!
  xrprobe::PoseSample afterGap{};
  afterGap.xrTimeNs = newestT + 120000000LL;  // 120 ms gap
  afterGap.locationFlags = xrprobe::kPoseValidMask;
  afterGap.pose.position = {100.f, 0.f, 0.f};
  afterGap.pose.orientation = {0.f, 0.f, 0.f, 1.f};
  assert(history.recordSample(afterGap));
  const auto resGap = history.lookupPose(newestT + 60000000LL, rtFail);
  assert(!resGap.valid && resGap.source == xrprobe::PoseLookupSource::HistorySpanExceeded);
  assert(resGap.bracketSpanNs == 120000000LL);
  assert(resGap.nearestOffsetNs == 60000000LL);

  // Check formatting helpers produce non-empty explicit logs.
  const std::string diag = xrprobe::formatPoseLookupDiagnostic(resFallback);
  assert(diag.find("source=history_slerp_lerp") != std::string::npos);
  assert(diag.find("bracketSpanNs=") != std::string::npos);
  assert(diag.find("nearestOffsetNs=") != std::string::npos);
}

static void testConcurrency() {
  xrprobe::PoseHistory history;
  std::atomic<bool> done{false};
  std::thread writer([&] {
    for (int i = 1; i <= 500; ++i) {
      xrprobe::PoseSample s{};
      s.xrTimeNs = static_cast<int64_t>(i) * 10000000LL;  // 100 Hz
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
  std::cout << "PoseHistory tests passed: 90+ Hz ring buffer, runtime xrLocateSpace primary, SLERP/LERP fallback, bracket-span/offset diagnostics\n";
  return 0;
}
