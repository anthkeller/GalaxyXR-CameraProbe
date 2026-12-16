#pragma once
// V5.1 P0: Machine-readable dataset_manifest.json generator with RFC 8259
// escaping, finite-number sanitization, and atomic .tmp -> rename() commit.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace xrprobe {

struct ExtensionRecord {
  std::string name;
  uint32_t version = 0;
};

struct DatasetManifest {
  // Schema & build identity
  std::string schemaVersion = "v5.1-p0-raw-depth-1.0";
  std::string applicationVersion = "4.9+v5.1-p0";
  std::string gitCommitSha = "unknown";
  std::string baselineCommitSha = "e5ca4905a2f79c5d17cc3b3999011e74ea11535a";

  // Device & OpenXR runtime identity
  std::string deviceManufacturer = "unknown";
  std::string deviceModel = "unknown";
  std::string deviceName = "unknown";
  std::string androidRelease = "unknown";
  std::string androidSdkInt = "unknown";
  std::string buildFingerprint = "unknown";
  std::string openxrRuntimeName = "unknown";
  std::string openxrRuntimeVersion = "0.0.0";
  std::string openxrSystemName = "unknown";
  uint32_t openxrVendorId = 0;
  bool supportsDepthTracking = false;

  // Extensions
  std::vector<ExtensionRecord> supportedExtensions;
  std::vector<std::string> enabledExtensions;

  // Requested and actual capture frequency
  int requestedIntervalMs = 100;
  double requestedDepthFps = 10.0;
  double actualDepthFps = 0.0;
  double actualPoseHz = 0.0;
  double poseMeanDtMs = 0.0;
  int64_t poseMinDtNs = 0;
  int64_t poseMaxDtNs = 0;

  // Depth resolution, format, and integrity guarantees
  int depthWidth = 0;
  int depthHeight = 0;
  uint64_t swapchainFlags = 0;
  uint32_t swapchainImageCount = 0;
  std::string depthStreamMode = "unavailable";  // "raw" or "smooth_fallback"
  bool confidenceAvailable = false;
  std::string depthUnits = "meters";
  std::string depthEncoding = "float32_ieee754";
  std::string confidenceEncoding = "uint8_0_to_255";
  std::string pixelOrdering = "row_major_contiguous_per_eye_native_runtime_order_unmodified";
  std::string binaryEndianness = "little_endian";

  // Async writer limits & policy
  size_t ramQueueCapBytes = 128ULL * 1024ULL * 1024ULL;
  uint64_t minFreeDiskBytes = 1536ULL * 1024ULL * 1024ULL;
  std::string queueOverflowPolicy = "drop_newest_atomic_stereo_pair_non_blocking";

  // Frame, pose, and writer counts
  uint64_t depthAcquireAttempts = 0;
  uint64_t depthCapturedPairs = 0;
  uint64_t depthEnqueuedPairs = 0;
  uint64_t depthWrittenPairs = 0;
  uint64_t depthDroppedRamCapPairs = 0;
  uint64_t depthDroppedDiskFloorPairs = 0;
  uint64_t depthDuplicateExposureFrames = 0;
  uint64_t depthUnavailableAttempts = 0;
  uint64_t depthZeroExposureFrames = 0;
  uint64_t depthAcquireErrors = 0;
  uint64_t depthSmoothFallbackPairs = 0;

  uint64_t poseSamplesReceived = 0;
  uint64_t poseSamplesValidStored = 0;
  uint64_t poseSamplesInvalidRejected = 0;
  uint64_t poseSamplesNonMonotonic = 0;
  uint64_t poseLocateErrors = 0;
  uint64_t poseCsvDropped = 0;

  uint64_t poseLookupsTotal = 0;
  uint64_t poseLookupRuntimeHits = 0;
  uint64_t poseLookupHistoryExact = 0;
  uint64_t poseLookupHistoryInterpolated = 0;
  uint64_t poseLookupHistoryExtrapolatedClamped = 0;
  uint64_t poseLookupHistorySpanExceeded = 0;
  uint64_t poseLookupInvalidPose = 0;
  uint64_t poseLookupUnavailable = 0;
  int64_t poseMaxFallbackBracketSpanNs = 0;
  int64_t poseMaxFallbackNearestOffsetNs = 0;

  uint64_t writerWrittenFiles = 0;
  uint64_t writerWrittenCsvRows = 0;
  uint64_t writerWrittenBytes = 0;
  size_t writerPeakRamBytes = 0;
  double writerPeakQueueUtilizationPct = 0.0;
  uint64_t writerIoErrors = 0;
  bool writerDiskFloorTripped = false;
  bool writerStatvfsError = false;
  uint64_t writerInitialFreeDiskBytes = 0;
  uint64_t writerLastFreeDiskBytes = 0;

  // Duration & completion status
  int requestedDurationSeconds = 0;
  double actualDurationSeconds = 0.0;
  std::string completionStatus = "incomplete";
  bool cancelled = false;
  bool referenceSpaceChangeStopped = false;
  std::string errorMessage;
};

inline std::string detectHostEndianness() {
  const uint16_t probe = 0x0102;
  const auto* bytes = reinterpret_cast<const uint8_t*>(&probe);
  return bytes[0] == 0x02 ? "little_endian" : "big_endian";
}

inline std::string jsonEscape(const std::string& input) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : input) {
    switch (c) {
      case '"':
        out << "\\\"";
        break;
      case '\\':
        out << "\\\\";
        break;
      case '\b':
        out << "\\b";
        break;
      case '\f':
        out << "\\f";
        break;
      case '\n':
        out << "\\n";
        break;
      case '\r':
        out << "\\r";
        break;
      case '\t':
        out << "\\t";
        break;
      default:
        if (c < 0x20) {
          out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c) << std::dec;
        } else {
          out << static_cast<char>(c);
        }
        break;
    }
  }
  out << '"';
  return out.str();
}

inline std::string jsonNumber(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream out;
  out << std::fixed << std::setprecision(6) << v;
  return out.str();
}

inline std::string serializeDatasetManifestJson(const DatasetManifest& m) {
  std::ostringstream o;
  o << "{\n";
  o << "  \"schema_version\": " << jsonEscape(m.schemaVersion) << ",\n";
  o << "  \"build\": {\n";
  o << "    \"application_version\": " << jsonEscape(m.applicationVersion) << ",\n";
  o << "    \"git_commit_sha\": " << jsonEscape(m.gitCommitSha) << ",\n";
  o << "    \"baseline_commit_sha\": " << jsonEscape(m.baselineCommitSha) << "\n";
  o << "  },\n";
  o << "  \"device_and_runtime\": {\n";
  o << "    \"manufacturer\": " << jsonEscape(m.deviceManufacturer) << ",\n";
  o << "    \"model\": " << jsonEscape(m.deviceModel) << ",\n";
  o << "    \"device\": " << jsonEscape(m.deviceName) << ",\n";
  o << "    \"android_release\": " << jsonEscape(m.androidRelease) << ",\n";
  o << "    \"android_sdk_int\": " << jsonEscape(m.androidSdkInt) << ",\n";
  o << "    \"build_fingerprint\": " << jsonEscape(m.buildFingerprint) << ",\n";
  o << "    \"openxr_runtime_name\": " << jsonEscape(m.openxrRuntimeName) << ",\n";
  o << "    \"openxr_runtime_version\": " << jsonEscape(m.openxrRuntimeVersion) << ",\n";
  o << "    \"openxr_system_name\": " << jsonEscape(m.openxrSystemName) << ",\n";
  o << "    \"openxr_vendor_id\": " << m.openxrVendorId << ",\n";
  o << "    \"supports_depth_tracking\": " << (m.supportsDepthTracking ? "true" : "false") << "\n";
  o << "  },\n";

  o << "  \"openxr_extensions\": {\n";
  o << "    \"supported\": [";
  for (size_t i = 0; i < m.supportedExtensions.size(); ++i) {
    if (i > 0) o << ',';
    o << "\n      {\"name\": " << jsonEscape(m.supportedExtensions[i].name)
      << ", \"version\": " << m.supportedExtensions[i].version << "}";
  }
  if (!m.supportedExtensions.empty()) o << "\n    ";
  o << "],\n";
  o << "    \"enabled\": [";
  for (size_t i = 0; i < m.enabledExtensions.size(); ++i) {
    if (i > 0) o << ", ";
    o << jsonEscape(m.enabledExtensions[i]);
  }
  o << "]\n";
  o << "  },\n";

  o << "  \"capture_frequency\": {\n";
  o << "    \"requested_interval_ms\": " << m.requestedIntervalMs << ",\n";
  o << "    \"requested_depth_fps\": " << jsonNumber(m.requestedDepthFps) << ",\n";
  o << "    \"actual_depth_fps\": " << jsonNumber(m.actualDepthFps) << ",\n";
  o << "    \"actual_pose_hz\": " << jsonNumber(m.actualPoseHz) << ",\n";
  o << "    \"pose_mean_dt_ms\": " << jsonNumber(m.poseMeanDtMs) << ",\n";
  o << "    \"pose_min_dt_ns\": " << m.poseMinDtNs << ",\n";
  o << "    \"pose_max_dt_ns\": " << m.poseMaxDtNs << "\n";
  o << "  },\n";

  o << "  \"depth_format\": {\n";
  o << "    \"width\": " << m.depthWidth << ",\n";
  o << "    \"height\": " << m.depthHeight << ",\n";
  o << "    \"swapchain_flags\": " << m.swapchainFlags << ",\n";
  o << "    \"swapchain_image_count\": " << m.swapchainImageCount << ",\n";
  o << "    \"stream_mode\": " << jsonEscape(m.depthStreamMode) << ",\n";
  o << "    \"confidence_available\": " << (m.confidenceAvailable ? "true" : "false") << ",\n";
  o << "    \"depth_units\": " << jsonEscape(m.depthUnits) << ",\n";
  o << "    \"depth_encoding\": " << jsonEscape(m.depthEncoding) << ",\n";
  o << "    \"confidence_encoding\": " << jsonEscape(m.confidenceEncoding) << ",\n";
  o << "    \"pixel_ordering\": " << jsonEscape(m.pixelOrdering) << ",\n";
  o << "    \"binary_endianness\": " << jsonEscape(m.binaryEndianness) << ",\n";
  o << "    \"filtering_applied\": false,\n";
  o << "    \"normalization_applied\": false,\n";
  o << "    \"resizing_applied\": false,\n";
  o << "    \"smoothing_applied_by_app\": false\n";
  o << "  },\n";

  o << "  \"conventions\": {\n";
  o << "    \"reference_space\": \"XR_REFERENCE_SPACE_TYPE_LOCAL\",\n";
  o << "    \"headset_pose_space\": \"XR_REFERENCE_SPACE_TYPE_VIEW\",\n";
  o << "    \"handedness\": \"right_handed\",\n";
  o << "    \"up_axis\": \"+Y\",\n";
  o << "    \"forward_axis\": \"-Z\",\n";
  o << "    \"linear_units\": \"meters\",\n";
  o << "    \"xr_time_domain\": \"openxr_xrtime_int64_nanoseconds\",\n";
  o << "    \"host_clock_domain\": \"cpp_steady_clock_int64_nanoseconds\",\n";
  o << "    \"clock_domains_distinct\": true,\n";
  o << "    \"stereo_exposure_timestamp_shared\": true,\n";
  o << "    \"depth_camera_pose_vs_headset_view_pose\": \"depth_tx..qw are per-eye XrDepthViewANDROID poses in LOCAL; view_tx..qw are VIEW-in-LOCAL headset poses queried strictly at exposure_xr_time_ns\",\n";
  o << "    \"queue_overflow_policy\": " << jsonEscape(m.queueOverflowPolicy) << ",\n";
  o << "    \"ram_queue_cap_bytes\": " << m.ramQueueCapBytes << ",\n";
  o << "    \"min_free_disk_bytes\": " << m.minFreeDiskBytes << "\n";
  o << "  },\n";

  o << "  \"frame_counts\": {\n";
  o << "    \"depth_acquire_attempts\": " << m.depthAcquireAttempts << ",\n";
  o << "    \"depth_captured_pairs\": " << m.depthCapturedPairs << ",\n";
  o << "    \"depth_enqueued_pairs\": " << m.depthEnqueuedPairs << ",\n";
  o << "    \"depth_written_pairs\": " << m.depthWrittenPairs << ",\n";
  o << "    \"depth_dropped_ram_cap_pairs\": " << m.depthDroppedRamCapPairs << ",\n";
  o << "    \"depth_dropped_disk_floor_pairs\": " << m.depthDroppedDiskFloorPairs << ",\n";
  o << "    \"depth_duplicate_exposure_frames\": " << m.depthDuplicateExposureFrames << ",\n";
  o << "    \"depth_unavailable_attempts\": " << m.depthUnavailableAttempts << ",\n";
  o << "    \"depth_zero_exposure_frames\": " << m.depthZeroExposureFrames << ",\n";
  o << "    \"depth_acquire_errors\": " << m.depthAcquireErrors << ",\n";
  o << "    \"depth_smooth_fallback_pairs\": " << m.depthSmoothFallbackPairs << ",\n";
  o << "    \"pose_samples_received\": " << m.poseSamplesReceived << ",\n";
  o << "    \"pose_samples_valid_stored\": " << m.poseSamplesValidStored << ",\n";
  o << "    \"pose_samples_invalid_rejected\": " << m.poseSamplesInvalidRejected << ",\n";
  o << "    \"pose_samples_non_monotonic\": " << m.poseSamplesNonMonotonic << ",\n";
  o << "    \"pose_locate_errors\": " << m.poseLocateErrors << ",\n";
  o << "    \"pose_csv_dropped\": " << m.poseCsvDropped << ",\n";
  o << "    \"pose_lookups_total\": " << m.poseLookupsTotal << ",\n";
  o << "    \"pose_lookup_runtime_hits\": " << m.poseLookupRuntimeHits << ",\n";
  o << "    \"pose_lookup_history_exact\": " << m.poseLookupHistoryExact << ",\n";
  o << "    \"pose_lookup_history_interpolated\": " << m.poseLookupHistoryInterpolated << ",\n";
  o << "    \"pose_lookup_history_extrapolated_clamped\": " << m.poseLookupHistoryExtrapolatedClamped << ",\n";
  o << "    \"pose_lookup_history_span_exceeded\": " << m.poseLookupHistorySpanExceeded << ",\n";
  o << "    \"pose_lookup_invalid_pose\": " << m.poseLookupInvalidPose << ",\n";
  o << "    \"pose_lookup_unavailable\": " << m.poseLookupUnavailable << ",\n";
  o << "    \"pose_max_fallback_bracket_span_ns\": " << m.poseMaxFallbackBracketSpanNs << ",\n";
  o << "    \"pose_max_fallback_nearest_offset_ns\": " << m.poseMaxFallbackNearestOffsetNs << ",\n";
  o << "    \"writer_written_files\": " << m.writerWrittenFiles << ",\n";
  o << "    \"writer_written_csv_rows\": " << m.writerWrittenCsvRows << ",\n";
  o << "    \"writer_written_bytes\": " << m.writerWrittenBytes << ",\n";
  o << "    \"writer_peak_ram_bytes\": " << m.writerPeakRamBytes << ",\n";
  o << "    \"writer_peak_queue_utilization_pct\": " << jsonNumber(m.writerPeakQueueUtilizationPct) << ",\n";
  o << "    \"writer_io_errors\": " << m.writerIoErrors << ",\n";
  o << "    \"writer_disk_floor_tripped\": " << (m.writerDiskFloorTripped ? "true" : "false") << ",\n";
  o << "    \"writer_statvfs_error\": " << (m.writerStatvfsError ? "true" : "false") << ",\n";
  o << "    \"writer_initial_free_disk_bytes\": " << m.writerInitialFreeDiskBytes << ",\n";
  o << "    \"writer_last_free_disk_bytes\": " << m.writerLastFreeDiskBytes << "\n";
  o << "  },\n";

  o << "  \"recording_duration\": {\n";
  o << "    \"requested_seconds\": " << m.requestedDurationSeconds << ",\n";
  o << "    \"actual_elapsed_seconds\": " << jsonNumber(m.actualDurationSeconds) << "\n";
  o << "  },\n";

  o << "  \"completion\": {\n";
  o << "    \"status\": " << jsonEscape(m.completionStatus) << ",\n";
  o << "    \"cancelled\": " << (m.cancelled ? "true" : "false") << ",\n";
  o << "    \"disk_floor_tripped\": " << (m.writerDiskFloorTripped ? "true" : "false") << ",\n";
  o << "    \"reference_space_change_stopped\": " << (m.referenceSpaceChangeStopped ? "true" : "false") << ",\n";
  o << "    \"error_message\": " << jsonEscape(m.errorMessage) << "\n";
  o << "  }\n";
  o << "}\n";
  return o.str();
}

inline bool writeDatasetManifestAtomic(const std::string& dir, const DatasetManifest& manifest) {
  const std::string finalPath = dir + "/dataset_manifest.json";
  const std::string tmpPath = finalPath + ".tmp";
  const std::string json = serializeDatasetManifestJson(manifest);
  std::ofstream out(tmpPath, std::ios::binary | std::ios::trunc);
  if (!out) return false;
  out.write(json.data(), static_cast<std::streamsize>(json.size()));
  out.flush();
  out.close();
  if (!out) {
    std::remove(tmpPath.c_str());
    return false;
  }
  if (std::rename(tmpPath.c_str(), finalPath.c_str()) != 0) {
    std::remove(tmpPath.c_str());
    return false;
  }
  return true;
}

}  // namespace xrprobe
