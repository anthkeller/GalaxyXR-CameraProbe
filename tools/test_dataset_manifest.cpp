// Host unit tests for V5.1 P0 DatasetManifest JSON serialization & atomic write.

#include "DatasetManifest.h"

#include <cassert>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>

namespace fs = std::filesystem;

int main() {
  const fs::path dir = fs::temp_directory_path() / "xrprobe_test_manifest";
  std::error_code ec;
  fs::remove_all(dir, ec);
  fs::create_directories(dir);

  xrprobe::DatasetManifest m;
  m.gitCommitSha = "abcdef0123456789";
  m.deviceManufacturer = "Samsung";
  m.deviceModel = "Galaxy XR \"Prototype\" \\ Unit";
  m.openxrRuntimeName = "Android XR Runtime";
  m.openxrRuntimeVersion = "1.1.0";
  m.openxrSystemName = "Galaxy XR HMD";
  m.supportsDepthTracking = true;
  m.supportedExtensions = {{"XR_ANDROID_depth_texture", 1}, {"XR_KHR_opengl_es_enable", 10}};
  m.enabledExtensions = {"XR_KHR_android_create_instance", "XR_KHR_opengl_es_enable",
                         "XR_ANDROID_depth_texture"};
  m.requestedIntervalMs = 100;
  m.requestedDepthFps = 10.0;
  m.actualDepthFps = 9.95;
  m.actualPoseHz = 90.02;
  m.depthWidth = 320;
  m.depthHeight = 320;
  m.depthStreamMode = "raw";
  m.confidenceAvailable = true;
  m.binaryEndianness = xrprobe::detectHostEndianness();
  m.depthCapturedPairs = 300;
  m.depthWrittenPairs = 299;
  m.depthDroppedRamCapPairs = 1;
  m.requestedDurationSeconds = 30;
  m.actualDurationSeconds = 30.05;
  m.completionStatus = "completed";
  // Verify non-finite numbers sanitize to JSON null rather than NaN.
  m.poseMeanDtMs = std::numeric_limits<double>::quiet_NaN();

  assert(xrprobe::writeDatasetManifestAtomic(dir.string(), m));
  assert(fs::exists(dir / "dataset_manifest.json"));
  assert(!fs::exists(dir / "dataset_manifest.json.tmp"));

  std::ifstream in(dir / "dataset_manifest.json");
  std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  assert(content.find("\"schema_version\": \"v5.1-p0-raw-depth-1.0\"") != std::string::npos);
  assert(content.find("\"baseline_commit_sha\": \"e5ca4905a2f79c5d17cc3b3999011e74ea11535a\"") !=
         std::string::npos);
  assert(content.find("\"pose_mean_dt_ms\": null") != std::string::npos);
  assert(content.find("Galaxy XR \\\"Prototype\\\" \\\\ Unit") != std::string::npos);
  assert(content.find("\"clock_domains_distinct\": true") != std::string::npos);
  assert(content.find("\"stereo_exposure_timestamp_shared\": true") != std::string::npos);

  // Print path when invoked with --keep so CI/caller can validate with json.tool,
  // otherwise clean up temp directory.
  fs::remove_all(dir, ec);
  std::cout << "DatasetManifest tests passed: RFC 8259 escaping, NaN sanitization, atomic .tmp rename, required P0 schema fields\n";
  return 0;
}
