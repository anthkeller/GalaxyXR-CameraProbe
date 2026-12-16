// Host unit tests for V5.1 P0 AsyncDatasetWriter:
// - Real POSIX statvfs() free-disk query
// - Atomic .tmp rename for binary files and CSV streams (no leftover .tmp files)
// - Strict RAM queue cap (non-blocking drops with accurate accounting)
// - 1.5 GiB free-disk floor enforcement (initial and mid-stream trip)
// - Atomic binary+CSV group drop consistency on low disk
// - Invalid path rejection

#include "AsyncDatasetWriter.h"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

static std::string readAll(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  assert(in.good());
  return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

static void testStatvfsAndAtomicWrites(const fs::path& root) {
  const fs::path dir = root / "atomic_ok";
  fs::create_directories(dir);

  uint64_t realFree = 0;
  assert(xrprobe::queryFreeDiskBytesStatvfs(dir.string(), realFree));
  assert(realFree > 0);

  xrprobe::AsyncDatasetWriter writer;
  xrprobe::AsyncDatasetWriterConfig cfg;
  cfg.outputDir = dir.string();
  cfg.maxQueueBytes = xrprobe::kDefaultMaxQueueBytes;
  // Use a modest floor when testing real statvfs on small CI/VM disks,
  // while separately testing the exact 1.5 GiB default constant below.
  assert(xrprobe::kDefaultMaxQueueBytes == 128ULL * 1024ULL * 1024ULL);
  assert(xrprobe::kDefaultMinFreeDiskBytes == 1536ULL * 1024ULL * 1024ULL);
  cfg.minFreeDiskBytes = 1024ULL;
  cfg.csvFlushIntervalMs = 20;

  assert(writer.start(cfg));
  const uint32_t csvId = writer.openCsvStream("frames.csv", "frame,eye");
  assert(csvId > 0);

  // Invalid paths must be rejected.
  assert(writer.enqueueBinaryFile("../escape.bin", {1, 2, 3}) == xrprobe::EnqueueStatus::InvalidInput);
  assert(writer.enqueueBinaryFile("sub/dir.bin", {1, 2, 3}) == xrprobe::EnqueueStatus::InvalidInput);
  assert(writer.enqueueBinaryFile("", {1, 2, 3}) == xrprobe::EnqueueStatus::InvalidInput);

  // Enqueue atomic stereo groups.
  for (int i = 0; i < 10; ++i) {
    std::vector<uint8_t> left(1024, static_cast<uint8_t>(i + 1));
    std::vector<uint8_t> right(1024, static_cast<uint8_t>(i + 101));
    std::vector<xrprobe::BinaryFilePayload> files;
    files.push_back({"depth_frame_" + std::to_string(i) + "_left_raw.f32", std::move(left)});
    files.push_back({"depth_frame_" + std::to_string(i) + "_right_raw.f32", std::move(right)});
    std::vector<xrprobe::CsvRowPayload> rows;
    rows.push_back({csvId, std::to_string(i) + ",left"});
    rows.push_back({csvId, std::to_string(i) + ",right"});
    assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
           xrprobe::EnqueueStatus::Enqueued);
  }

  writer.stop();
  const auto st = writer.stats();
  assert(!st.diskFloorTripped);
  assert(st.ioErrors == 0);
  assert(st.writtenFiles == 20);
  assert(st.writtenCsvRows == 20);
  assert(st.currentRamBytes == 0);

  // Verify no .tmp files remain and payload contents match exactly.
  for (const auto& entry : fs::directory_iterator(dir)) {
    assert(entry.path().extension() != ".tmp");
  }
  const std::string bin0 = readAll(dir / "depth_frame_0_left_raw.f32");
  assert(bin0.size() == 1024);
  for (unsigned char c : bin0) assert(c == 1);

  const std::string csvText = readAll(dir / "frames.csv");
  assert(csvText.find("frame,eye\n") == 0);
  assert(csvText.find("9,right\n") != std::string::npos);
}

static void testRamCapDropsWithoutBlocking(const fs::path& root) {
  const fs::path dir = root / "ram_cap";
  fs::create_directories(dir);

  xrprobe::AsyncDatasetWriter writer;
  xrprobe::AsyncDatasetWriterConfig cfg;
  cfg.outputDir = dir.string();
  cfg.maxQueueBytes = 4096;  // Tight 4 KiB cap to deterministically trigger drops
  cfg.minFreeDiskBytes = xrprobe::kDefaultMinFreeDiskBytes;
  cfg.freeDiskBytesFn = [](const std::string&, uint64_t& out) {
    out = 10ULL * 1024ULL * 1024ULL * 1024ULL;
    return true;
  };
  assert(writer.start(cfg));

  // Single payload larger than maxQueueBytes must drop immediately.
  std::vector<uint8_t> huge(8192, 0xAB);
  const auto statusHuge = writer.enqueueBinaryFile("too_big.bin", std::move(huge));
  assert(statusHuge == xrprobe::EnqueueStatus::DroppedRamCap);
  assert(!fs::exists(dir / "too_big.bin"));

  // Rapid burst of 2 KiB files must enforce peakRamBytes <= maxQueueBytes and never block.
  uint64_t enqueued = 0;
  uint64_t dropped = 0;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 64; ++i) {
    std::vector<uint8_t> buf(2000, static_cast<uint8_t>(i));
    auto res = writer.enqueueBinaryFile("burst_" + std::to_string(i) + ".bin", std::move(buf));
    if (res == xrprobe::EnqueueStatus::Enqueued) {
      ++enqueued;
    } else if (res == xrprobe::EnqueueStatus::DroppedRamCap) {
      ++dropped;
    } else {
      assert(false && "Unexpected enqueue status");
    }
  }
  const auto elapsedMs =
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
          .count();
  assert(elapsedMs < 2000);  // Enqueue loop must remain non-blocking.

  writer.stop();
  const auto st = writer.stats();
  assert(st.peakRamBytes <= cfg.maxQueueBytes);
  assert(st.writtenFiles == enqueued);
  assert(st.droppedRamCapJobs == dropped + 1);  // +1 for too_big.bin
  assert(st.currentRamBytes == 0);
}

static void testDiskFloorEnforcement(const fs::path& root) {
  // Case A: Already below 1.5 GiB at start()
  {
    const fs::path dir = root / "disk_low_init";
    fs::create_directories(dir);
    xrprobe::AsyncDatasetWriter writer;
    xrprobe::AsyncDatasetWriterConfig cfg;
    cfg.outputDir = dir.string();
    cfg.minFreeDiskBytes = xrprobe::kDefaultMinFreeDiskBytes;  // 1.5 GiB
    cfg.freeDiskBytesFn = [](const std::string&, uint64_t& out) {
      out = xrprobe::kDefaultMinFreeDiskBytes - 1;
      return true;
    };
    assert(writer.start(cfg));
    assert(writer.isDiskFloorTripped());
    const uint32_t csvId = writer.openCsvStream("meta.csv", "k,v");
    assert(csvId > 0);

    std::vector<xrprobe::BinaryFilePayload> files = {{"f0.bin", std::vector<uint8_t>(512, 7)}};
    std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "0,1"}};
    assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
           xrprobe::EnqueueStatus::DroppedDiskFloor);
    writer.stop();

    const auto st = writer.stats();
    assert(st.diskFloorTripped);
    assert(st.writtenFiles == 0);
    assert(st.writtenCsvRows == 0);
    assert(st.droppedDiskFloorJobs == 1);
    assert(!fs::exists(dir / "f0.bin"));
    // CSV header should still have been atomically promoted.
    assert(readAll(dir / "meta.csv") == "k,v\n");
  }

  // Case B: Free space drops below 1.5 GiB mid-capture
  {
    const fs::path dir = root / "disk_low_mid";
    fs::create_directories(dir);
    std::atomic<uint64_t> simulatedFree{xrprobe::kDefaultMinFreeDiskBytes + 4096};

    xrprobe::AsyncDatasetWriter writer;
    xrprobe::AsyncDatasetWriterConfig cfg;
    cfg.outputDir = dir.string();
    cfg.minFreeDiskBytes = xrprobe::kDefaultMinFreeDiskBytes;
    cfg.diskCheckIntervalMs = 0;
    cfg.diskCheckIntervalBytes = 1;
    cfg.freeDiskBytesFn = [&](const std::string&, uint64_t& out) {
      out = simulatedFree.load();
      return true;
    };
    assert(writer.start(cfg));
    assert(!writer.isDiskFloorTripped());
    const uint32_t csvId = writer.openCsvStream("meta.csv", "id");
    assert(csvId > 0);

    // First write fits within remaining 4096 byte margin above 1.5 GiB.
    {
      std::vector<xrprobe::BinaryFilePayload> files = {{"ok.bin", std::vector<uint8_t>(1024, 3)}};
      std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "ok"}};
      assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
             xrprobe::EnqueueStatus::Enqueued);
    }
    // Wait until first file is written cleanly.
    for (int tries = 0; tries < 200 && writer.stats().writtenFiles == 0; ++tries) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    assert(writer.stats().writtenFiles == 1);

    // Drop free space below 1.5 GiB floor.
    simulatedFree.store(xrprobe::kDefaultMinFreeDiskBytes - 1024);
    {
      std::vector<xrprobe::BinaryFilePayload> files = {{"blocked.bin", std::vector<uint8_t>(1024, 9)}};
      std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "blocked"}};
      auto res = writer.enqueueAtomicGroup(std::move(files), std::move(rows));
      assert(res == xrprobe::EnqueueStatus::Enqueued ||
             res == xrprobe::EnqueueStatus::DroppedDiskFloor);
    }
    writer.stop();

    const auto st = writer.stats();
    assert(st.diskFloorTripped);
    assert(st.writtenFiles == 1);
    assert(st.writtenCsvRows == 1);
    assert(st.droppedDiskFloorJobs >= 1);
    assert(fs::exists(dir / "ok.bin"));
    assert(!fs::exists(dir / "blocked.bin"));
    assert(readAll(dir / "meta.csv") == "id\nok\n");
  }
}

int main() {
  const fs::path root = fs::temp_directory_path() / "xrprobe_test_async_writer";
  std::error_code ec;
  fs::remove_all(root, ec);
  fs::create_directories(root);

  testStatvfsAndAtomicWrites(root);
  testRamCapDropsWithoutBlocking(root);
  testDiskFloorEnforcement(root);

  fs::remove_all(root, ec);
  std::cout << "AsyncDatasetWriter tests passed: statvfs, 128 MiB RAM cap, 1.5 GiB disk floor, atomic .tmp renames, CSV consistency\n";
  return 0;
}
