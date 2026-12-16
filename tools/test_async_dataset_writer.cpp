// Host unit tests for V5.1 P0 AsyncDatasetWriter:
// - Real POSIX statvfs() free-disk query
// - Atomic .tmp rename for binary files and CSV streams (no leftover .tmp files)
// - Post-write metadata publishing with disk_write_steady_ns >= enqueue time
// - Strict RAM queue cap (non-blocking drop-newest with accurate accounting)
// - 1.5 GiB free-disk floor enforcement (initial, mid-stream, and queued-unwritten reservation)
// - Atomic binary+CSV group drop consistency on low disk
// - Interrupted recording orderly drain and post-stop rejection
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
#include <sstream>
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
  assert(xrprobe::kDefaultMaxQueueBytes == 128ULL * 1024ULL * 1024ULL);
  assert(xrprobe::kDefaultMinFreeDiskBytes == 1536ULL * 1024ULL * 1024ULL);
  cfg.minFreeDiskBytes = 1024ULL;
  cfg.csvFlushIntervalMs = 20;

  assert(writer.start(cfg));
  const uint32_t csvId = writer.openCsvStream("frames.csv", "frame,eye,disk_write_steady_ns");
  assert(csvId > 0);

  // Invalid paths must be rejected.
  assert(writer.enqueueBinaryFile("../escape.bin", {1, 2, 3}) == xrprobe::EnqueueStatus::InvalidInput);
  assert(writer.enqueueBinaryFile("sub/dir.bin", {1, 2, 3}) == xrprobe::EnqueueStatus::InvalidInput);
  assert(writer.enqueueBinaryFile("", {1, 2, 3}) == xrprobe::EnqueueStatus::InvalidInput);

  const int64_t beforeEnqueueNs =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count();

  for (int i = 0; i < 10; ++i) {
    std::vector<uint8_t> left(1024, static_cast<uint8_t>(i + 1));
    std::vector<uint8_t> right(1024, static_cast<uint8_t>(i + 101));
    std::vector<xrprobe::BinaryFilePayload> files;
    files.push_back({"depth_frame_" + std::to_string(i) + "_left_raw.f32", std::move(left)});
    files.push_back({"depth_frame_" + std::to_string(i) + "_right_raw.f32", std::move(right)});
    std::vector<xrprobe::CsvRowPayload> rows;
    rows.push_back({csvId, std::to_string(i) + ",left", true});
    rows.push_back({csvId, std::to_string(i) + ",right", true});
    assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
           xrprobe::EnqueueStatus::Enqueued);
  }

  writer.stop();
  const auto st = writer.stats();
  assert(!st.diskFloorTripped);
  assert(st.ioErrors == 0);
  assert(st.writtenGroups == 10);
  assert(st.writtenFiles == 20);
  assert(st.writtenCsvRows == 20);
  assert(st.currentRamBytes == 0);
  assert(st.pendingDiskBytes == 0);

  for (const auto& entry : fs::directory_iterator(dir)) {
    assert(entry.path().extension() != ".tmp");
  }
  const std::string bin0 = readAll(dir / "depth_frame_0_left_raw.f32");
  assert(bin0.size() == 1024);
  for (unsigned char c : bin0) assert(c == 1);

  // Verify every published CSV row includes a valid disk_write_steady_ns >= beforeEnqueueNs.
  std::istringstream csvStream(readAll(dir / "frames.csv"));
  std::string line;
  assert(std::getline(csvStream, line) && line == "frame,eye,disk_write_steady_ns");
  int dataRows = 0;
  while (std::getline(csvStream, line)) {
    if (line.empty()) continue;
    const size_t lastComma = line.rfind(',');
    assert(lastComma != std::string::npos);
    const int64_t writeNs = std::stoll(line.substr(lastComma + 1));
    assert(writeNs >= beforeEnqueueNs);
    ++dataRows;
  }
  assert(dataRows == 20);
}

static void testRamCapDropsWithoutBlocking(const fs::path& root) {
  const fs::path dir = root / "ram_cap";
  fs::create_directories(dir);

  xrprobe::AsyncDatasetWriter writer;
  xrprobe::AsyncDatasetWriterConfig cfg;
  cfg.outputDir = dir.string();
  cfg.maxQueueBytes = 4096;
  cfg.minFreeDiskBytes = xrprobe::kDefaultMinFreeDiskBytes;
  cfg.freeDiskBytesFn = [](const std::string&, uint64_t& out) {
    out = 10ULL * 1024ULL * 1024ULL * 1024ULL;
    return true;
  };
  assert(writer.start(cfg));

  std::vector<uint8_t> huge(8192, 0xAB);
  assert(writer.enqueueBinaryFile("too_big.bin", std::move(huge)) ==
         xrprobe::EnqueueStatus::DroppedRamCap);
  assert(!fs::exists(dir / "too_big.bin"));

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
  assert(elapsedMs < 2000);

  writer.stop();
  const auto st = writer.stats();
  assert(st.peakRamBytes <= cfg.maxQueueBytes);
  assert(st.peakQueueUtilizationPct() <= 100.0 + 1e-6);
  assert(st.writtenFiles == enqueued);
  assert(st.droppedRamCapJobs == dropped + 1);
  assert(st.currentRamBytes == 0);
}

static void testDiskFloorAndPendingReservation(const fs::path& root) {
  // Case A: Already below 1.5 GiB at start()
  {
    const fs::path dir = root / "disk_low_init";
    fs::create_directories(dir);
    xrprobe::AsyncDatasetWriter writer;
    xrprobe::AsyncDatasetWriterConfig cfg;
    cfg.outputDir = dir.string();
    cfg.minFreeDiskBytes = xrprobe::kDefaultMinFreeDiskBytes;
    cfg.freeDiskBytesFn = [](const std::string&, uint64_t& out) {
      out = xrprobe::kDefaultMinFreeDiskBytes - 1;
      return true;
    };
    assert(writer.start(cfg));
    assert(writer.isDiskFloorTripped());
    const uint32_t csvId = writer.openCsvStream("meta.csv", "k,v");
    assert(csvId > 0);

    std::vector<xrprobe::BinaryFilePayload> files = {{"f0.bin", std::vector<uint8_t>(512, 7)}};
    std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "0,1", false}};
    assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
           xrprobe::EnqueueStatus::DroppedDiskFloor);
    writer.stop();

    const auto st = writer.stats();
    assert(st.diskFloorTripped);
    assert(st.writtenFiles == 0);
    assert(st.writtenCsvRows == 0);
    assert(st.droppedDiskFloorJobs == 1);
    assert(!fs::exists(dir / "f0.bin"));
    assert(readAll(dir / "meta.csv") == "k,v\n");
  }

  // Case B: Queued/unwritten bytes must be reserved against the 1.5 GiB floor.
  // Only 10 KiB headroom above 1.5 GiB: first 8 KiB job fits, second 4 KiB job
  // exceeds projected free space (10 KiB - 8 KiB < 4 KiB) and MUST be dropped!
  {
    const fs::path dir = root / "disk_pending_reservation";
    fs::create_directories(dir);
    const uint64_t initialFree = xrprobe::kDefaultMinFreeDiskBytes + 10240ULL;

    xrprobe::AsyncDatasetWriter writer;
    xrprobe::AsyncDatasetWriterConfig cfg;
    cfg.outputDir = dir.string();
    cfg.minFreeDiskBytes = xrprobe::kDefaultMinFreeDiskBytes;
    // Simulate constant statvfs reading (as happens between OS block updates)
    // to prove queued + writtenSincePoll accounting prevents over-committing!
    cfg.diskCheckIntervalMs = 60000;
    cfg.diskCheckIntervalBytes = 100ULL * 1024ULL * 1024ULL;
    cfg.freeDiskBytesFn = [&](const std::string&, uint64_t& out) {
      out = initialFree;
      return true;
    };
    assert(writer.start(cfg));
    const uint32_t csvId = writer.openCsvStream("meta.csv", "id");
    assert(csvId > 0);

    {
      std::vector<xrprobe::BinaryFilePayload> files = {{"fit.bin", std::vector<uint8_t>(8192, 1)}};
      std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "fit", false}};
      assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
             xrprobe::EnqueueStatus::Enqueued);
    }
    {
      std::vector<xrprobe::BinaryFilePayload> files = {
          {"overcommit.bin", std::vector<uint8_t>(4096, 2)}};
      std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "overcommit", false}};
      assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
             xrprobe::EnqueueStatus::DroppedDiskFloor);
    }
    writer.stop();

    const auto st = writer.stats();
    assert(st.diskFloorTripped);
    assert(st.writtenFiles <= 1);
    assert(!fs::exists(dir / "overcommit.bin"));
    assert(st.droppedDiskFloorJobs >= 1);
  }

  // Case C: Free space drops below 1.5 GiB mid-capture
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
    const uint32_t csvId = writer.openCsvStream("meta.csv", "id");
    assert(csvId > 0);

    {
      std::vector<xrprobe::BinaryFilePayload> files = {{"ok.bin", std::vector<uint8_t>(1024, 3)}};
      std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "ok", false}};
      assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
             xrprobe::EnqueueStatus::Enqueued);
    }
    for (int tries = 0; tries < 200 && writer.stats().writtenFiles == 0; ++tries) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    assert(writer.stats().writtenFiles == 1);

    simulatedFree.store(xrprobe::kDefaultMinFreeDiskBytes - 1024);
    {
      std::vector<xrprobe::BinaryFilePayload> files = {{"blocked.bin", std::vector<uint8_t>(1024, 9)}};
      std::vector<xrprobe::CsvRowPayload> rows = {{csvId, "blocked", false}};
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

static void testInterruptedOrderlyDrain(const fs::path& root) {
  const fs::path dir = root / "interrupted_drain";
  fs::create_directories(dir);

  xrprobe::AsyncDatasetWriter writer;
  xrprobe::AsyncDatasetWriterConfig cfg;
  cfg.outputDir = dir.string();
  cfg.minFreeDiskBytes = 1024ULL;
  assert(writer.start(cfg));
  const uint32_t csvId = writer.openCsvStream("events.csv", "seq,disk_write_steady_ns");
  assert(csvId > 0);

  for (int i = 0; i < 15; ++i) {
    std::vector<xrprobe::BinaryFilePayload> files = {
        {"f_" + std::to_string(i) + ".bin", std::vector<uint8_t>(2048, static_cast<uint8_t>(i))}};
    std::vector<xrprobe::CsvRowPayload> rows = {{csvId, std::to_string(i), true}};
    assert(writer.enqueueAtomicGroup(std::move(files), std::move(rows)) ==
           xrprobe::EnqueueStatus::Enqueued);
  }
  // Simulate immediate user interruption / cancel while queue still has items.
  writer.stop();

  // Enqueues after stop must be rejected cleanly without crashing.
  assert(writer.enqueueBinaryFile("after_stop.bin", {1, 2, 3}) ==
         xrprobe::EnqueueStatus::DroppedClosed);

  const auto st = writer.stats();
  assert(st.writtenGroups == 15);
  assert(st.writtenFiles == 15);
  assert(st.writtenCsvRows == 15);
  assert(st.ioErrors == 0);
  for (const auto& entry : fs::directory_iterator(dir)) {
    assert(entry.path().extension() != ".tmp");
  }
}

int main() {
  const fs::path root = fs::temp_directory_path() / "xrprobe_test_async_writer";
  std::error_code ec;
  fs::remove_all(root, ec);
  fs::create_directories(root);

  testStatvfsAndAtomicWrites(root);
  testRamCapDropsWithoutBlocking(root);
  testDiskFloorAndPendingReservation(root);
  testInterruptedOrderlyDrain(root);

  fs::remove_all(root, ec);
  std::cout << "AsyncDatasetWriter tests passed: statvfs, pending-byte disk reservation, 128 MiB RAM cap, 1.5 GiB disk floor, post-write timestamps, interrupted drain\n";
  return 0;
}
