#pragma once
// V5.1 P0: Asynchronous, bounded dataset writer for non-blocking high-rate
// binary depth buffer and CSV stream recording.
//
// Guarantees & design constraints:
// - Strict RAM queue + in-flight byte cap (default 128 MiB). Producers never
//   block on disk I/O; items exceeding the RAM budget are dropped immediately
//   and counted.
// - Free-disk floor enforced via POSIX statvfs() (default 1.5 GiB). Once free
//   space falls below the floor, further binary writes are halted immediately
//   and remaining queued binary batches are dropped while preserving already
//   committed files and flushing CSV metadata cleanly.
// - Atomic commits: binary files and CSV streams are written to "<name>.tmp"
//   and promoted to "<name>" via std::rename() upon completion.
// - Tradeoff / assumption: per-file fsync() is disabled by default so 10 FPS
//   stereo capture (~40 files/s, ~10 MiB/s) does not stall on mobile flash
//   storage. Atomic rename prevents half-written final filenames on normal I/O
//   failures, though power-loss durability before OS writeback is not guaranteed.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace xrprobe {

constexpr size_t kDefaultMaxQueueBytes = 128ULL * 1024ULL * 1024ULL;          // 128 MiB
constexpr uint64_t kDefaultMinFreeDiskBytes = 1536ULL * 1024ULL * 1024ULL;    // 1.5 GiB

enum class EnqueueStatus {
  Enqueued = 0,
  DroppedRamCap = 1,
  DroppedDiskFloor = 2,
  DroppedClosed = 3,
  InvalidInput = 4,
};

struct BinaryFilePayload {
  std::string relativePath;
  std::vector<uint8_t> data;
};

struct CsvRowPayload {
  uint32_t streamId = 0;
  std::string line;  // Trailing '\n' is appended automatically if absent.
};

struct AsyncDatasetWriterConfig {
  std::string outputDir;
  size_t maxQueueBytes = kDefaultMaxQueueBytes;
  uint64_t minFreeDiskBytes = kDefaultMinFreeDiskBytes;
  uint32_t csvFlushIntervalMs = 1000;
  size_t csvFlushBytes = 64ULL * 1024ULL;
  uint32_t diskCheckIntervalMs = 250;
  size_t diskCheckIntervalBytes = 4ULL * 1024ULL * 1024ULL;
  // Optional override for deterministic unit testing. Defaults to POSIX statvfs().
  // Returns true on success and writes available unprivileged bytes into outFreeBytes.
  std::function<bool(const std::string& dir, uint64_t& outFreeBytes)> freeDiskBytesFn;
};

struct AsyncDatasetWriterStats {
  uint64_t enqueuedFiles = 0;
  uint64_t writtenFiles = 0;
  uint64_t enqueuedCsvRows = 0;
  uint64_t writtenCsvRows = 0;
  uint64_t enqueuedBytes = 0;
  uint64_t writtenBytes = 0;
  uint64_t droppedRamCapJobs = 0;
  uint64_t droppedRamCapFiles = 0;
  uint64_t droppedRamCapBytes = 0;
  uint64_t droppedDiskFloorJobs = 0;
  uint64_t droppedDiskFloorFiles = 0;
  uint64_t droppedDiskFloorBytes = 0;
  uint64_t ioErrors = 0;
  size_t peakRamBytes = 0;
  size_t currentRamBytes = 0;
  bool diskFloorTripped = false;
  bool statvfsError = false;
  uint64_t initialFreeDiskBytes = 0;
  uint64_t lastFreeDiskBytes = 0;
};

// Queries available unprivileged free disk space for `dir` via POSIX statvfs().
bool queryFreeDiskBytesStatvfs(const std::string& dir, uint64_t& outFreeBytes);

class AsyncDatasetWriter {
 public:
  AsyncDatasetWriter() = default;
  ~AsyncDatasetWriter();

  AsyncDatasetWriter(const AsyncDatasetWriter&) = delete;
  AsyncDatasetWriter& operator=(const AsyncDatasetWriter&) = delete;

  // Starts the background writer thread and performs an initial statvfs check.
  // Returns false if outputDir is empty or already running.
  // Note: If free disk space is already below minFreeDiskBytes, start() still
  // initializes the writer in disk-floor-tripped mode so callers can inspect
  // stats and safely drop binary writes without throwing.
  bool start(AsyncDatasetWriterConfig config);

  // Registers a CSV stream that writes to "<outputDir>/<relativePath>.tmp"
  // and atomically renames to "<outputDir>/<relativePath>" on stop().
  // Must be called after start() (thread-safe). Returns streamId (> 0) or 0 on error.
  uint32_t openCsvStream(const std::string& relativePath, const std::string& headerLine);

  // Non-blocking single binary file enqueue.
  EnqueueStatus enqueueBinaryFile(std::string relativePath, std::vector<uint8_t> data);

  // Non-blocking CSV row enqueue.
  EnqueueStatus enqueueCsvRow(uint32_t streamId, std::string line);

  // Non-blocking all-or-nothing enqueue of a related group of binary files and
  // CSV rows (e.g. a complete stereo depth pair + its per-eye metadata rows).
  // Either the entire group fits within maxQueueBytes and is enqueued, or none
  // of it is enqueued. On the worker thread, paired CSV rows are emitted only
  // if all binary files in the group are written cleanly.
  EnqueueStatus enqueueAtomicGroup(std::vector<BinaryFilePayload> files,
                                   std::vector<CsvRowPayload> csvRows);

  // Stops accepting new work, drains queued items (dropping binary jobs if the
  // disk floor has tripped), flushes and atomically renames all CSV streams,
  // and joins the worker thread. Safe to call multiple times.
  void stop();

  bool isRunning() const { return running_.load(std::memory_order_acquire); }
  bool isDiskFloorTripped() const { return diskFloorTripped_.load(std::memory_order_acquire); }
  AsyncDatasetWriterStats stats() const;

 private:
  struct Job {
    std::vector<BinaryFilePayload> files;
    std::vector<CsvRowPayload> csvRows;
    size_t accountedBytes = 0;
  };

  struct CsvStream {
    uint32_t id = 0;
    std::string finalPath;
    std::string tmpPath;
    std::string pendingBuffer;
    FILE* handle = nullptr;
    bool openFailed = false;
    std::chrono::steady_clock::time_point lastFlush{};
  };

  static bool isSafeRelativePath(const std::string& rel);
  static size_t computeJobBytes(const std::vector<BinaryFilePayload>& files,
                                const std::vector<CsvRowPayload>& csvRows);

  bool checkDiskFloorWorker(size_t upcomingWriteBytes, bool forceCheck);
  bool writeAtomicBinaryFile(const BinaryFilePayload& item, uint64_t& outBytesWritten);
  bool appendCsvRowWorker(const CsvRowPayload& row);
  void flushCsvStreamLocked(CsvStream& stream, bool forceFlush, uint64_t& outBytes,
                            uint64_t& outErrors);
  void flushAllCsvStreams(bool forceFlush);
  void closeAndRenameCsvStreams();
  void workerLoop();

  AsyncDatasetWriterConfig config_{};
  mutable std::mutex mutex_;     // Never held during any disk I/O.
  mutable std::mutex csvMutex_;  // Protects csvStreams_ only; producers never lock this.
  std::condition_variable cv_;
  std::deque<Job> queue_;
  std::vector<CsvStream> csvStreams_;
  uint32_t nextStreamId_ = 1;

  bool accepting_ = false;
  bool stopRequested_ = false;
  std::atomic<bool> running_{false};
  std::atomic<bool> diskFloorTripped_{false};

  size_t queuedBytes_ = 0;
  size_t inFlightBytes_ = 0;
  AsyncDatasetWriterStats stats_{};

  // Worker-only disk check throttling state
  std::chrono::steady_clock::time_point lastDiskCheck_{};
  uint64_t bytesWrittenSinceDiskCheck_ = 0;
  uint64_t cachedFreeDiskBytes_ = 0;

  std::thread worker_;
};

}  // namespace xrprobe
