#include "AsyncDatasetWriter.h"

#include <sys/statvfs.h>

#include <algorithm>
#include <cstdio>
#include <utility>

namespace xrprobe {

bool queryFreeDiskBytesStatvfs(const std::string& dir, uint64_t& outFreeBytes) {
  outFreeBytes = 0;
  if (dir.empty()) return false;
  struct statvfs st {};
  if (::statvfs(dir.c_str(), &st) != 0) {
    return false;
  }
  const uint64_t blockSize =
      st.f_frsize != 0 ? static_cast<uint64_t>(st.f_frsize) : static_cast<uint64_t>(st.f_bsize);
  const uint64_t availBlocks = static_cast<uint64_t>(st.f_bavail);
  if (blockSize != 0 && availBlocks > UINT64_MAX / blockSize) {
    outFreeBytes = UINT64_MAX;
  } else {
    outFreeBytes = availBlocks * blockSize;
  }
  return true;
}

AsyncDatasetWriter::~AsyncDatasetWriter() {
  stop();
}

bool AsyncDatasetWriter::isSafeRelativePath(const std::string& rel) {
  if (rel.empty() || rel.front() == '/') return false;
  if (rel.find("..") != std::string::npos) return false;
  if (rel.find('/') != std::string::npos || rel.find('\\') != std::string::npos) return false;
  return true;
}

size_t AsyncDatasetWriter::computeRamBytes(const std::vector<BinaryFilePayload>& files,
                                           const std::vector<CsvRowPayload>& csvRows) {
  size_t total = 0;
  for (const auto& f : files) {
    total += f.data.size() + f.relativePath.size();
  }
  for (const auto& r : csvRows) {
    total += r.line.size() + (r.appendDiskWriteSteadyNs ? 24 : 1);
  }
  return std::max<size_t>(total, 1);
}

size_t AsyncDatasetWriter::computeDiskBytes(const std::vector<BinaryFilePayload>& files,
                                            const std::vector<CsvRowPayload>& csvRows) {
  size_t total = 0;
  for (const auto& f : files) {
    total += f.data.size();
  }
  for (const auto& r : csvRows) {
    total += r.line.size() + (r.appendDiskWriteSteadyNs ? 24 : 1);
  }
  return total;
}

bool AsyncDatasetWriter::start(AsyncDatasetWriterConfig config) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_.load(std::memory_order_relaxed) || config.outputDir.empty()) {
    return false;
  }
  config_ = std::move(config);
  if (!config_.freeDiskBytesFn) {
    config_.freeDiskBytesFn = queryFreeDiskBytesStatvfs;
  }
  while (config_.outputDir.size() > 1 && config_.outputDir.back() == '/') {
    config_.outputDir.pop_back();
  }

  queue_.clear();
  {
    std::lock_guard<std::mutex> csvLock(csvMutex_);
    csvStreams_.clear();
    nextStreamId_ = 1;
  }
  queuedRamBytes_ = 0;
  inFlightRamBytes_ = 0;
  queuedDiskBytes_ = 0;
  inFlightDiskBytes_ = 0;
  writtenSincePollBytes_ = 0;
  stats_ = AsyncDatasetWriterStats{};
  stats_.maxQueueBytes = config_.maxQueueBytes;
  stopRequested_ = false;
  accepting_ = true;
  diskFloorTripped_.store(false, std::memory_order_release);
  bytesWrittenSinceDiskCheck_ = 0;
  lastDiskCheck_ = std::chrono::steady_clock::now();

  uint64_t freeBytes = 0;
  if (config_.freeDiskBytesFn(config_.outputDir, freeBytes)) {
    stats_.initialFreeDiskBytes = freeBytes;
    stats_.lastFreeDiskBytes = freeBytes;
    cachedFreeDiskBytes_ = freeBytes;
    if (freeBytes < config_.minFreeDiskBytes) {
      stats_.diskFloorTripped = true;
      diskFloorTripped_.store(true, std::memory_order_release);
    }
  } else {
    // Fail-safe: if statvfs cannot inspect free space, trip the disk floor to
    // prevent unbounded storage consumption on an unknown filesystem state.
    stats_.statvfsError = true;
    stats_.diskFloorTripped = true;
    diskFloorTripped_.store(true, std::memory_order_release);
  }

  running_.store(true, std::memory_order_release);
  worker_ = std::thread(&AsyncDatasetWriter::workerLoop, this);
  return true;
}

uint32_t AsyncDatasetWriter::openCsvStream(const std::string& relativePath,
                                           const std::string& headerLine) {
  if (!isSafeRelativePath(relativePath)) return 0;

  std::string outputDirCopy;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!accepting_) return 0;
    outputDirCopy = config_.outputDir;
  }

  CsvStream stream;
  stream.finalPath = outputDirCopy + "/" + relativePath;
  stream.tmpPath = stream.finalPath + ".tmp";
  stream.lastFlush = std::chrono::steady_clock::now();

  stream.handle = std::fopen(stream.tmpPath.c_str(), "wb");
  if (!stream.handle) {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.ioErrors++;
    return 0;
  }

  uint64_t headerBytes = 0;
  if (!headerLine.empty()) {
    std::string header = headerLine;
    if (header.back() != '\n') header.push_back('\n');
    const size_t written = std::fwrite(header.data(), 1, header.size(), stream.handle);
    if (written != header.size() || std::fflush(stream.handle) != 0) {
      std::fclose(stream.handle);
      stream.handle = nullptr;
      std::remove(stream.tmpPath.c_str());
      std::lock_guard<std::mutex> lock(mutex_);
      stats_.ioErrors++;
      return 0;
    }
    headerBytes = written;
  }

  uint32_t assignedId = 0;
  {
    std::lock_guard<std::mutex> csvLock(csvMutex_);
    stream.id = nextStreamId_++;
    assignedId = stream.id;
    csvStreams_.push_back(std::move(stream));
  }
  if (headerBytes > 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.writtenBytes += headerBytes;
  }
  return assignedId;
}

EnqueueStatus AsyncDatasetWriter::enqueueBinaryFile(std::string relativePath,
                                                    std::vector<uint8_t> data) {
  std::vector<BinaryFilePayload> files;
  files.push_back(BinaryFilePayload{std::move(relativePath), std::move(data)});
  return enqueueAtomicGroup(std::move(files), {});
}

EnqueueStatus AsyncDatasetWriter::enqueueCsvRow(uint32_t streamId, std::string line,
                                                bool appendDiskWriteSteadyNs) {
  if (streamId == 0) return EnqueueStatus::InvalidInput;
  std::vector<CsvRowPayload> rows;
  rows.push_back(CsvRowPayload{streamId, std::move(line), appendDiskWriteSteadyNs});
  return enqueueAtomicGroup({}, std::move(rows));
}

EnqueueStatus AsyncDatasetWriter::enqueueAtomicGroup(std::vector<BinaryFilePayload> files,
                                                     std::vector<CsvRowPayload> csvRows) {
  if (files.empty() && csvRows.empty()) {
    return EnqueueStatus::InvalidInput;
  }
  for (const auto& f : files) {
    if (!isSafeRelativePath(f.relativePath)) {
      return EnqueueStatus::InvalidInput;
    }
  }
  for (const auto& r : csvRows) {
    if (r.streamId == 0) {
      return EnqueueStatus::InvalidInput;
    }
  }

  const size_t ramBytes = computeRamBytes(files, csvRows);
  const size_t diskBytes = computeDiskBytes(files, csvRows);
  const bool hasBinaryFiles = !files.empty();

  std::lock_guard<std::mutex> lock(mutex_);
  if (!accepting_) {
    return EnqueueStatus::DroppedClosed;
  }

  // Enforce the free-disk floor while explicitly accounting for ALL queued,
  // in-flight, and recently written (since last statvfs poll) bytes.
  if (hasBinaryFiles) {
    const uint64_t reservedUnwritten =
        static_cast<uint64_t>(queuedDiskBytes_) + static_cast<uint64_t>(inFlightDiskBytes_) +
        writtenSincePollBytes_ + static_cast<uint64_t>(diskBytes);
    const bool alreadyTripped = diskFloorTripped_.load(std::memory_order_acquire);
    const bool projectedBreach =
        stats_.lastFreeDiskBytes < config_.minFreeDiskBytes ||
        (stats_.lastFreeDiskBytes - config_.minFreeDiskBytes) < reservedUnwritten;
    if (alreadyTripped || projectedBreach) {
      stats_.diskFloorTripped = true;
      diskFloorTripped_.store(true, std::memory_order_release);
      stats_.droppedDiskFloorJobs++;
      stats_.droppedDiskFloorFiles += files.size();
      stats_.droppedDiskFloorBytes += ramBytes;
      return EnqueueStatus::DroppedDiskFloor;
    }
  }

  // Explicit queue-overflow policy: drop-newest atomic group without blocking.
  const size_t activeRam = queuedRamBytes_ + inFlightRamBytes_;
  if (activeRam + ramBytes > config_.maxQueueBytes) {
    stats_.droppedRamCapJobs++;
    stats_.droppedRamCapFiles += files.size();
    stats_.droppedRamCapBytes += ramBytes;
    return EnqueueStatus::DroppedRamCap;
  }

  Job job;
  job.files = std::move(files);
  job.csvRows = std::move(csvRows);
  job.accountedRamBytes = ramBytes;
  job.accountedDiskBytes = diskBytes;

  queuedRamBytes_ += ramBytes;
  queuedDiskBytes_ += diskBytes;
  stats_.currentRamBytes = queuedRamBytes_ + inFlightRamBytes_;
  stats_.pendingDiskBytes = queuedDiskBytes_ + inFlightDiskBytes_;
  stats_.peakRamBytes = std::max(stats_.peakRamBytes, stats_.currentRamBytes);
  if (hasBinaryFiles) stats_.enqueuedGroups++;
  stats_.enqueuedFiles += job.files.size();
  stats_.enqueuedCsvRows += job.csvRows.size();
  stats_.enqueuedBytes += ramBytes;

  queue_.push_back(std::move(job));
  cv_.notify_one();
  return EnqueueStatus::Enqueued;
}

void AsyncDatasetWriter::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!running_.load(std::memory_order_acquire) && !worker_.joinable()) {
      return;
    }
    accepting_ = false;
    stopRequested_ = true;
  }
  cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
  running_.store(false, std::memory_order_release);
}

AsyncDatasetWriterStats AsyncDatasetWriter::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  AsyncDatasetWriterStats copy = stats_;
  copy.currentRamBytes = queuedRamBytes_ + inFlightRamBytes_;
  copy.pendingDiskBytes = queuedDiskBytes_ + inFlightDiskBytes_;
  copy.diskFloorTripped = diskFloorTripped_.load(std::memory_order_acquire);
  return copy;
}

bool AsyncDatasetWriter::checkDiskFloorWorker(size_t upcomingWriteBytes, bool forceCheck) {
  if (diskFloorTripped_.load(std::memory_order_acquire)) {
    return false;
  }

  const auto now = std::chrono::steady_clock::now();
  const auto elapsedMs =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - lastDiskCheck_).count();

  constexpr uint64_t kCloseMarginBytes = 32ULL * 1024ULL * 1024ULL;
  const bool nearMargin =
      cachedFreeDiskBytes_ <= config_.minFreeDiskBytes + kCloseMarginBytes + upcomingWriteBytes;

  if (forceCheck || nearMargin || elapsedMs >= static_cast<int64_t>(config_.diskCheckIntervalMs) ||
      bytesWrittenSinceDiskCheck_ >= config_.diskCheckIntervalBytes) {
    uint64_t freeBytes = 0;
    const bool ok = config_.freeDiskBytesFn(config_.outputDir, freeBytes);
    lastDiskCheck_ = now;
    bytesWrittenSinceDiskCheck_ = 0;

    std::lock_guard<std::mutex> lock(mutex_);
    if (!ok) {
      stats_.statvfsError = true;
      stats_.diskFloorTripped = true;
      diskFloorTripped_.store(true, std::memory_order_release);
      return false;
    }
    cachedFreeDiskBytes_ = freeBytes;
    stats_.lastFreeDiskBytes = freeBytes;
    writtenSincePollBytes_ = 0;
    if (freeBytes < config_.minFreeDiskBytes ||
        freeBytes - config_.minFreeDiskBytes < upcomingWriteBytes) {
      stats_.diskFloorTripped = true;
      diskFloorTripped_.store(true, std::memory_order_release);
      return false;
    }
  } else {
    // Even between statvfs polls, check cached free bytes minus written bytes.
    const uint64_t projectedFree =
        cachedFreeDiskBytes_ > bytesWrittenSinceDiskCheck_
            ? (cachedFreeDiskBytes_ - bytesWrittenSinceDiskCheck_)
            : 0;
    if (projectedFree < config_.minFreeDiskBytes ||
        projectedFree - config_.minFreeDiskBytes < upcomingWriteBytes) {
      return checkDiskFloorWorker(upcomingWriteBytes, true);
    }
  }
  return true;
}

bool AsyncDatasetWriter::writeAtomicBinaryFile(const BinaryFilePayload& item,
                                               uint64_t& outBytesWritten) {
  outBytesWritten = 0;
  const std::string finalPath = config_.outputDir + "/" + item.relativePath;
  const std::string tmpPath = finalPath + ".tmp";

  FILE* fp = std::fopen(tmpPath.c_str(), "wb");
  if (!fp) {
    return false;
  }

  bool ok = true;
  if (!item.data.empty()) {
    const size_t n = std::fwrite(item.data.data(), 1, item.data.size(), fp);
    if (n != item.data.size()) {
      ok = false;
    }
  }
  if (ok && std::fflush(fp) != 0) {
    ok = false;
  }
  if (std::fclose(fp) != 0) {
    ok = false;
  }

  if (!ok) {
    std::remove(tmpPath.c_str());
    return false;
  }
  if (std::rename(tmpPath.c_str(), finalPath.c_str()) != 0) {
    std::remove(tmpPath.c_str());
    return false;
  }
  outBytesWritten = item.data.size();
  return true;
}

bool AsyncDatasetWriter::appendCsvRowWorker(const CsvRowPayload& row, int64_t diskWriteSteadyNs) {
  uint64_t flushedBytes = 0;
  uint64_t flushedErrors = 0;
  bool ok = false;
  {
    std::lock_guard<std::mutex> csvLock(csvMutex_);
    for (auto& stream : csvStreams_) {
      if (stream.id == row.streamId) {
        if (!stream.handle || stream.openFailed) {
          ok = false;
          break;
        }
        stream.pendingBuffer.append(row.line);
        if (!stream.pendingBuffer.empty() && stream.pendingBuffer.back() == '\n') {
          stream.pendingBuffer.pop_back();
        }
        if (row.appendDiskWriteSteadyNs) {
          stream.pendingBuffer.push_back(',');
          stream.pendingBuffer.append(std::to_string(diskWriteSteadyNs));
        }
        stream.pendingBuffer.push_back('\n');

        const auto now = std::chrono::steady_clock::now();
        const auto elapsedMs =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - stream.lastFlush).count();
        if (stream.pendingBuffer.size() >= config_.csvFlushBytes ||
            elapsedMs >= static_cast<int64_t>(config_.csvFlushIntervalMs)) {
          flushCsvStreamLocked(stream, false, flushedBytes, flushedErrors);
        }
        ok = !stream.openFailed;
        break;
      }
    }
  }
  if (flushedBytes > 0 || flushedErrors > 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.writtenBytes += flushedBytes;
    stats_.ioErrors += flushedErrors;
  }
  return ok;
}

void AsyncDatasetWriter::flushCsvStreamLocked(CsvStream& stream, bool forceFlush,
                                              uint64_t& outBytes, uint64_t& outErrors) {
  if (!stream.handle || stream.openFailed) return;
  if (!stream.pendingBuffer.empty()) {
    const size_t n =
        std::fwrite(stream.pendingBuffer.data(), 1, stream.pendingBuffer.size(), stream.handle);
    if (n != stream.pendingBuffer.size()) {
      stream.openFailed = true;
      outErrors++;
      return;
    }
    outBytes += n;
    bytesWrittenSinceDiskCheck_ += n;
    stream.pendingBuffer.clear();
  }
  const auto now = std::chrono::steady_clock::now();
  if (forceFlush || std::chrono::duration_cast<std::chrono::milliseconds>(now - stream.lastFlush)
                            .count() >= static_cast<int64_t>(config_.csvFlushIntervalMs)) {
    if (std::fflush(stream.handle) != 0) {
      stream.openFailed = true;
      outErrors++;
      return;
    }
    stream.lastFlush = now;
  }
}

void AsyncDatasetWriter::flushAllCsvStreams(bool forceFlush) {
  uint64_t flushedBytes = 0;
  uint64_t flushedErrors = 0;
  {
    std::lock_guard<std::mutex> csvLock(csvMutex_);
    for (auto& stream : csvStreams_) {
      flushCsvStreamLocked(stream, forceFlush, flushedBytes, flushedErrors);
    }
  }
  if (flushedBytes > 0 || flushedErrors > 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.writtenBytes += flushedBytes;
    stats_.ioErrors += flushedErrors;
  }
}

void AsyncDatasetWriter::closeAndRenameCsvStreams() {
  uint64_t flushedBytes = 0;
  uint64_t flushedErrors = 0;
  {
    std::lock_guard<std::mutex> csvLock(csvMutex_);
    for (auto& stream : csvStreams_) {
      if (!stream.handle) continue;
      flushCsvStreamLocked(stream, true, flushedBytes, flushedErrors);
      const bool closeOk = (std::fclose(stream.handle) == 0);
      stream.handle = nullptr;
      if (!closeOk || stream.openFailed) {
        flushedErrors++;
        continue;
      }
      if (std::rename(stream.tmpPath.c_str(), stream.finalPath.c_str()) != 0) {
        flushedErrors++;
      }
    }
  }
  if (flushedBytes > 0 || flushedErrors > 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.writtenBytes += flushedBytes;
    stats_.ioErrors += flushedErrors;
  }
}

void AsyncDatasetWriter::workerLoop() {
  while (true) {
    Job job;
    bool hasJob = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, std::chrono::milliseconds(config_.csvFlushIntervalMs),
                   [&] { return !queue_.empty() || stopRequested_; });

      if (!queue_.empty()) {
        job = std::move(queue_.front());
        queue_.pop_front();
        queuedRamBytes_ -= job.accountedRamBytes;
        inFlightRamBytes_ += job.accountedRamBytes;
        queuedDiskBytes_ -= job.accountedDiskBytes;
        inFlightDiskBytes_ += job.accountedDiskBytes;
        stats_.currentRamBytes = queuedRamBytes_ + inFlightRamBytes_;
        stats_.pendingDiskBytes = queuedDiskBytes_ + inFlightDiskBytes_;
        hasJob = true;
      } else if (stopRequested_) {
        break;
      }
    }

    if (!hasJob) {
      flushAllCsvStreams(false);
      continue;
    }

    bool allFilesSucceeded = true;
    bool droppedForDiskFloor = false;
    uint64_t groupBytesWritten = 0;
    const bool hasBinaryFiles = !job.files.empty();

    if (hasBinaryFiles) {
      if (!checkDiskFloorWorker(job.accountedDiskBytes, false)) {
        droppedForDiskFloor = true;
        allFilesSucceeded = false;
      } else {
        std::vector<std::string> committedPaths;
        committedPaths.reserve(job.files.size());
        for (const auto& f : job.files) {
          uint64_t written = 0;
          if (!writeAtomicBinaryFile(f, written)) {
            allFilesSucceeded = false;
            break;
          }
          groupBytesWritten += written;
          bytesWrittenSinceDiskCheck_ += written;
          committedPaths.push_back(config_.outputDir + "/" + f.relativePath);
        }
        if (!allFilesSucceeded) {
          for (const auto& path : committedPaths) {
            std::remove(path.c_str());
          }
        }
      }
    }

    // Stamp disk_write_steady_ns strictly AFTER all binary files in the group
    // have been written and atomically renamed, and publish metadata only on success.
    uint64_t rowsWritten = 0;
    if (allFilesSucceeded && !job.csvRows.empty()) {
      const int64_t diskWriteSteadyNs =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count();
      for (const auto& row : job.csvRows) {
        if (appendCsvRowWorker(row, diskWriteSteadyNs)) {
          rowsWritten++;
        }
      }
    }

    const size_t fileCount = job.files.size();
    const size_t accountedRam = job.accountedRamBytes;
    const size_t accountedDisk = job.accountedDiskBytes;
    job.files.clear();
    job.files.shrink_to_fit();
    job.csvRows.clear();
    job.csvRows.shrink_to_fit();

    {
      std::lock_guard<std::mutex> lock(mutex_);
      inFlightRamBytes_ -= accountedRam;
      inFlightDiskBytes_ -= accountedDisk;
      stats_.currentRamBytes = queuedRamBytes_ + inFlightRamBytes_;
      stats_.pendingDiskBytes = queuedDiskBytes_ + inFlightDiskBytes_;
      if (droppedForDiskFloor) {
        stats_.droppedDiskFloorJobs++;
        stats_.droppedDiskFloorFiles += fileCount;
        stats_.droppedDiskFloorBytes += accountedRam;
      } else if (!allFilesSucceeded) {
        stats_.ioErrors++;
      } else {
        if (hasBinaryFiles) stats_.writtenGroups++;
        stats_.writtenFiles += fileCount;
        stats_.writtenBytes += groupBytesWritten;
        writtenSincePollBytes_ += groupBytesWritten;
        stats_.writtenCsvRows += rowsWritten;
      }
    }
  }

  closeAndRenameCsvStreams();
}

}  // namespace xrprobe
