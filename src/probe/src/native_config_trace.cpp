#include "race_ai/probe/native_config_trace.hpp"

#include "race_ai/probe/platform.hpp"

#include <algorithm>
#include <cstring>
#include <new>

namespace race_ai::probe {
namespace {

thread_local std::uint32_t tls_source_script = 0;
thread_local std::uint32_t tls_source_thread = 0;

void HashBytes(std::uint64_t* hash, const void* bytes, std::size_t size) noexcept {
  const auto* input = static_cast<const std::uint8_t*>(bytes);
  for (std::size_t i = 0; i < size; ++i) {
    *hash ^= input[i];
    *hash *= 1099511628211ull;
  }
}

}  // namespace

bool ConfigTrace::Configure(std::uint64_t game_base, bool keep) noexcept {
  if (records_ || !keep) {
    base_ = game_base;
    return true;
  }
  records_.reset(new (std::nothrow) Record[kCapacity]());
  if (!records_) {
    return false;
  }
  base_ = game_base;
  return true;
}

void ConfigTrace::SetCurrentScript(std::uint32_t source_script,
                                   std::uint32_t source_thread) noexcept {
  tls_source_script = source_script;
  tls_source_thread = source_thread;
}

void ConfigTrace::ObserveWriter(void* target, void* config,
                                bool suppress) noexcept {
  if (config == nullptr) {
    return;
  }
  std::uint8_t bytes[0x60];
  bool suppressed = false;
  if (!platform::CopyGuarded(reinterpret_cast<std::uint64_t>(config), bytes,
                             sizeof(bytes))) {
    return;
  }
  if (suppress) {
    // The hooked setter copies this caller-owned buffer immediately after
    // the observer returns. Keep the original in the trace, then make that
    // copy contain zeros. No engine table is written by the observer.
    std::uint8_t zeros[sizeof(bytes)] = {};
    if (!platform::WriteGuarded(reinterpret_cast<std::uint64_t>(config), zeros,
                                sizeof(zeros))) {
      return;
    }
    suppressed = true;
  }
  if (!records_) {
    writers_.fetch_add(1, std::memory_order_relaxed);
    if (suppressed) {
      suppressed_writers_.fetch_add(1, std::memory_order_relaxed);
    }
    return;
  }

  ConfigTraceEvent event{};
  event.tsc = static_cast<std::uint64_t>(__rdtsc());
  event.target = reinterpret_cast<std::uint64_t>(target);
  event.config_pointer = reinterpret_cast<std::uint64_t>(config);
  event.source_script = tls_source_script;
  event.source_thread = tls_source_thread;
  event.os_thread = platform::CurrentThreadId();
  event.kind = static_cast<std::uint16_t>(ConfigTraceKind::kWriter);
  event.reserved = suppressed ? kWriterSuppressed : 0;
  std::memcpy(event.config, bytes, sizeof(event.config));
  writers_.fetch_add(1, std::memory_order_relaxed);
  if (suppressed) {
    suppressed_writers_.fetch_add(1, std::memory_order_relaxed);
  }
  writer_epoch_.fetch_add(1, std::memory_order_release);
  Publish(event);
}

bool ConfigTrace::SnapshotTable(std::uint64_t* hash,
                                std::uint32_t* count) const noexcept {
  if (base_ == 0 || hash == nullptr || count == nullptr) {
    return false;
  }
  std::uint32_t live = 0;
  if (!platform::CopyGuarded(base_ + kTableCountRva, &live, sizeof(live))) {
    return false;
  }
  *count = std::min<std::uint32_t>(live, 1024);
  std::uint64_t result = 1469598103934665603ull;
  for (std::uint32_t i = 0; i < *count; ++i) {
    std::uint8_t record[0x60];
    const std::uint64_t address =
        base_ + kTableRva + static_cast<std::uint64_t>(i) * kRecordStride +
        kRecordConfigOffset;
    if (!platform::CopyGuarded(address, record, sizeof(record))) {
      return false;
    }
    HashBytes(&result, record, sizeof(record));
  }
  *hash = result;
  return true;
}

void ConfigTrace::ObserveConsumer(bool bypassed) noexcept {
  const std::uint64_t call =
      consumer_calls_.fetch_add(1, std::memory_order_relaxed) + 1;
  if (bypassed) {
    bypassed_consumers_.fetch_add(1, std::memory_order_relaxed);
  }
  if (!records_) {
    return;
  }
  const std::uint64_t epoch = writer_epoch_.load(std::memory_order_acquire);
  const bool epoch_changed =
      epoch != drained_writer_epoch_.load(std::memory_order_relaxed);
  const bool sampled = call <= 120 || epoch_changed || call % 600 == 0;
  if (!sampled) {
    return;
  }
  if (epoch_changed) {
    drained_writer_epoch_.store(epoch, std::memory_order_relaxed);
  }

  std::uint64_t hash = 0;
  std::uint32_t count = 0;
  if (!SnapshotTable(&hash, &count)) {
    return;
  }
  ConfigTraceEvent event{};
  event.tsc = static_cast<std::uint64_t>(__rdtsc());
  event.table_hash = hash;
  event.table_count = count;
  event.consumer_calls = call;
  event.os_thread = platform::CurrentThreadId();
  event.kind = static_cast<std::uint16_t>(ConfigTraceKind::kConsumer);
  event.reserved = bypassed ? kConsumerBypassed : 0;
  Publish(event);
}

void ConfigTrace::Publish(const ConfigTraceEvent& event) noexcept {
  const std::uint64_t index = next_.fetch_add(1, std::memory_order_relaxed);
  observed_.fetch_add(1, std::memory_order_relaxed);
  if (index >= kCapacity) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  Record& record = records_[index];
  record.sequence.store(0, std::memory_order_release);
  record.event = event;
  record.sequence.store(index + 1, std::memory_order_release);
}

std::size_t ConfigTrace::Drain(ConfigTraceEvent* out,
                               std::size_t capacity) noexcept {
  if (out == nullptr || !records_) {
    return 0;
  }
  std::size_t count = 0;
  while (count < capacity && read_cursor_ < kCapacity) {
    Record& record = records_[read_cursor_];
    if (record.sequence.load(std::memory_order_acquire) != read_cursor_ + 1) {
      break;
    }
    out[count++] = record.event;
    ++read_cursor_;
  }
  return count;
}

}  // namespace race_ai::probe
