#include "mib_health.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <vector>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "format.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr uint32_t kMagic = 0x4d494248; // "MIBH"
constexpr size_t kReasons = 16;         // esp_reset_reason_t has 16 values in ESP-IDF 6.0
constexpr size_t kPrevious = 4;

/// How one earlier boot ended, and how long it had run (to the last tick()).
struct Ended {
  uint32_t reason;
  uint32_t uptime_s;
};

struct BootRecord {
  uint32_t magic;
  uint32_t magic_inverse;
  uint32_t boots;                        ///< Since power was applied, this boot included.
  uint32_t uptime_s;                     ///< This boot, at the last tick().
  std::array<uint32_t, kReasons> counts; ///< Resets by reason, since power was applied.
  std::array<Ended, kPrevious> previous; ///< Newest first.
  uint32_t previous_count;
  char wdt_tasks[128];      ///< Written by the task watchdog's handler just before it panics.
  char last_wdt_tasks[128]; ///< wdt_tasks of the boot a task watchdog ended.
};

RTC_NOINIT_ATTR BootRecord s_record;

const char *reason_name(uint32_t reason) {
  switch (static_cast<esp_reset_reason_t>(reason)) {
  case ESP_RST_POWERON:
    return "power-on";
  case ESP_RST_EXT:
    return "external";
  case ESP_RST_SW:
    return "software";
  case ESP_RST_PANIC:
    return "panic";
  case ESP_RST_INT_WDT:
    return "interrupt watchdog";
  case ESP_RST_TASK_WDT:
    return "task watchdog";
  case ESP_RST_WDT:
    return "watchdog";
  case ESP_RST_BROWNOUT:
    return "brownout";
  case ESP_RST_PWR_GLITCH:
    return "power glitch";
  case ESP_RST_CPU_LOCKUP:
    return "cpu lockup";
  default:
    return "other";
  }
}

bool record_valid() { return s_record.magic == kMagic && s_record.magic_inverse == ~kMagic; }

/// Task names are the application's own, but keep the JSON well formed whatever they hold.
std::string json_safe(const char *text) {
  std::string out;
  for (const char *c = text; *c != '\0'; ++c) {
    if (*c == '"' || *c == '\\' || static_cast<unsigned char>(*c) < 0x20) {
      out.push_back('_');
    } else {
      out.push_back(*c);
    }
  }
  return out;
}

struct WdtText {
  size_t used;
  bool caption_seen;
};

/// esp_task_wdt_print_triggered_tasks() hands over a caption, then "\n - ", a name and
/// " (CPU n)" for each entry that was not fed. Keep "name;name": 128 bytes hold seven names.
void wdt_append(void *opaque, const char *text) {
  auto *state = static_cast<WdtText *>(opaque);
  if (!state->caption_seen) {
    state->caption_seen = true;
    return;
  }
  if (std::strncmp(text, " (CPU", 5) == 0) {
    return;
  }
  if (text[0] == '\n') {
    text = state->used ? ";" : "";
  }
  for (; *text != '\0' && state->used + 1 < sizeof(s_record.wdt_tasks); ++text) {
    s_record.wdt_tasks[state->used++] = *text;
  }
  s_record.wdt_tasks[state->used] = '\0';
}

struct TaskRow {
  std::array<char, configMAX_TASK_NAME_LEN> name;
  uint32_t priority;
  uint32_t stack_free; ///< Bytes the task has never used (its stack's high-water mark).
  uint64_t run_time_us;
};

struct TaskTable {
  int64_t taken_us{0};
  uint64_t run_time_us{0}; ///< All tasks together: the denominator for a task's CPU share.
  std::vector<TaskRow> rows;
};

/// The task table, at most kTaskTablePeriodUs old. uxTaskGetSystemState() holds the kernel's
/// lock, with interrupts off on this core, while it walks every task's unused stack; the
/// cache bounds that to once a second however often a host asks.
TaskTable task_table() {
  constexpr int64_t kTaskTablePeriodUs = 1000000;
  static std::mutex mutex;
  static TaskTable table;
  std::lock_guard<std::mutex> lock(mutex);
  const int64_t now = esp_timer_get_time();
  if (table.taken_us != 0 && now - table.taken_us < kTaskTablePeriodUs) {
    return table;
  }
  // A few spare rows: tasks can start between the count and the snapshot.
  std::vector<TaskStatus_t> tasks(uxTaskGetNumberOfTasks() + 4);
  configRUN_TIME_COUNTER_TYPE total = 0;
  const UBaseType_t n = uxTaskGetSystemState(tasks.data(), tasks.size(), &total);
  table.taken_us = now;
  table.run_time_us = total;
  table.rows.clear();
  for (UBaseType_t i = 0; i < n; i++) {
    TaskRow row{};
    std::strncpy(row.name.data(), tasks[i].pcTaskName, row.name.size() - 1);
    row.priority = tasks[i].uxCurrentPriority;
    row.stack_free = tasks[i].usStackHighWaterMark;
    row.run_time_us = tasks[i].ulRunTimeCounter;
    table.rows.push_back(row);
  }
  return table;
}

} // namespace

/// ESP-IDF calls this from the task watchdog's interrupt, after it has printed the tasks that
/// were not fed and before it panics. The console is out of reach on the chair, so keep the
/// names where the next boot can report them.
extern "C" void esp_task_wdt_isr_user_handler(void) {
  if (!record_valid()) {
    return;
  }
  WdtText state{.used = 0, .caption_seen = false};
  s_record.wdt_tasks[0] = '\0';
  esp_task_wdt_print_triggered_tasks(&wdt_append, &state, nullptr);
}

namespace mib::health {

void record_boot() {
  const auto reason = static_cast<uint32_t>(esp_reset_reason());
  if (!record_valid() || reason == static_cast<uint32_t>(ESP_RST_POWERON)) {
    s_record = {};
    s_record.magic = kMagic;
    s_record.magic_inverse = ~kMagic;
  } else {
    std::rotate(s_record.previous.rbegin(), s_record.previous.rbegin() + 1,
                s_record.previous.rend());
    s_record.previous[0] = {.reason = reason, .uptime_s = s_record.uptime_s};
    s_record.previous_count = std::min<uint32_t>(s_record.previous_count + 1, kPrevious);
    s_record.counts[std::min<size_t>(reason, kReasons - 1)]++;
    s_record.wdt_tasks[sizeof(s_record.wdt_tasks) - 1] = '\0';
    if (reason == static_cast<uint32_t>(ESP_RST_TASK_WDT)) {
      std::memcpy(s_record.last_wdt_tasks, s_record.wdt_tasks, sizeof(s_record.last_wdt_tasks));
    }
  }
  s_record.wdt_tasks[0] = '\0';
  s_record.boots++;
  s_record.uptime_s = 0;
}

void tick() { s_record.uptime_s = static_cast<uint32_t>(esp_timer_get_time() / 1000000); }

std::string boot_summary() {
  if (s_record.previous_count == 0) {
    return fmt::format("boot 1 since power-on (reset reason: {})",
                       reason_name(static_cast<uint32_t>(esp_reset_reason())));
  }
  const auto &last = s_record.previous[0];
  std::string text = fmt::format("boot {} since power-on; the last one ran {} s and ended by "
                                 "reset reason: {}",
                                 s_record.boots, last.uptime_s, reason_name(last.reason));
  if (last.reason == static_cast<uint32_t>(ESP_RST_TASK_WDT) &&
      s_record.last_wdt_tasks[0] != '\0') {
    text += fmt::format("; not fed: {}", json_safe(s_record.last_wdt_tasks));
  }
  return text;
}

std::string boot_json() {
  std::string json = fmt::format("\"boots\":{},\"previous\":[", s_record.boots);
  for (size_t i = 0; i < s_record.previous_count && i < kPrevious; i++) {
    json += fmt::format("{}{{\"ended\":\"{}\",\"uptime_s\":{}}}", i ? "," : "",
                        reason_name(s_record.previous[i].reason), s_record.previous[i].uptime_s);
  }
  json += "],\"reset_counts\":{";
  bool first = true;
  for (size_t reason = 0; reason < kReasons; reason++) {
    if (s_record.counts[reason] == 0) {
      continue;
    }
    // Reasons without a name of their own share "other": report them by number.
    const char *name = reason_name(static_cast<uint32_t>(reason));
    json +=
        std::strcmp(name, "other") == 0
            ? fmt::format("{}\"reason {}\":{}", first ? "" : ",", reason, s_record.counts[reason])
            : fmt::format("{}\"{}\":{}", first ? "" : ",", name, s_record.counts[reason]);
    first = false;
  }
  s_record.last_wdt_tasks[sizeof(s_record.last_wdt_tasks) - 1] = '\0';
  json += fmt::format("}},\"wdt_tasks\":\"{}\"", json_safe(s_record.last_wdt_tasks));
  return json;
}

std::string heap_json() {
  // heap_caps_get_largest_free_block() walks every block of a heap with that heap's lock held,
  // which stops any malloc() or free() on the other core for as long. Like the task table, at
  // most once a second however often a host asks.
  constexpr int64_t kHeapPeriodUs = 1000000;
  static std::mutex mutex;
  static std::string cached;
  static int64_t taken_us = 0;
  std::lock_guard<std::mutex> lock(mutex);
  const int64_t now = esp_timer_get_time();
  if (!cached.empty() && now - taken_us < kHeapPeriodUs) {
    return cached;
  }
  const auto region = [](const char *name, uint32_t caps) {
    return fmt::format("\"{}\":{{\"free\":{},\"min\":{},\"largest\":{}}}", name,
                       heap_caps_get_free_size(caps), heap_caps_get_minimum_free_size(caps),
                       heap_caps_get_largest_free_block(caps));
  };
  cached = fmt::format("\"heap\":{{{},{}}}", region("internal", MALLOC_CAP_INTERNAL),
                       region("psram", MALLOC_CAP_SPIRAM));
  taken_us = now;
  return cached;
}

std::string stack_summary_json() {
  const auto table = task_table();
  const auto lowest =
      std::min_element(table.rows.begin(), table.rows.end(),
                       [](const auto &a, const auto &b) { return a.stack_free < b.stack_free; });
  if (lowest == table.rows.end()) {
    return "\"tasks\":0";
  }
  return fmt::format("\"tasks\":{},\"stack_min\":[\"{}\",{}]", table.rows.size(),
                     json_safe(lowest->name.data()), lowest->stack_free);
}

std::string tasks_json() {
  const auto table = task_table();
  std::string json = fmt::format("{{\"taken_ms\":{},\"run_time_us\":{},\"tasks\":[",
                                 table.taken_us / 1000, table.run_time_us);
  for (size_t i = 0; i < table.rows.size(); i++) {
    const auto &row = table.rows[i];
    json += fmt::format("{}[\"{}\",{},{},{}]", i ? "," : "", json_safe(row.name.data()),
                        row.priority, row.stack_free, row.run_time_us);
  }
  json += "]}";
  return json;
}

} // namespace mib::health
