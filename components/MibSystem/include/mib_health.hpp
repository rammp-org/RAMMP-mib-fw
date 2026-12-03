#pragma once

#include <string>

/// @brief The MIB's health record: what a host needs to tell a leak, a stack running out, a
/// starved task or a reset apart, read with no side effects (the service link's INFO and task
/// report). Everything is gathered when asked for; nothing runs in between but tick().
namespace mib::health {

/// Count this boot in the reset record and note how the last one ended. Call once, first thing.
/// The record lives in RTC memory: it survives a panic, a watchdog or a software reset, and
/// starts again when power is applied.
void record_boot();

/// Keep this boot's uptime in the reset record, so the next boot can say how long this one ran.
/// One store to RTC memory: cheap enough for any periodic task.
void tick();

/// One line for the boot log: the boot count and how the previous boot ended.
std::string boot_summary();

/// JSON members (no braces): "boots", "previous", "reset_counts" and "wdt_tasks".
std::string boot_json();

/// JSON member "heap": free, minimum-ever and largest free block, internal RAM and PSRAM.
/// Finding the largest block walks the heap under its lock, so the figures are read at most
/// once a second; a sooner call gets the last ones.
std::string heap_json();

/// JSON members "tasks" (how many) and "stack_min" (the task with the least stack never used).
std::string stack_summary_json();

/// A JSON object with every task: [name, priority, stack bytes never used, run time in us],
/// and "taken_ms", the uptime at which the table was read. A task's CPU share between two
/// reads is the difference of its run times over the difference of "run_time_us".
///
/// Reading the table holds the kernel's lock while every task's unused stack is measured, so
/// it is read at most once a second; a sooner call (and stack_summary_json()) gets the last one.
std::string tasks_json();

} // namespace mib::health
