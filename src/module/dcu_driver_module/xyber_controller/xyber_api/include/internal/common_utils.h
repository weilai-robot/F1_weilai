/*
 * @Author: richie.li
 * @Date: 2024-10-21 14:10:06
 * @LastEditors: richie.li
 * @LastEditTime: 2024-10-21 20:17:19
 */

#pragma once

#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <ctime>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

namespace xyber_utils {

/**
 * @description: 退出路径诊断日志：stderr 直打 + 墙钟时间戳 + 立即 flush。
 * Shutdown 阶段 AimRT 日志后端可能已停止或缓冲未刷，LOG 宏与 AIMRT 日志宏均不保证可见；
 * 本函数直接写 stderr，用于真机核对 Ctrl+C 是否走到下使能（DisableAllActuator）各步。
 * 统一前缀 [EXIT]，方便终端 grep。
 * @return {*}
 */
inline void LogExit(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
inline void LogExit(const char* fmt, ...) {
  // 防止外层 tee/管道在 Ctrl+C 时先退出导致写 stderr 触发 SIGPIPE 杀掉进程，
  // 从而中断后续 DisableAllActuator() 电机卸力。
  static const bool kIgnoreSigpipeOnce = []() {
    std::signal(SIGPIPE, SIG_IGN);
    return true;
  }();
  (void)kIgnoreSigpipeOnce;

  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  struct tm tmv;
  localtime_r(&ts.tv_sec, &tmv);
  char head[16];
  strftime(head, sizeof(head), "%H:%M:%S", &tmv);
  char msg[256];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(msg, sizeof(msg), fmt, ap);
  va_end(ap);
  fprintf(stderr, "[EXIT %s.%03ld] %s\n", head, ts.tv_nsec / 1000000L, msg);
  fflush(stderr);
}

/**
 * @description: 距 t0 已流逝的毫秒数（steady_clock，不受墙钟跳变影响）
 * @return {long long}
 */
inline long long ElapsedMsSince(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now() - t0)
      .count();
}
#define LOG_INFO(s, ...) printf("[INFO] " s "\n", ##__VA_ARGS__)
#define LOG_WARN(s, ...) printf("\033[33m[WARN] " s "\033[0m\n", ##__VA_ARGS__)
#define LOG_ERROR(s, ...) printf("\033[31m[ERROR] " s "\033[0m\n", ##__VA_ARGS__)
#define LOG_DEBUG(s, ...) printf("\033[32m[DEBUG] " s "\033[0m\n", ##__VA_ARGS__)

/**
 * @description: float转Bytes
 * @param {float} _f
 * @param {uint8_t} *_bytes
 * @return void
 */
void FloatToBytes(const float _f, uint8_t *_bytes);

/**
 * @description: Bytes转float
 * @param {uint8_t} *_bytes
 * @return {float}
 */
float BytesToFloat(const uint8_t *_bytes);

/**
 * @description: uint16转bytes
 * @param {uint16_t} _f
 * @param {uint8_t} *_bytes
 * @return void
 */
void Uint16ToBytes(const uint16_t _f, uint8_t *_bytes);

/**
 * @description: bytes转uint16
 * @param {uint8_t} *_bytes
 * @return {uint16_t}
 */
uint16_t BytesToUint16(const uint8_t *_bytes);

/**
 * @brief Set the Real Time Thread object
 *
 * @param pid
 * @param name
 * @param rt_priority
 * @param bind_cpu
 * @return true
 * @return false
 */
bool SetRealTimeThread(pthread_t pid, std::string name, int rt_priority = -1, int bind_cpu = -1);

}  // namespace xyber_utils