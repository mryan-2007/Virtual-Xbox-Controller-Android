#include "usb_evdev_reader.h"

#ifdef __ANDROID__
#include <android/log.h>
#define LOG_TAG "UsbEvdevReader"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  LOG_TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN,  LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
#else
#include <cstdio>
#define LOGI(...) do { std::fprintf(stderr, "I/UsbEvdevReader: " __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOGW(...) do { std::fprintf(stderr, "W/UsbEvdevReader: " __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOGE(...) do { std::fprintf(stderr, "E/UsbEvdevReader: " __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#endif

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <utility>

namespace usb_evdev {

namespace {

constexpr int      kMaxEventIndex       = 31;  // scan /dev/input/event0 .. /dev/input/event31
constexpr int      kPollTimeoutMs       = 50;
constexpr uint64_t kRescanIntervalMs    = 1000;
constexpr uint64_t kListenerThrottleMs  = 16;  // ~60 Hz UI/debug mirror

std::atomic<bool> g_running{false};
std::thread       g_thread;

uint64_t monotonic_ms() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000ULL +
           static_cast<uint64_t>(ts.tv_nsec) / 1000000ULL;
}

int open_and_grab_device(const UsbEvdevConfig& config, std::string& out_path) {
    std::string path = find_evdev_path_by_vid_pid(config.vendor_id, config.product_id);
    if (path.empty()) return -1;

    LOGI("Opening matched device %s", path.c_str());
    int fd = open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        const int rw_err = errno;
        fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd < 0) {
            LOGE("Failed to open %s (O_RDWR errno=%d: %s; O_RDONLY errno=%d: %s)",
                 path.c_str(), rw_err, strerror(rw_err), errno, strerror(errno));
            return -1;
        }
        LOGI("Opened %s with O_RDONLY | O_NONBLOCK (O_RDWR denied: %s)",
             path.c_str(), strerror(rw_err));
    } else {
        LOGI("Opened %s with O_RDWR | O_NONBLOCK", path.c_str());
    }

    // Confirm identity directly from the opened node in case of hotplug race.
    struct input_id id{};
    if (ioctl(fd, EVIOCGID, &id) < 0) {
        LOGE("EVIOCGID failed on %s: %s", path.c_str(), strerror(errno));
        close(fd);
        return -1;
    }
    if (id.vendor != config.vendor_id || id.product != config.product_id) {
        LOGE("%s VID/PID mismatch on reopen (got %04x:%04x, want %04x:%04x)",
             path.c_str(), id.vendor, id.product, config.vendor_id, config.product_id);
        close(fd);
        return -1;
    }

    char dev_name[256] = "Unknown";
    ioctl(fd, EVIOCGNAME(sizeof(dev_name) - 1), dev_name);

    if (ioctl(fd, EVIOCGRAB, 1) == 0) {
        LOGI("EVIOCGRAB succeeded on %s (\"%s\", %04x:%04x)",
             path.c_str(), dev_name, id.vendor, id.product);
    } else {
        LOGE("EVIOCGRAB failed on %s (\"%s\", %04x:%04x): %s",
             path.c_str(), dev_name, id.vendor, id.product, strerror(errno));
    }

    out_path = path;
    return fd;
}

void seed_initial_abs(int fd, const UsbEvdevConfig& config, UsbEvdevFrame& state) {
    struct input_absinfo info{};
    if (ioctl(fd, EVIOCGABS(ABS_X), &info) == 0) {
        state.lx = scale_u8_to_s16(info.value);
    }
    if (ioctl(fd, EVIOCGABS(ABS_Y), &info) == 0) {
        state.ly = scale_u8_to_s16(info.value);
    }
    if (ioctl(fd, EVIOCGABS(ABS_Z), &info) == 0) {
        state.rx = scale_u8_to_s16_deadzone(info.value, config.right_stick_center, config.right_stick_deadzone);
    }
    if (ioctl(fd, EVIOCGABS(ABS_RZ), &info) == 0) {
        state.ry = scale_u8_to_s16_deadzone(info.value, config.right_stick_center, config.right_stick_deadzone);
    }
    if (ioctl(fd, EVIOCGABS(ABS_HAT0X), &info) == 0) {
        state.dpad_x = std::clamp(info.value, -1, 1);
    }
    if (ioctl(fd, EVIOCGABS(ABS_HAT0Y), &info) == 0) {
        state.dpad_y = std::clamp(info.value, -1, 1);
    }
}

void release_fd(int& fd, const std::string& path) {
    if (fd < 0) return;
    ioctl(fd, EVIOCGRAB, 0);
    close(fd);
    LOGI("Released %s", path.empty() ? "evdev fd" : path.c_str());
    fd = -1;
}

void set_button_bit(int32_t& buttons, uint32_t bit, bool pressed) {
    if (pressed) {
        buttons |= static_cast<int32_t>(bit);
    } else {
        buttons &= ~static_cast<int32_t>(bit);
    }
}

void reader_loop(UsbEvdevConfig config,
                 FrameCallback on_frame,
                 ThreadHook on_thread_start,
                 ThreadHook on_thread_exit) {
    if (on_thread_start) on_thread_start();

    int fd = -1;
    std::string active_path;
    uint64_t last_scan_ms     = 0;
    uint64_t last_listener_ms = 0;

    UsbEvdevFrame state{};
    UsbEvdevFrame last_emitted{};

    auto emit_if_needed = [&](bool force, bool force_listener) {
        if (!on_frame) return;
        const bool changed = force || (state != last_emitted);
        if (!changed) return;

        const bool discrete_changed =
            force_listener ||
            state.buttons != last_emitted.buttons ||
            state.lt != last_emitted.lt ||
            state.rt != last_emitted.rt ||
            state.dpad_x != last_emitted.dpad_x ||
            state.dpad_y != last_emitted.dpad_y;

        const uint64_t now_ms = monotonic_ms();
        const bool notify_listener = discrete_changed || (now_ms - last_listener_ms >= kListenerThrottleMs);
        if (notify_listener) last_listener_ms = now_ms;

        last_emitted = state;
        on_frame(state, notify_listener);
    };

    LOGI("USB OTG evdev reader started (target VID=0x%04X PID=0x%04X, RS center=%d deadzone=+/-%d)",
         config.vendor_id, config.product_id,
         config.right_stick_center, config.right_stick_deadzone);

    while (g_running.load()) {
        if (fd < 0) {
            const uint64_t now_ms = monotonic_ms();
            if (last_scan_ms == 0 || (now_ms - last_scan_ms) >= kRescanIntervalMs) {
                last_scan_ms = now_ms;
                fd = open_and_grab_device(config, active_path);
                if (fd >= 0) {
                    state = UsbEvdevFrame{};
                    seed_initial_abs(fd, config, state);
                    emit_if_needed(/*force=*/true, /*force_listener=*/true);
                }
            }
            if (fd < 0) {
                struct timespec req = {0, 100L * 1000L * 1000L};  // 100 ms
                nanosleep(&req, nullptr);
                continue;
            }
        }

        struct pollfd pfd{};
        pfd.fd     = fd;
        pfd.events = POLLIN;

        const int pr = poll(&pfd, 1, kPollTimeoutMs);
        if (pr < 0) {
            if (errno == EINTR) continue;
            LOGW("poll(%s) failed: %s", active_path.c_str(), strerror(errno));
            release_fd(fd, active_path);
            state = UsbEvdevFrame{};
            emit_if_needed(/*force=*/true, /*force_listener=*/true);
            continue;
        }
        if (pr == 0) continue;

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            LOGI("Device disconnected: %s (revents=0x%x)", active_path.c_str(), pfd.revents);
            release_fd(fd, active_path);
            active_path.clear();
            state = UsbEvdevFrame{};
            emit_if_needed(/*force=*/true, /*force_listener=*/true);
            continue;
        }

        if (!(pfd.revents & POLLIN)) continue;

        struct input_event events[64];
        bool dirty = false;
        while (g_running.load()) {
            const ssize_t n = read(fd, events, sizeof(events));
            if (n < 0) {
                if (errno == EAGAIN || errno == EINTR) break;
                LOGI("read(%s) ended: %s", active_path.c_str(), strerror(errno));
                release_fd(fd, active_path);
                active_path.clear();
                state = UsbEvdevFrame{};
                emit_if_needed(/*force=*/true, /*force_listener=*/true);
                dirty = false;
                break;
            }
            if (n == 0) break;

            const size_t count = static_cast<size_t>(n) / sizeof(struct input_event);
            for (size_t i = 0; i < count; ++i) {
                const auto& ev = events[i];
                if (ev.type == EV_SYN) {
                    if (ev.code == SYN_REPORT && dirty) {
                        emit_if_needed(/*force=*/false, /*force_listener=*/false);
                        dirty = false;
                    }
                } else if (apply_dragonrise_event(ev, config, state)) {
                    dirty = true;
                }
            }
        }

        if (dirty && fd >= 0) {
            emit_if_needed(/*force=*/false, /*force_listener=*/false);
        }
    }

    if (fd >= 0) {
        state = UsbEvdevFrame{};
        emit_if_needed(/*force=*/true, /*force_listener=*/true);
        release_fd(fd, active_path);
    }

    LOGI("USB OTG evdev reader stopped");
    if (on_thread_exit) on_thread_exit();
}

}  // namespace

int32_t scale_u8_to_s16(int32_t raw) {
    const int32_t clamped = std::clamp(raw, kStickAxisMin, kStickAxisMax);
    // 65535 / 255 == 257 exactly: 0 -> -32768, 255 -> 32767.
    return clamped * 257 - 32768;
}

int32_t scale_u8_to_s16_deadzone(int32_t raw, int32_t center, int32_t deadzone) {
    const int32_t clamped = std::clamp(raw, kStickAxisMin, kStickAxisMax);
    const int32_t delta = clamped - center;
    if (delta >= -deadzone && delta <= deadzone) {
        return 0;
    }
    return scale_u8_to_s16(clamped);
}

bool apply_dragonrise_event(const struct input_event& ev,
                            const UsbEvdevConfig& config,
                            UsbEvdevFrame& state) {
    if (ev.type == EV_KEY) {
        const bool pressed = (ev.value != 0);
        // DragonRise Inc. Generic USB Joystick (0079:0006) buttons 1..12
        // mapped to Xbox 360 face positions:
        //   BTN 1 (Top)    -> BTN_Y (0x134)
        //   BTN 2 (Right)  -> BTN_B (0x131)
        //   BTN 3 (Bottom) -> BTN_A (0x130)
        //   BTN 4 (Left)   -> BTN_X (0x133)
        switch (ev.code) {
            case BTN_TRIGGER: set_button_bit(state.buttons, kBtnY,      pressed); return true; // BTN 1 (Top)
            case BTN_THUMB:   set_button_bit(state.buttons, kBtnB,      pressed); return true; // BTN 2 (Right)
            case BTN_THUMB2:  set_button_bit(state.buttons, kBtnA,      pressed); return true; // BTN 3 (Bottom)
            case BTN_TOP:     set_button_bit(state.buttons, kBtnX,      pressed); return true; // BTN 4 (Left)
            case BTN_TOP2:    set_button_bit(state.buttons, kBtnLB,     pressed); return true; // BTN 5
            case BTN_PINKIE:  set_button_bit(state.buttons, kBtnRB,     pressed); return true; // BTN 6
            case BTN_BASE:    state.lt = pressed ? 255 : 0;                       return true; // BTN 7 -> LT
            case BTN_BASE2:   state.rt = pressed ? 255 : 0;                       return true; // BTN 8 -> RT
            case BTN_BASE3:   set_button_bit(state.buttons, kBtnSelect, pressed); return true; // BTN 9
            case BTN_BASE4:   set_button_bit(state.buttons, kBtnStart,  pressed); return true; // BTN 10
            case BTN_BASE5:   set_button_bit(state.buttons, kBtnThumbL, pressed); return true; // BTN 11
            case BTN_BASE6:   set_button_bit(state.buttons, kBtnThumbR, pressed); return true; // BTN 12
            default:          return false;
        }
    }

    if (ev.type == EV_ABS) {
        switch (ev.code) {
            case ABS_X:
                state.lx = scale_u8_to_s16(ev.value);
                return true;
            case ABS_Y:
                state.ly = scale_u8_to_s16(ev.value);
                return true;
            case ABS_Z:
                state.rx = scale_u8_to_s16_deadzone(ev.value, config.right_stick_center, config.right_stick_deadzone);
                return true;
            case ABS_RZ:
                state.ry = scale_u8_to_s16_deadzone(ev.value, config.right_stick_center, config.right_stick_deadzone);
                return true;
            case ABS_HAT0X:
                state.dpad_x = std::clamp(ev.value, -1, 1);
                return true;
            case ABS_HAT0Y:
                state.dpad_y = std::clamp(ev.value, -1, 1);
                return true;
            default:
                return false;
        }
    }

    return false;
}

std::string find_evdev_path_by_vid_pid(uint16_t vendor_id, uint16_t product_id) {
    LOGI("Scanning /dev/input/event0..event%d for VID=0x%04X PID=0x%04X (direct EVIOCGID)",
         kMaxEventIndex, vendor_id, product_id);

    int opened = 0;
    int denied = 0;
    int missing = 0;
    int ioctl_errors = 0;

    for (int i = 0; i <= kMaxEventIndex; ++i) {
        std::string path = "/dev/input/event" + std::to_string(i);
        int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
        if (fd < 0) {
            if (errno == ENOENT) {
                ++missing;
            } else if (errno == EACCES || errno == EPERM) {
                ++denied;
                LOGE("open(%s) denied: %s", path.c_str(), strerror(errno));
            } else {
                LOGE("open(%s) failed: %s", path.c_str(), strerror(errno));
            }
            continue;
        }

        ++opened;
        struct input_id id{};
        if (ioctl(fd, EVIOCGID, &id) < 0) {
            ++ioctl_errors;
            LOGE("EVIOCGID failed on %s: %s", path.c_str(), strerror(errno));
            close(fd);
            continue;
        }

        char dev_name[256] = "Unknown";
        ioctl(fd, EVIOCGNAME(sizeof(dev_name) - 1), dev_name);
        LOGI("Checked %s: VID=0x%04X PID=0x%04X bus=0x%04X name=\"%s\"",
             path.c_str(), id.vendor, id.product, id.bustype, dev_name);

        close(fd);
        if (id.vendor == vendor_id && id.product == product_id) {
            LOGI("Matched %s (VID=0x%04X PID=0x%04X name=\"%s\")",
                 path.c_str(), id.vendor, id.product, dev_name);
            return path;
        }
    }

    LOGI("Scan complete: no match for %04X:%04X (opened=%d denied=%d missing=%d ioctl_err=%d)",
         vendor_id, product_id, opened, denied, missing, ioctl_errors);
    return {};
}

void start_usb_evdev_reader(const UsbEvdevConfig& config,
                            FrameCallback on_frame,
                            ThreadHook on_thread_start,
                            ThreadHook on_thread_exit) {
    stop_usb_evdev_reader();
    g_running.store(true);
    g_thread = std::thread(reader_loop, config, std::move(on_frame),
                           std::move(on_thread_start), std::move(on_thread_exit));
}

void stop_usb_evdev_reader() {
    g_running.store(false);
    if (g_thread.joinable()) {
        g_thread.join();
    }
}

}  // namespace usb_evdev
