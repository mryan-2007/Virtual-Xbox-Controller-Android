#include "usb_evdev_reader.h"

#ifdef __ANDROID__
#include <android/log.h>
#define LOG_TAG "usb_evdev"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  LOG_TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN,  LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
#else
#include <cstdio>
#define LOGI(...) do { std::fprintf(stderr, "I/usb_evdev: " __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOGW(...) do { std::fprintf(stderr, "W/usb_evdev: " __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#define LOGE(...) do { std::fprintf(stderr, "E/usb_evdev: " __VA_ARGS__); std::fprintf(stderr, "\n"); } while (0)
#endif

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

namespace usb_evdev {

namespace {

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

bool read_hex_file(const std::string& path, uint16_t& out) {
    std::ifstream file(path);
    if (!file.is_open()) return false;
    std::string token;
    if (!(file >> token)) return false;
    char* end = nullptr;
    unsigned long val = std::strtoul(token.c_str(), &end, 16);
    if (end == token.c_str() || val > 0xFFFFul) return false;
    out = static_cast<uint16_t>(val);
    return true;
}

bool parse_proc_id_line(const std::string& line, uint16_t& vid_out, uint16_t& pid_out) {
    // Format: I: Bus=0003 Vendor=0079 Product=0006 Version=0110
    if (line.size() < 3 || line[0] != 'I' || line[1] != ':') return false;
    const auto vpos = line.find("Vendor=");
    const auto ppos = line.find("Product=");
    if (vpos == std::string::npos || ppos == std::string::npos) return false;

    char* end = nullptr;
    unsigned long vid = std::strtoul(line.c_str() + vpos + 7, &end, 16);
    if (end == line.c_str() + vpos + 7 || vid > 0xFFFFul) return false;

    unsigned long pid = std::strtoul(line.c_str() + ppos + 8, &end, 16);
    if (end == line.c_str() + ppos + 8 || pid > 0xFFFFul) return false;

    vid_out = static_cast<uint16_t>(vid);
    pid_out = static_cast<uint16_t>(pid);
    return true;
}

std::string extract_event_handler(const std::string& line) {
    // Format: H: Handlers=event7 js0
    if (line.size() < 3 || line[0] != 'H' || line[1] != ':') return {};
    const auto hpos = line.find("Handlers=");
    if (hpos == std::string::npos) return {};

    std::istringstream iss(line.substr(hpos + 9));
    std::string tok;
    while (iss >> tok) {
        if (tok.rfind("event", 0) == 0 && tok.size() > 5) {
            bool all_digits = std::all_of(tok.begin() + 5, tok.end(), [](unsigned char c) {
                return std::isdigit(c) != 0;
            });
            if (all_digits) {
                return "/dev/input/" + tok;
            }
        }
    }
    return {};
}

std::string find_via_proc(uint16_t vendor_id, uint16_t product_id) {
    std::ifstream file("/proc/bus/input/devices");
    if (!file.is_open()) return {};

    bool block_matches = false;
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty()) {
            block_matches = false;
            continue;
        }
        if (line[0] == 'I') {
            uint16_t vid = 0;
            uint16_t pid = 0;
            block_matches = parse_proc_id_line(line, vid, pid) &&
                            vid == vendor_id &&
                            pid == product_id;
        } else if (block_matches && line[0] == 'H') {
            std::string path = extract_event_handler(line);
            if (!path.empty()) return path;
        }
    }
    return {};
}

std::string find_via_sysfs(uint16_t vendor_id, uint16_t product_id) {
    DIR* dir = opendir("/sys/class/input");
    if (!dir) return {};

    std::string result;
    struct dirent* entry = nullptr;
    while ((entry = readdir(dir)) != nullptr) {
        if (std::strncmp(entry->d_name, "event", 5) != 0) continue;
        std::string base = std::string("/sys/class/input/") + entry->d_name + "/device/id/";
        uint16_t vid = 0;
        uint16_t pid = 0;
        if (read_hex_file(base + "vendor", vid) &&
            read_hex_file(base + "product", pid) &&
            vid == vendor_id &&
            pid == product_id) {
            result = std::string("/dev/input/") + entry->d_name;
            break;
        }
    }
    closedir(dir);
    return result;
}

int open_and_grab_device(const UsbEvdevConfig& config, std::string& out_path) {
    std::string path = find_evdev_path_by_vid_pid(config.vendor_id, config.product_id);
    if (path.empty()) return -1;

    int fd = open(path.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) fd = open(path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) {
        LOGW("open(%s) failed: %s", path.c_str(), strerror(errno));
        return -1;
    }

    // Confirm identity directly from the opened node in case of hotplug race.
    struct input_id id{};
    if (ioctl(fd, EVIOCGID, &id) < 0 ||
        id.vendor != config.vendor_id ||
        id.product != config.product_id) {
        LOGW("%s VID/PID mismatch (got %04x:%04x, want %04x:%04x)",
             path.c_str(), id.vendor, id.product, config.vendor_id, config.product_id);
        close(fd);
        return -1;
    }

    char dev_name[256] = "Unknown";
    ioctl(fd, EVIOCGNAME(sizeof(dev_name) - 1), dev_name);

    if (ioctl(fd, EVIOCGRAB, 1) == 0) {
        LOGI("Grabbed %s (\"%s\", %04x:%04x) exclusively with EVIOCGRAB",
             path.c_str(), dev_name, id.vendor, id.product);
    } else {
        LOGW("EVIOCGRAB failed on %s (\"%s\"): %s",
             path.c_str(), dev_name, strerror(errno));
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
    std::string path = find_via_proc(vendor_id, product_id);
    if (!path.empty()) return path;
    return find_via_sysfs(vendor_id, product_id);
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
