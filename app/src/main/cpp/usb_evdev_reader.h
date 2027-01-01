#pragma once

#include <cstdint>
#include <functional>
#include <linux/input.h>
#include <string>

namespace usb_evdev {

constexpr uint16_t kDragonRiseVendorId  = 0x0079;
constexpr uint16_t kDragonRiseProductId = 0x0006;

constexpr int32_t kStickAxisMin        = 0;
constexpr int32_t kStickAxisMax        = 255;
constexpr int32_t kRightStickCenter    = 127;
constexpr int32_t kRightStickDeadzone  = 6;  // filters resting jitter (0x7c..0x80)

// Bit indices MUST match XboxButtons (XboxDescriptor.kt) and bit_to_key[] (uinput_jni.cpp).
enum XboxBit : uint32_t {
    kBtnA      = 1u << 0,   // BTN_SOUTH  (0x130)
    kBtnB      = 1u << 1,   // BTN_EAST   (0x131)
    kBtnX      = 1u << 2,   // BTN_X      (0x133)
    kBtnY      = 1u << 3,   // BTN_Y      (0x134)
    kBtnLB     = 1u << 4,   // BTN_TL
    kBtnRB     = 1u << 5,   // BTN_TR
    kBtnSelect = 1u << 6,   // BTN_SELECT
    kBtnStart  = 1u << 7,   // BTN_START
    kBtnMode   = 1u << 8,   // BTN_MODE
    kBtnThumbL = 1u << 9,   // BTN_THUMBL
    kBtnThumbR = 1u << 10,  // BTN_THUMBR
};

struct UsbEvdevFrame {
    int32_t buttons = 0;  // XboxBit mask
    int32_t lx      = 0;  // -32768..32767
    int32_t ly      = 0;  // -32768..32767
    int32_t rx      = 0;  // -32768..32767
    int32_t ry      = 0;  // -32768..32767
    int32_t lt      = 0;  // 0..255
    int32_t rt      = 0;  // 0..255
    int32_t dpad_x  = 0;  // -1..1
    int32_t dpad_y  = 0;  // -1..1

    bool operator==(const UsbEvdevFrame& other) const {
        return buttons == other.buttons &&
               lx == other.lx && ly == other.ly &&
               rx == other.rx && ry == other.ry &&
               lt == other.lt && rt == other.rt &&
               dpad_x == other.dpad_x && dpad_y == other.dpad_y;
    }

    bool operator!=(const UsbEvdevFrame& other) const {
        return !(*this == other);
    }
};

struct UsbEvdevConfig {
    uint16_t vendor_id            = kDragonRiseVendorId;
    uint16_t product_id           = kDragonRiseProductId;
    int32_t  right_stick_center   = kRightStickCenter;
    int32_t  right_stick_deadzone = kRightStickDeadzone;
};

using FrameCallback    = std::function<void(const UsbEvdevFrame& frame, bool notify_listener)>;
using ThreadHook       = std::function<void()>;

// Pure mapping helpers (exposed for host unit verification).
int32_t scale_u8_to_s16(int32_t raw);
int32_t scale_u8_to_s16_deadzone(int32_t raw, int32_t center, int32_t deadzone);
bool apply_dragonrise_event(const struct input_event& ev,
                            const UsbEvdevConfig& config,
                            UsbEvdevFrame& state);

// Auto-detects the /dev/input/eventX path for the given USB VID/PID by directly
// probing /dev/input/event0..event31 with O_RDONLY | O_NONBLOCK and EVIOCGID.
std::string find_evdev_path_by_vid_pid(uint16_t vendor_id, uint16_t product_id);

// Starts the background reader thread (stops any previously running instance first).
void start_usb_evdev_reader(const UsbEvdevConfig& config,
                            FrameCallback on_frame,
                            ThreadHook on_thread_start = {},
                            ThreadHook on_thread_exit  = {});

// Stops the background reader thread, releases EVIOCGRAB, and joins cleanly.
void stop_usb_evdev_reader();

}  // namespace usb_evdev
