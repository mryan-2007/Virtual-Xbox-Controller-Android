package com.virtualcontroller.android.usb

import com.virtualcontroller.android.uinput.XboxButtons

/**
 * Raw 8-byte USB HID report parser for DragonRise Inc. Generic USB Joystick (0079:0006).
 *
 * Bypasses Android's hid-dr kernel driver (which mangles the right stick by mapping a
 * floating byte to ABS_Z). Packet layout:
 *   byte 0: Left Stick X  (0..255 -> -32768..32767)
 *   byte 1: Left Stick Y  (0..255 -> -32768..32767)
 *   byte 2: ignored (floating/unused byte on this hardware)
 *   byte 3: Right Stick X (0..255 -> -32768..32767, +/-6 deadzone around 127)
 *   byte 4: Right Stick Y (0..255 -> -32768..32767, +/-6 deadzone around 127)
 *   byte 5: low nibble (0x0F) hat D-pad (0=N..7=NW, 8/15=center);
 *           high nibble face buttons (0x10=Y, 0x20=B, 0x40=A, 0x80=X)
 *   byte 6: 0x01=LB, 0x02=RB, 0x04=LT(255), 0x08=RT(255),
 *           0x10=Select, 0x20=Start, 0x40=L3, 0x80=R3
 */
object DragonRiseHidParser {

    const val VENDOR_ID = 0x0079
    const val PRODUCT_ID = 0x0006
    const val REPORT_LEN = 8

    const val RIGHT_STICK_CENTER = 127
    const val RIGHT_STICK_DEADZONE = 6

    data class XboxFrame(
        val buttons: Int = 0,
        val lx: Int = 0,
        val ly: Int = 0,
        val rx: Int = 0,
        val ry: Int = 0,
        val lt: Int = 0,
        val rt: Int = 0,
        val dpadX: Int = 0,
        val dpadY: Int = 0,
    )

    val NEUTRAL = XboxFrame()

    fun scaleU8ToS16(raw: Int): Int {
        val clamped = raw.coerceIn(0, 255)
        // 65535 / 255 == 257 exactly: 0 -> -32768, 255 -> 32767
        return clamped * 257 - 32768
    }

    fun scaleU8ToS16Deadzone(
        raw: Int,
        center: Int = RIGHT_STICK_CENTER,
        deadzone: Int = RIGHT_STICK_DEADZONE,
    ): Int {
        val clamped = raw.coerceIn(0, 255)
        val delta = clamped - center
        if (delta in -deadzone..deadzone) return 0
        return scaleU8ToS16(clamped)
    }

    fun parse(report: ByteArray, length: Int = report.size): XboxFrame? {
        if (length < 7 || report.size < 7) return null

        val lx = scaleU8ToS16(report[0].toInt() and 0xFF)
        val ly = scaleU8ToS16(report[1].toInt() and 0xFF)
        // byte 2 intentionally skipped
        val rx = scaleU8ToS16Deadzone(report[3].toInt() and 0xFF)
        val ry = scaleU8ToS16Deadzone(report[4].toInt() and 0xFF)

        val b5 = report[5].toInt() and 0xFF
        val b6 = report[6].toInt() and 0xFF

        val (dpadX, dpadY) = when (b5 and 0x0F) {
            0 ->  0 to -1  // N
            1 ->  1 to -1  // NE
            2 ->  1 to  0  // E
            3 ->  1 to  1  // SE
            4 ->  0 to  1  // S
            5 -> -1 to  1  // SW
            6 -> -1 to  0  // W
            7 -> -1 to -1  // NW
            else -> 0 to 0 // 8, 15, or any other value = center
        }

        var buttons = 0
        // Byte 5 high nibble: face buttons (Xbox positions)
        if ((b5 and 0x10) != 0) buttons = buttons or XboxButtons.Y
        if ((b5 and 0x20) != 0) buttons = buttons or XboxButtons.B
        if ((b5 and 0x40) != 0) buttons = buttons or XboxButtons.A
        if ((b5 and 0x80) != 0) buttons = buttons or XboxButtons.X

        // Byte 6: shoulders, digital triggers, system, stick clicks
        if ((b6 and 0x01) != 0) buttons = buttons or XboxButtons.LB
        if ((b6 and 0x02) != 0) buttons = buttons or XboxButtons.RB
        val lt = if ((b6 and 0x04) != 0) 255 else 0
        val rt = if ((b6 and 0x08) != 0) 255 else 0
        if ((b6 and 0x10) != 0) buttons = buttons or XboxButtons.SELECT
        if ((b6 and 0x20) != 0) buttons = buttons or XboxButtons.START
        if ((b6 and 0x40) != 0) buttons = buttons or XboxButtons.THUMBL
        if ((b6 and 0x80) != 0) buttons = buttons or XboxButtons.THUMBR

        return XboxFrame(
            buttons = buttons,
            lx = lx,
            ly = ly,
            rx = rx,
            ry = ry,
            lt = lt,
            rt = rt,
            dpadX = dpadX,
            dpadY = dpadY,
        )
    }

    /** Formats bytes as lowercase space-separated hex (e.g. "7f 7f 00 7f 7f 0f 00 00"). */
    fun formatHex(report: ByteArray, length: Int = report.size): String {
        val count = length.coerceIn(0, report.size)
        val sb = StringBuilder(count * 3)
        for (i in 0 until count) {
            if (i > 0) sb.append(' ')
            val v = report[i].toInt() and 0xFF
            sb.append(HEX_CHARS[v ushr 4])
            sb.append(HEX_CHARS[v and 0x0F])
        }
        return sb.toString()
    }

    /**
     * Synthesizes a 40-byte SteamControllerState report (ID 0x45) so HomeScreen and
     * DebugScreen mirror DragonRise inputs without re-injecting through handleState().
     */
    fun toSteamPreviewReport(frame: XboxFrame, seq: Int): ByteArray {
        var steamButtons = 0
        val xb = frame.buttons
        if ((xb and XboxButtons.A) != 0)      steamButtons = steamButtons or 0x00000001
        if ((xb and XboxButtons.B) != 0)      steamButtons = steamButtons or 0x00000002
        if ((xb and XboxButtons.X) != 0)      steamButtons = steamButtons or 0x00000004
        if ((xb and XboxButtons.Y) != 0)      steamButtons = steamButtons or 0x00000008
        if ((xb and XboxButtons.THUMBR) != 0) steamButtons = steamButtons or 0x00000020
        if ((xb and XboxButtons.START) != 0)  steamButtons = steamButtons or 0x00000040
        if ((xb and XboxButtons.RB) != 0)     steamButtons = steamButtons or 0x00000200
        if (frame.dpadY > 0)                  steamButtons = steamButtons or 0x00000400 // DPAD_DOWN
        if (frame.dpadX > 0)                  steamButtons = steamButtons or 0x00000800 // DPAD_RIGHT
        if (frame.dpadX < 0)                  steamButtons = steamButtons or 0x00001000 // DPAD_LEFT
        if (frame.dpadY < 0)                  steamButtons = steamButtons or 0x00002000 // DPAD_UP
        if ((xb and XboxButtons.SELECT) != 0) steamButtons = steamButtons or 0x00004000
        if ((xb and XboxButtons.THUMBL) != 0) steamButtons = steamButtons or 0x00008000
        if ((xb and XboxButtons.MODE) != 0)   steamButtons = steamButtons or 0x00010000
        if ((xb and XboxButtons.LB) != 0)     steamButtons = steamButtons or 0x00080000
        if (frame.rt > 127)                   steamButtons = steamButtons or 0x00800000 // RT_FULL
        if (frame.lt > 127)                   steamButtons = steamButtons or 0x08000000 // LT_FULL

        val lt16 = frame.lt.coerceIn(0, 255) * 32767 / 255
        val rt16 = frame.rt.coerceIn(0, 255) * 32767 / 255
        val lx = frame.lx.coerceIn(-32768, 32767)
        val rx = frame.rx.coerceIn(-32768, 32767)
        // Mirror into Steam Y-up convention for DebugScreen display.
        val ly = if (frame.ly <= -32767) 32767 else -frame.ly
        val ry = if (frame.ry <= -32767) 32767 else -frame.ry

        val report = ByteArray(40)
        report[0] = 0x45
        report[1] = (seq and 0xFF).toByte()
        report[2] = (steamButtons and 0xFF).toByte()
        report[3] = ((steamButtons ushr 8) and 0xFF).toByte()
        report[4] = ((steamButtons ushr 16) and 0xFF).toByte()
        report[5] = ((steamButtons ushr 24) and 0xFF).toByte()
        report[6] = (lt16 and 0xFF).toByte()
        report[7] = ((lt16 ushr 8) and 0xFF).toByte()
        report[8] = (rt16 and 0xFF).toByte()
        report[9] = ((rt16 ushr 8) and 0xFF).toByte()
        report[10] = (lx and 0xFF).toByte()
        report[11] = ((lx ushr 8) and 0xFF).toByte()
        report[12] = (ly and 0xFF).toByte()
        report[13] = ((ly ushr 8) and 0xFF).toByte()
        report[14] = (rx and 0xFF).toByte()
        report[15] = ((rx ushr 8) and 0xFF).toByte()
        report[16] = (ry and 0xFF).toByte()
        report[17] = ((ry ushr 8) and 0xFF).toByte()
        return report
    }

    private const val HEX_CHARS = "0123456789abcdef"
}
