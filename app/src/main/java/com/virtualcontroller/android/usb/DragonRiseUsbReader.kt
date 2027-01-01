package com.virtualcontroller.android.usb

import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.os.SystemClock
import android.util.Log
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.yield

/**
 * Reads raw 8-byte HID interrupt reports from a DragonRise 0079:0006 USB device
 * after UsbConnectionManager has detached the kernel hid-dr driver via claimInterface(intf, true).
 */
class DragonRiseUsbReader(
    private val connection: UsbDeviceConnection,
    private val endpoint: UsbEndpoint,
    private val onFrame: (DragonRiseHidParser.XboxFrame, ByteArray) -> Unit,
) {
    companion object {
        private const val TAG = "DragonRiseUsb"
        private const val READ_TIMEOUT_MS = 100
        private const val HEX_LOG_MIN_INTERVAL_MS = 50L
    }

    private var job: Job? = null

    fun start(scope: CoroutineScope) {
        stop()
        job = scope.launch(Dispatchers.IO) {
            val packetSize = maxOf(endpoint.maxPacketSize, DragonRiseHidParser.REPORT_LEN)
            val buf = ByteArray(packetSize)
            val lastBytes = ByteArray(DragonRiseHidParser.REPORT_LEN)
            var hasLastBytes = false
            var lastHexLogAt = 0L
            var lastFrame: DragonRiseHidParser.XboxFrame? = null
            var totalPackets = 0L

            Log.i(
                TAG,
                "Read loop started on endpoint 0x${endpoint.address.toString(16)} " +
                    "(type=${endpoint.type}, maxPkt=${endpoint.maxPacketSize}, bufSize=$packetSize)",
            )

            try {
                while (isActive) {
                    val len = connection.bulkTransfer(endpoint, buf, buf.size, READ_TIMEOUT_MS)
                    if (len <= 0) {
                        yield()
                        continue
                    }

                    totalPackets++
                    val dumpLen = minOf(len, DragonRiseHidParser.REPORT_LEN)
                    var bytesChanged = !hasLastBytes
                    if (!bytesChanged) {
                        for (i in 0 until dumpLen) {
                            if (buf[i] != lastBytes[i]) {
                                bytesChanged = true
                                break
                            }
                        }
                    }

                    if (bytesChanged) {
                        val now = SystemClock.uptimeMillis()
                        val buttonByteChanged = !hasLastBytes ||
                            (dumpLen >= 6 && buf[5] != lastBytes[5]) ||
                            (dumpLen >= 7 && buf[6] != lastBytes[6])
                        if (buttonByteChanged || (now - lastHexLogAt) >= HEX_LOG_MIN_INTERVAL_MS) {
                            Log.i(TAG, "pkt#$totalPackets len=$len: ${DragonRiseHidParser.formatHex(buf, dumpLen)}")
                            lastHexLogAt = now
                        }
                        for (i in 0 until dumpLen) lastBytes[i] = buf[i]
                        hasLastBytes = true
                    }

                    val frame = DragonRiseHidParser.parse(buf, len) ?: continue
                    if (frame != lastFrame) {
                        lastFrame = frame
                        onFrame(frame, buf.copyOf(len))
                    }
                }
            } finally {
                // Release any held buttons/sticks when stopping or unplugging.
                if (lastFrame != null && lastFrame != DragonRiseHidParser.NEUTRAL) {
                    onFrame(DragonRiseHidParser.NEUTRAL, ByteArray(DragonRiseHidParser.REPORT_LEN))
                }
                Log.i(TAG, "Read loop stopped after $totalPackets packets")
            }
        }
    }

    fun stop() {
        job?.cancel()
        job = null
    }
}
