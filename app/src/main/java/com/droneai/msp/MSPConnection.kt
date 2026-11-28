package com.droneai.msp

import android.content.Context
import android.hardware.usb.UsbManager
import android.util.Log
import com.hoho.android.usbserial.driver.UsbSerialPort
import com.hoho.android.usbserial.driver.UsbSerialProber
import kotlinx.coroutines.*
import java.nio.ByteBuffer
import java.nio.ByteOrder

class MSPConnection(private val context: Context) {

    private var port: UsbSerialPort? = null
    private var readerJob: Job? = null
    private val scope = CoroutineScope(Dispatchers.IO + SupervisorJob())

    // آخر قراءات
    @Volatile var rollDeg = 0f
    @Volatile var pitchDeg = 0f
    @Volatile var yawDeg = 0f
    @Volatile var altitudeCm = 0
    @Volatile var batteryV = 0f
    @Volatile var batteryMah = 0
    @Volatile var currentA = 0f
    @Volatile var connected = false

    // RAW_IMU بوحدات m/s²
    @Volatile var imuAccX = 0f
    @Volatile var imuAccY = 0f
    @Volatile var imuAccZ = 0f

    fun connect(): Boolean {
        val usbManager = context.getSystemService(Context.USB_SERVICE) as UsbManager
        val drivers = UsbSerialProber.getDefaultProber().findAllDrivers(usbManager)
        if (drivers.isEmpty()) {
            Log.e("MSP", "No USB device")
            return false
        }
        val driver = drivers[0]
        val connection = usbManager.openDevice(driver.device) ?: return false
        port = driver.ports[0]
        return try {
            port?.open(connection)
            port?.setParameters(115200, 8, UsbSerialPort.STOPBITS_1, UsbSerialPort.PARITY_NONE)
            port?.dtr = true
            port?.rts = true
            connected = true
            startReader()
            Log.i("MSP", "Connected")
            true
        } catch (e: Exception) {
            Log.e("MSP", "Open failed: ${e.message}")
            false
        }
    }

    private fun startReader() {
        readerJob?.cancel()
        readerJob = scope.launch {
            val buffer = ByteArray(512)
            while (isActive && connected) {
                try {
                    val n = port?.read(buffer, 100) ?: 0
                    if (n > 0) parseIncoming(buffer.copyOf(n))
                } catch (e: Exception) {
                    Log.e("MSP", "Read: ${e.message}")
                    connected = false
                }
            }
        }
    }

    private fun parseIncoming(data: ByteArray) {
        var i = 0
        while (i < data.size - 5) {
            if (data[i] == '$'.code.toByte() && data[i + 1] == 'X'.code.toByte()) {
                // MSP v2: $ X > ! flags(1) cmd(2) len(2) payload crc
                if (i + 9 > data.size) break
                val size = (data[i + 6].toInt() and 0xFF) or ((data[i + 7].toInt() and 0xFF) shl 8)
                if (i + 9 + size > data.size) break
                val cmd = (data[i + 4].toInt() and 0xFF) or ((data[i + 5].toInt() and 0xFF) shl 8)
                val payload = data.copyOfRange(i + 8, i + 8 + size)
                val expected = MSP.crc8DvbS2(data, i + 3, i + 8 + size)
                if ((data[i + 8 + size].toInt() and 0xFF) == expected) {
                    handleMessage(cmd, payload)
                }
                i += 9 + size
            } else if (data[i] == '$'.code.toByte() && data[i + 1] == 'M'.code.toByte()) {
                // MSP v1 توافق
                if (i + 5 > data.size) break
                val size = data[i + 3].toInt() and 0xFF
                if (i + 6 + size > data.size) break
                val cmd = data[i + 4].toInt() and 0xFF
                handleMessage(cmd, data.copyOfRange(i + 5, i + 5 + size))
                i += 6 + size
            } else i++
        }
    }

    private fun handleMessage(cmd: Int, payload: ByteArray) {
        val buf = ByteBuffer.wrap(payload).order(ByteOrder.LITTLE_ENDIAN)
        when (cmd) {
            MSP.ATTITUDE -> if (payload.size >= 6) {
                rollDeg = buf.short / 10f
                pitchDeg = buf.short / 10f
                yawDeg = buf.short / 10f
            }
            MSP.ALTITUDE -> if (payload.size >= 4) {
                altitudeCm = buf.int
            }
            MSP.ANALOG -> if (payload.size >= 7) {
                batteryV = (payload[0].toInt() and 0xFF) / 10f
                batteryMah = buf.short.toInt() and 0xFFFF
                buf.short // rssi
                currentA = buf.short / 100f
            }
            MSP.RAW_IMU -> if (payload.size >= 6) {
                // Betaflight: 1G = 512 (على F7/H7 حسب acc_1G)
                imuAccX = buf.short / 512f * 9.81f
                imuAccY = buf.short / 512f * 9.81f
                imuAccZ = buf.short / 512f * 9.81f
            }
        }
    }

    fun send(cmd: Int, payload: ByteArray = ByteArray(0)) {
        scope.launch {
            try {
                port?.write(MSP.buildFrameV2(cmd, payload), 100)
            } catch (e: Exception) {
                Log.e("MSP", "Write: ${e.message}")
            }
        }
    }

    /** ترتيب القنوات AETR: Roll, Pitch, Yaw, Throttle, AUX1..4 */
    fun setRC(
        roll: Int, pitch: Int, yaw: Int, throttle: Int,
        aux1: Int = 1000, aux2: Int = 1000, aux3: Int = 1000, aux4: Int = 1000
    ) {
        val buf = ByteBuffer.allocate(16).order(ByteOrder.LITTLE_ENDIAN)
        buf.putShort(roll.coerceIn(1000, 2000).toShort())
        buf.putShort(pitch.coerceIn(1000, 2000).toShort())
        buf.putShort(yaw.coerceIn(1000, 2000).toShort())
        buf.putShort(throttle.coerceIn(1000, 2000).toShort())
        buf.putShort(aux1.coerceIn(1000, 2000).toShort())
        buf.putShort(aux2.coerceIn(1000, 2000).toShort())
        buf.putShort(aux3.coerceIn(1000, 2000).toShort())
        buf.putShort(aux4.coerceIn(1000, 2000).toShort())
        send(MSP.SET_RAW_RC, buf.array())
    }

    /** MSP_SET_RAW_GPS v1: fix(1) sats(1) lat(4) lon(4) alt_m(2) speed_cms(2) course_10deg(2) */
    fun sendGps(
        lat: Double, lon: Double, altM: Double,
        speedMs: Double, courseDeg: Double, sats: Int
    ) {
        val buf = ByteBuffer.allocate(16).order(ByteOrder.LITTLE_ENDIAN)
        buf.put(3) // 3D fix
        buf.put(sats.coerceIn(0, 255).toByte())
        buf.putInt((lat * 1e7).toInt())
        buf.putInt((lon * 1e7).toInt())
        buf.putShort(altM.coerceIn(0.0, 60000.0).toInt().toShort())
        buf.putShort((speedMs * 100).toInt().coerceIn(0, 32000).toShort())
        buf.putShort((courseDeg.coerceIn(0.0, 359.9) * 10).toInt().toShort())
        send(MSP.SET_RAW_GPS, buf.array())
    }

    fun requestAttitude() = send(MSP.ATTITUDE)
    fun requestAltitude() = send(MSP.ALTITUDE)
    fun requestAnalog() = send(MSP.ANALOG)
    fun requestRawImu() = send(MSP.RAW_IMU)

    fun disconnect() {
        connected = false
        readerJob?.cancel()
        try { port?.close() } catch (_: Exception) {}
        port = null
    }
}