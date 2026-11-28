package com.droneai.msp

object MSP {
    // أوامر MSP (متوافقة مع Betaflight v1/v2)
    const val API_VERSION = 1
    const val FC_VARIANT = 2
    const val STATUS = 101
    const val RAW_IMU = 102
    const val RC = 105
    const val ATTITUDE = 108
    const val ALTITUDE = 109
    const val ANALOG = 110
    const val SET_RAW_RC = 200
    const val SET_RAW_GPS = 201

    /** crc8_dvb_s2 — checksum إطار MSP v2 */
    fun crc8DvbS2(data: ByteArray, from: Int, to: Int, seed: Int = 0xD5): Int {
        var crc = seed
        for (i in from until to) {
            crc = crc xor (data[i].toInt() and 0xFF)
            repeat(8) {
                crc = if (crc and 0x80 != 0) ((crc shl 1) xor 0xD5) else (crc shl 1)
                crc = crc and 0xFF
            }
        }
        return crc
    }

    /**
     * إطار MSP v2: $ X < | flags(1) | cmd(2 LE) | len(2 LE) | payload | crc8_dvb_s2
     */
    fun buildFrameV2(cmd: Int, payload: ByteArray = ByteArray(0)): ByteArray {
        val size = payload.size
        val frame = ByteArray(9 + size)
        frame[0] = '$'.code.toByte()
        frame[1] = 'X'.code.toByte()
        frame[2] = '<'.code.toByte()
        frame[3] = 0 // flags
        frame[4] = (cmd and 0xFF).toByte()
        frame[5] = ((cmd shr 8) and 0xFF).toByte()
        frame[6] = (size and 0xFF).toByte()
        frame[7] = ((size shr 8) and 0xFF).toByte()
        payload.copyInto(frame, 8)
        frame[8 + size] = crc8DvbS2(frame, 3, 8 + size).toByte()
        return frame
    }
}