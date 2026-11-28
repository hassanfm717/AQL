package com.droneai.mission

import java.io.Serializable

data class TestStep(
    val action: String,
    val a: Double = 0.0,
    val b: Double = 0.0,
    val c: Double = 0.0,
    val d: Double = 0.0,
    val waitAfterS: Double = 1.0
) : Serializable {
    fun describe(): String = when (action) {
        "TAKEOFF" -> "إقلاع إلى %.1f م".format(a)
        "CLIMB" -> "تغيير الارتفاع إلى %.1f م".format(a)
        "HOVER" -> "تحليق ثابت %.1f ث".format(a)
        "MOVE" -> "تقدم للأمام %.0f م بسرعة %.1f م/ث".format(a, b)
        "GOTO" -> "ذهاب إلى %.5f, %.5f @ %.1fم، %.1f م/ث".format(a, b, c, d)
        "ROLL" -> "إزاحة Roll %+.0f لمدة %.1f ث".format(a, b)
        "PITCH" -> "إزاحة Pitch %+.0f لمدة %.1f ث".format(a, b)
        "YAW" -> "دوران Yaw %+.0f° بسرعة %.0f°/ث".format(a, b)
        "WAIT" -> "انتظار %.1f ث".format(a)
        "RTH" -> "عودة إلى Home بسرعة %.1f م/ث".format(if (b > 0.1) b else 0.0)
        "HOME_HERE" -> "اعتماد الموقع الحالي كـ Home"
        "LAND" -> "هبوط نهائي"
        else -> action
    }
}