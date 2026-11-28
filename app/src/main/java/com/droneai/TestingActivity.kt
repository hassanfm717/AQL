package com.droneai

import android.content.Intent
import android.os.Bundle
import android.widget.*
import androidx.appcompat.app.AppCompatActivity
import androidx.core.content.ContextCompat
import com.droneai.mission.TestStep
import kotlinx.coroutines.*

class TestingActivity : AppCompatActivity() {

    private val actions = listOf(
        "TAKEOFF", "CLIMB", "HOVER", "MOVE", "GOTO", "ROLL",
        "PITCH", "YAW", "WAIT", "RTH", "HOME_HERE", "LAND"
    )

    private lateinit var spinnerAction: Spinner
    private lateinit var etA: EditText
    private lateinit var etB: EditText
    private lateinit var etC: EditText
    private lateinit var etD: EditText
    private lateinit var etWait: EditText
    private lateinit var btnAdd: Button
    private lateinit var btnRemoveLast: Button
    private lateinit var btnClear: Button
    private lateinit var btnStart: Button
    private lateinit var btnAbort: Button
    private lateinit var lvSteps: ListView
    private lateinit var tvTestStatus: TextView
    private lateinit var tvTestLive: TextView

    private val steps = mutableListOf<TestStep>()
    private val scope = CoroutineScope(Dispatchers.Main + SupervisorJob())

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_testing)

        bindViews()

        spinnerAction.adapter = ArrayAdapter(this,
            android.R.layout.simple_spinner_dropdown_item, actions)

        btnAdd.setOnClickListener { addStep() }
        btnRemoveLast.setOnClickListener {
            if (steps.isNotEmpty()) { steps.removeAt(steps.size - 1); refresh() }
        }
        btnClear.setOnClickListener { steps.clear(); refresh() }
        btnStart.setOnClickListener { startTest() }
        btnAbort.setOnClickListener {
            startService(Intent(this, DroneService::class.java).apply { action = "TEST_STOP" })
        }

        refresh()
        startLiveUpdates()
    }

    private fun bindViews() {
        spinnerAction = findViewById(R.id.spinnerAction)
        etA = findViewById(R.id.etParamA)
        etB = findViewById(R.id.etParamB)
        etC = findViewById(R.id.etParamC)
        etD = findViewById(R.id.etParamD)
        etWait = findViewById(R.id.etWaitAfter)
        btnAdd = findViewById(R.id.btnAddStep)
        btnRemoveLast = findViewById(R.id.btnRemoveLast)
        btnClear = findViewById(R.id.btnClearSteps)
        btnStart = findViewById(R.id.btnStartTest)
        btnAbort = findViewById(R.id.btnAbortTest)
        lvSteps = findViewById(R.id.lvSteps)
        tvTestStatus = findViewById(R.id.tvTestStatus)
        tvTestLive = findViewById(R.id.tvTestLive)
        etWait.setText("1.0")
    }

    private fun addStep() {
        val action = actions[spinnerAction.selectedItemPosition]
        val defA = when (action) {
            "TAKEOFF" -> 10.0; "CLIMB" -> 15.0; "HOVER" -> 5.0
            "MOVE" -> 20.0; "ROLL" -> 200.0; "PITCH" -> 200.0
            "YAW" -> 90.0; "WAIT" -> 2.0; else -> 0.0
        }
        val defB = when (action) {
            "MOVE" -> 3.0; "RTH" -> 6.0
            "ROLL", "PITCH" -> 1.0; "YAW" -> 30.0; else -> 0.0
        }
        val step = TestStep(
            action = action,
            a = etA.text.toString().toDoubleOrNull() ?: defA,
            b = etB.text.toString().toDoubleOrNull() ?: defB,
            c = etC.text.toString().toDoubleOrNull() ?: 15.0,
            d = etD.text.toString().toDoubleOrNull() ?: 5.0,
            waitAfterS = etWait.text.toString().toDoubleOrNull() ?: 1.0
        )
        steps.add(step)
        refresh()
    }

    private fun refresh() {
        lvSteps.adapter = ArrayAdapter(this, android.R.layout.simple_list_item_1,
            steps.mapIndexed { i, s -> "${i + 1}. ${s.describe()} | انتظار بعده ${s.waitAfterS}ث" })
    }

    private fun startTest() {
        if (steps.isEmpty()) {
            Toast.makeText(this, "أضف خطوة واحدة على الأقل", Toast.LENGTH_SHORT).show()
            return
        }
        val i = Intent(this, DroneService::class.java).apply {
            action = "TEST_START"
            putExtra("steps", ArrayList(steps))
        }
        ContextCompat.startForegroundService(this, i)
        btnStart.isEnabled = false
        btnAbort.isEnabled = true
    }

    private fun startLiveUpdates() {
        scope.launch {
            while (isActive) {
                tvTestStatus.text = "الحالة: ${DroneService.status}"
                tvTestLive.text = "${DroneService.testStepInfo}\n" +
                        "State: ${DroneService.stateName}\n" +
                        "Alt: ${"%.1f".format(DroneService.currentAltM)}m | " +
                        "Dist Home: ${"%.0f".format(DroneService.distToHomeM)}m"
                delay(200)
            }
        }
    }

    override fun onDestroy() {
        scope.cancel()
        super.onDestroy()
    }
}