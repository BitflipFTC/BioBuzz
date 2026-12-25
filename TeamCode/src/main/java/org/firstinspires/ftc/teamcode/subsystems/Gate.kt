package org.firstinspires.ftc.teamcode.subsystems

import club.bitflip.utils.hardware.ServoEx
import com.qualcomm.robotcore.hardware.HardwareMap
import org.firstinspires.ftc.robotcore.external.Telemetry

class Gate(hardwareMap: HardwareMap, telemetry: Telemetry) : Subsystem(hardwareMap, telemetry) {

    enum class State(val position: Double) {
        OPEN(0.64),
        CLOSED(0.46)
    }

    private val servo: ServoEx = ServoEx("gate")
    var state = State.CLOSED
        set(newState) {
            field = newState
            servo.position = newState.position
        }

    init {
        servo.scaleRange(0.05, 0.95) // hardware tester 600-2400 whereas this is 500-2500
        close()
    }

    override fun loop() {
        telemetry.run {
            addData("Gate status", state.name)
        }
    }

    fun close() {
        state = State.CLOSED
    }

    fun open() {
        state = State.OPEN
    }

    fun toggle() {
        if (state == State.CLOSED) {
            open()
        } else {
            close()
        }
    }
}