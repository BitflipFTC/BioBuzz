package org.firstinspires.ftc.teamcode.subsystems

import club.bitflip.utils.hardware.MotorEx
import com.pedropathing.ivy.CommandBuilder
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.Telemetry

class Intake(hardwareMap: HardwareMap, telemetry: Telemetry) : Subsystem(hardwareMap, telemetry) {

    enum class Mode(val power: Double) {
        OFF(0.0),
        ON(1.0),
        REVERSED(-0.5)
    }

    private val motor = MotorEx("intake").zeroed().float()

    private val currentTimer = ElapsedTime()

    var reversed = false
    var mode = Mode.OFF
        set(newMode) {
            field = newMode
            motor.power = newMode.power
        }

    init {
        motor.setCurrentAlert(4.5)
        currentTimer.reset()
    }

    var isOverCurrent = false

    override fun loop() {
        if (mode == Mode.ON) {
            if (reversed) mode = Mode.REVERSED
        }

        if (!isOverCurrent && motor.isOverCurrent() && mode == Mode.ON) {
            isOverCurrent = true
            currentTimer.reset()
        }

        if (isOverCurrent && currentTimer.milliseconds() > 150 && motor.getCurrent() >= 4.2 && mode == Mode.ON) {
            isOverCurrent = false;
            mode = Mode.OFF
        } else if (isOverCurrent && currentTimer.milliseconds() > 200 && motor.getCurrent() < 4.0) {
            isOverCurrent = false
        }

        telemetry.addData("Intake Mode", mode.name)
        telemetry.addData("Intake current", motor.getCurrent())
    }

    fun on() {
        mode = Mode.ON
    }

    fun off() {
        mode = Mode.OFF
    }

    fun toggle() {
        mode = if (mode == Mode.OFF) {
            Mode.ON
        } else {
            Mode.OFF
        }
    }
}