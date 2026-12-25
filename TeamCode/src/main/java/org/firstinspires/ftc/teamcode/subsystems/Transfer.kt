package org.firstinspires.ftc.teamcode.subsystems

import club.bitflip.utils.hardware.MotorEx
import com.pedropathing.ivy.CommandBuilder
import com.pedropathing.ivy.commands.Commands.instant
import com.pedropathing.ivy.commands.Commands.waitMs
import com.pedropathing.ivy.groups.Groups.sequential
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.util.ElapsedTime
import org.firstinspires.ftc.robotcore.external.Telemetry

class Transfer(hardwareMap: HardwareMap, telemetry: Telemetry) : Subsystem(hardwareMap, telemetry) {

    enum class Mode(val power: Double) {
        OFF(0.0),
        ON(1.0),
    }

    private val motor = MotorEx("transfer").zeroed().float()

    var mode = Mode.OFF
        set(newMode) {
            field = newMode
            motor.power = newMode.power
        }

    override fun loop() {
        telemetry.addData("Transfer Mode", mode.name)
    }

    fun on() {
        mode = Mode.ON
    }

    fun off() {
        mode = Mode.OFF
    }

    fun toggle() {
        mode = if (mode == Mode.ON) {
            Mode.OFF
        } else {
            Mode.ON
        }
    }
}