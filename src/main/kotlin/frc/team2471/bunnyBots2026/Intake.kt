package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.controls.DutyCycleOut
import com.ctre.phoenix6.hardware.CANrange
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.AutoLogOutput
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.hardware.ctre.applyConfiguration
import org.team2471.frc.lib.hardware.ctre.brakeMode
import org.team2471.frc.lib.hardware.ctre.currentLimits
import org.team2471.frc.lib.hardware.ctre.statorCurrentLimit
import org.team2471.frc.lib.hardware.loggedMotors.LoggedTalonFX

object Intake: SubsystemBase("Intake") {

    val rollerMotor = LoggedTalonFX(Talons.INTAKE_ROLLER, CANivores.ELEVATOR_CAN)
    val canRange = CANrange(CANSensors.INTAKE_CANRANGE, CANivores.ELEVATOR_CAN)

    @get:AutoLogOutput(key = "Intake/rollerSetpoint")
    var rollerSetpoint = 0.0
        set(value) {
            rollerMotor.setControl(DutyCycleOut(value))
            field = value
        }

    @get:AutoLogOutput(key = "Intake/currentState")
    var currentState = State.OFF

    init {
        rollerMotor.applyConfiguration {
            currentLimits(1.0, 30.0, 1.0)
            statorCurrentLimit(30.0)
            brakeMode()
        }

        rollerMotor.configSim(DCMotor.getKrakenX44(1), 0.1)

        defaultCommand = defaultCmd()
    }

    fun defaultCmd(): Command = runCommand(this) {
        when (currentState) {
            State.OFF -> {
                rollerSetpoint = 0.0
            }
            State.INTAKE -> {
                rollerSetpoint = 1.0
            }
            State.HOLDING -> {
                rollerSetpoint = 0.2
            }
            State.SPIT -> {
                rollerSetpoint = -0.5
            }
        }
    }

    enum class State {
        OFF,
        INTAKE,
        HOLDING,
        SPIT
    }
}