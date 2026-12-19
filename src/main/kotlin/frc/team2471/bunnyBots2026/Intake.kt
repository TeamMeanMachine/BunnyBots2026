package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.controls.DutyCycleOut
import com.ctre.phoenix6.hardware.CANrange
import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import kotlinx.coroutines.GlobalScope
import kotlinx.coroutines.launch
import org.littletonrobotics.junction.AutoLogOutput
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.hardware.ctre.applyConfiguration
import org.team2471.frc.lib.hardware.ctre.brakeMode
import org.team2471.frc.lib.hardware.ctre.currentLimits
import org.team2471.frc.lib.hardware.ctre.modifyConfiguration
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

    @get:AutoLogOutput(key = "Intake/hasPiece")
    val hasPiece: Boolean get() = pieceDistance < 0.28

    val hasPieceDebouncer = Debouncer(0.25, Debouncer.DebounceType.kRising)

    @get:AutoLogOutput(key = "Intake/hasPieceDebounced")
    val hasPieceDebounced get() = hasPieceDebouncer.calculate(hasPiece)

    @get:AutoLogOutput(key = "Intake/pieceDistance")
    val pieceDistance: Double get() = canRange.distance.valueAsDouble

    @get:AutoLogOutput(key = "Intake/motorCurrent")
    val motorCurrent: Double get() = rollerMotor.supplyCurrent.valueAsDouble
    @get:AutoLogOutput(key = "Intake/motorTemp")
    val motorTemp get() = rollerMotor.deviceTemp.valueAsDouble

    @get:AutoLogOutput(key = "Intake/fault_DeviceTemp")
    val fault_DeviceTemp: Boolean get() = rollerMotor.fault_DeviceTemp.value

    @get:AutoLogOutput(key = "Intake/highCurrent")
    var highCurrent = false

    init {
        rollerMotor.applyConfiguration {
            currentLimits(5.0, 20.0, 0.5)
//            statorCurrentLimit(30.0)
            brakeMode()
        }

        canRange.applyConfiguration {
            this.FovParams.apply {
                FOVRangeX = 7.0
                FOVRangeY = 7.0
            }
        }

        rollerMotor.configSim(DCMotor.getKrakenX44(1), 0.1)

        defaultCommand = defaultCmd()
    }

    fun setHighCurrent() {
        GlobalScope.launch {
            rollerMotor.modifyConfiguration {
                currentLimits(5.0, 20.0, 0.5)
            }
        }
        highCurrent = true
    }

    fun setNormalCurrent() {
//        GlobalScope.launch {
//            rollerMotor.modifyConfiguration {
//                currentLimits(2.0, 11.0, 0.5)
//            }
//        }
//        highCurrent = false
        setHighCurrent()
    }

    fun defaultCmd(): Command = runCommand(this) {
        when (currentState) {
            State.OFF -> {
                if (hasPiece) {
                    rollerSetpoint = 0.5
                } else {
                    rollerSetpoint = 0.0
                }
            }
            State.INTAKE -> {
                rollerSetpoint = 1.0
            }
            State.SPIT -> {
                rollerSetpoint = -0.5
            }
            State.FORCEOFF -> {
                rollerSetpoint = 0.0
            }
        }
    }

    enum class State {
        OFF,
        INTAKE,
        SPIT,
        FORCEOFF
    }
}