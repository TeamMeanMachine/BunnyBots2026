package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.controls.DutyCycleOut
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.controls.NeutralOut
import com.ctre.phoenix6.controls.PositionVoltage
import com.ctre.phoenix6.hardware.CANdi
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.wpilibj.DigitalInput
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.AutoLogOutput
import org.littletonrobotics.junction.Logger
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.control.commands.printlnCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.control.commands.waitUntilCommand
import org.team2471.frc.lib.hardware.ctre.addFollower
import org.team2471.frc.lib.hardware.ctre.applyConfiguration
import org.team2471.frc.lib.hardware.ctre.brakeMode
import org.team2471.frc.lib.hardware.ctre.currentLimits
import org.team2471.frc.lib.hardware.ctre.motionMagic
import org.team2471.frc.lib.hardware.ctre.p
import org.team2471.frc.lib.hardware.ctre.s
import org.team2471.frc.lib.hardware.ctre.sensorToMechanismRatio
import org.team2471.frc.lib.hardware.ctre.statorCurrentLimit
import org.team2471.frc.lib.hardware.loggedMotors.LoggedTalonFX
import org.team2471.frc.lib.units.asRotation2d
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.rotations
import org.team2471.frc.lib.units.unWrap
import org.team2471.frc.lib.util.isSim
import org.team2471.frc.lib.util.translation

object Turret: SubsystemBase("Turret") {
    val ZERO_POSITION = 0.0.degrees

    val turretMotor = LoggedTalonFX(Talons.TURRET)
//    val zeroLimitSwitch = DigitalInput(DigitalSensors.TURRET_ZERO_SWITCH)
//    val zeroLimitSwitchPressed get() = false//zeroLimitSwitch.get()
    val turretCandi = CANdi(CANSensors.TURRET_CANDI)

    val LAMPREY_OFFSET = 0.9715.rotations

    @get:AutoLogOutput(key = "Turret/lampreyAngle")
    val lampreyAngle: Angle get() = turretCandi.pwM1Position.value - LAMPREY_OFFSET

    @get:AutoLogOutput(key = "Turret/robotCentricSetpoint")
    var robotCentricSetpoint = 0.0.degrees
        set(value) {
            field = value.unWrap(turretMotor.position.value)
            turretMotor.setControl(MotionMagicVoltage(field))
        }

    @get:AutoLogOutput(key = "Turret/robotCentricPosition")
    val robotCentricPosition get() = turretMotor.position.value

    fun goToFieldCentricAngle(angle: Angle) {
        robotCentricSetpoint = (angle - Drive.heading.measure)
    }


    init {
        turretMotor.applyConfiguration {
            currentLimits(30.0, 40.0, 1.0)

            p(25.0)
            s(0.2, StaticFeedforwardSignValue.UseVelocitySign)
            statorCurrentLimit(60.0)
            sensorToMechanismRatio(37.0)
            motionMagic(100.0, 15.0)

            brakeMode()
        }

        turretMotor.configSim(DCMotor.getKrakenX60(2), 0.01)

        zero()
    }

    override fun periodic() {
        if (Robot.isDisabled) {
            robotCentricSetpoint = robotCentricPosition
        }
        Logger.recordOutput("Turret/turretPose", Pose2d(Drive.localizer.pose.translation, robotCentricSetpoint.asRotation2d + Drive.heading))
    }

    fun pointTowardDriveTranslation(): Command = run {
        val joystickTranslation = Drive.getChassisSpeedsFromJoystick().translation
        if (joystickTranslation.norm > 0.05) {
            goToFieldCentricAngle(joystickTranslation.angle.measure)
        }
    }

    fun zero() {
        turretMotor.setPosition(lampreyAngle)
    }

//    fun zeroWithButton(): Command {
//        return sequenceCommand(
//            printlnCommand("Zeroing turret"),
//            runOnceCommand { turretMotor.setControl(DutyCycleOut(-0.1)) },
//            waitUntilCommand { zeroLimitSwitchPressed || isSim },
//            waitUntilCommand { !zeroLimitSwitchPressed || isSim },
//            runOnceCommand { turretMotor.setControl(DutyCycleOut(0.02)) },
//            waitUntilCommand { zeroLimitSwitchPressed || isSim }
//        ).finallyRun {
//            turretMotor.setPosition(ZERO_POSITION)
//            turretMotor.setControl(NeutralOut())
//            println("Zeroed turret")
//        }.apply {
//            addRequirements(Turret)
//        }//.withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming)
//    }

}