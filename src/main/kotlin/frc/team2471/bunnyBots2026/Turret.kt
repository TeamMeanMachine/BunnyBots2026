package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage
import com.ctre.phoenix6.controls.MotionMagicVoltage
import com.ctre.phoenix6.hardware.CANdi
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.networktables.NetworkTableInstance
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.AutoLogOutput
import org.littletonrobotics.junction.Logger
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
import org.team2471.frc.lib.units.asRotations
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.rotations
import org.team2471.frc.lib.units.unWrap
import org.team2471.frc.lib.util.translation

object Turret: SubsystemBase("Turret") {
//    val ZERO_POSITION = 0.0.degrees

    val turretMotor = LoggedTalonFX(Talons.TURRET)
//    val zeroLimitSwitch = DigitalInput(DigitalSensors.TURRET_ZERO_SWITCH)
//    val zeroLimitSwitchPressed get() = false//zeroLimitSwitch.get()
    val turretCandi = CANdi(CANSensors.TURRET_CANDI)

    val LAMPREY_OFFSET = 0.9715.rotations

    val turretAngle = turretMotor.position.valueAsDouble.rotations

    @get:AutoLogOutput(key = "Turret/lampreyAngle")
    val lampreyAngle: Angle get() = turretCandi.pwM1Position.value - LAMPREY_OFFSET


    const val NORMAL_MOTION_MAGIC_VEL = 100.0
    const val NORMAL_MOTION_MAGIC_ACC = 15.0
    const val SLOW_MOTION_MAGIC_VEL = 5.0
    const val SLOW_MOTION_MAGIC_ACC = 0.5

    val motionMagicVel get() = if (Extendavator.elevatorUp) SLOW_MOTION_MAGIC_VEL else NORMAL_MOTION_MAGIC_VEL
    val motionMagicAcc get() = if (Extendavator.elevatorUp) SLOW_MOTION_MAGIC_ACC else NORMAL_MOTION_MAGIC_ACC

    @get:AutoLogOutput(key = "Turret/robotCentricSetpoint")
    var robotCentricSetpoint = 0.0.degrees
        set(value) {
            field = value.unWrap(turretMotor.position.value)
            turretMotor.setControl(DynamicMotionMagicVoltage(field.asRotations, motionMagicVel, motionMagicAcc))
        }

    @get:AutoLogOutput(key = "Turret/robotCentricPosition")
    val robotCentricPosition get() = turretMotor.position.value

    val fieldCentricPosition get() = robotCentricSetpoint.asRotation2d + Drive.heading
    val fieldCentricVelocity get() = turretMotor.velocity.value + Drive.gyroYawRate

    val error get() = turretMotor.closedLoopError.value.rotations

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
            motionMagic(NORMAL_MOTION_MAGIC_VEL, NORMAL_MOTION_MAGIC_ACC)

            brakeMode()
        }

        turretMotor.configSim(DCMotor.getKrakenX60(2), 0.01)

        zero()
    }

    override fun periodic() {
        if (Robot.isDisabled) {
            robotCentricSetpoint = robotCentricPosition
        }
        Logger.recordOutput("Turret/turretPose", Pose2d(Drive.localizer.pose.translation, fieldCentricPosition))
    }

    fun pointTowardsLimelightTarget(): Command = run {
        val hasTarget = NetworkTableInstance.getDefault().getTable("limelight-intake").getEntry("tv").getBoolean(false)
        if (hasTarget) {
            println("Has target")
            val tx = NetworkTableInstance.getDefault().getTable("limelight-intake").getEntry("tx").getDouble(0.0)
            goToFieldCentricAngle(Drive.heading.measure + Turret.turretAngle - tx.degrees)
        }
        else {
            println("No target")
            pointTowardDriveTranslation()
        }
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