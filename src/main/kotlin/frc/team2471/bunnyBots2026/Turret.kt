package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage
import com.ctre.phoenix6.hardware.CANdi
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue
import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.AngularAcceleration
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Time
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.team2471.bunnyBots2026.Extendavator.calculateVelocityForTime
import org.littletonrobotics.junction.AutoLogOutput
import org.littletonrobotics.junction.Logger
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.hardware.ctre.applyConfiguration
import org.team2471.frc.lib.hardware.ctre.brakeMode
import org.team2471.frc.lib.hardware.ctre.currentLimits
import org.team2471.frc.lib.hardware.ctre.motionMagic
import org.team2471.frc.lib.hardware.ctre.p
import org.team2471.frc.lib.hardware.ctre.s
import org.team2471.frc.lib.hardware.ctre.sensorToMechanismRatio
import org.team2471.frc.lib.hardware.ctre.statorCurrentLimit
import org.team2471.frc.lib.hardware.loggedMotors.LoggedTalonFX
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asDegrees
import org.team2471.frc.lib.units.asRotation2d
import org.team2471.frc.lib.units.asRotations
import org.team2471.frc.lib.units.asRotationsPerSecond
import org.team2471.frc.lib.units.asRotationsPerSecondPerSecond
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.rotations
import org.team2471.frc.lib.units.rotationsPerSecond
import org.team2471.frc.lib.units.rotationsPerSecondPerSecond
import org.team2471.frc.lib.units.unWrap
import org.team2471.frc.lib.util.angleTo
import org.team2471.frc.lib.util.translation

object Turret: SubsystemBase("Turret") {
//    val ZERO_POSITION = 0.0.degrees

    val turretMotor = LoggedTalonFX(Talons.TURRET)
//    val zeroLimitSwitch = DigitalInput(DigitalSensors.TURRET_ZERO_SWITCH)
//    val zeroLimitSwitchPressed get() = false//zeroLimitSwitch.get()
    val turretCandi = CANdi(CANSensors.TURRET_CANDI)

    val LAMPREY_OFFSET = 0.9715.rotations

    @get:AutoLogOutput(key = "Turret/lampreyAngle")
    val lampreyAngle: Angle get() = turretCandi.pwM1Position.value - LAMPREY_OFFSET


    const val NORMAL_MOTION_MAGIC_VEL = 100.0
    const val NORMAL_MOTION_MAGIC_ACC = 15.0
    const val SLOW_MOTION_MAGIC_VEL = 5.0
    const val SLOW_MOTION_MAGIC_ACC = 1.0

    val motionMagicVel get() = if (Extendavator.elevatorUp) SLOW_MOTION_MAGIC_VEL else NORMAL_MOTION_MAGIC_VEL
    val motionMagicAcc get() = if (Extendavator.elevatorUp) SLOW_MOTION_MAGIC_ACC else NORMAL_MOTION_MAGIC_ACC

    @get:AutoLogOutput(key = "Turret/robotCentricSetpoint")
    var robotCentricSetpoint = 0.0.degrees
        private set

    fun setRobotCentricSetpoint(value: Angle, velocity: AngularVelocity = motionMagicVel.rotationsPerSecond, acceleration: AngularAcceleration = motionMagicAcc.rotationsPerSecondPerSecond) {
        val angle = value.unWrap(turretMotor.position.value)
        turretMotor.setControl(DynamicMotionMagicVoltage(angle.asRotations, velocity.asRotationsPerSecond, acceleration.asRotationsPerSecondPerSecond))
        robotCentricSetpoint = angle
    }

    @get:AutoLogOutput(key = "Turret/robotCentricPosition")
    val robotCentricPosition get() = turretMotor.position.value
    val robotCentricVelocity get() = turretMotor.velocity.value

    val fieldCentricPosition get() = robotCentricPosition.asRotation2d + Drive.heading
    val fieldCentricVelocity get() = robotCentricVelocity + Drive.gyroYawRate

    @get:AutoLogOutput(key = "Turret/error")
    val error get() = robotCentricSetpoint - robotCentricPosition

    @get:AutoLogOutput(key = "Turret/atSetpoint")
    val atSetpoint get() = error.absoluteValue() < 3.0.degrees

    val closest90: Angle
        get() {
            val splitTurretPosition = robotCentricPosition + 45.0.degrees
            return (splitTurretPosition.asDegrees - splitTurretPosition.asDegrees.mod(90.0)).degrees
        }

    val closest45: Angle
        get() {
            val splitTurretPosition = robotCentricPosition + (45.0.degrees / 2.0)
            return (splitTurretPosition.asDegrees - splitTurretPosition.asDegrees.mod(45.0)).degrees
        }

    fun setFieldCentricSetpoint(angle: Angle) {
        setRobotCentricSetpoint(angle - Drive.heading.measure)
    }

    fun goToRobotCentricAngleWithTime(angle: Angle, time: Time) {
        val diff = angle - robotCentricPosition
        val turretVelocity = calculateVelocityForTime(diff.asRotations, time, motionMagicAcc).rotationsPerSecond

        setRobotCentricSetpoint(angle, turretVelocity, motionMagicAcc.rotationsPerSecondPerSecond)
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
            setRobotCentricSetpoint(robotCentricPosition)
        }
        Logger.recordOutput("Turret/turretPose", Pose2d(Drive.localizer.pose.translation, fieldCentricPosition))
    }

    fun pointTowardsTower(towerSupplier: () -> FieldManager.Tower) = run {
        val aprilTagAngle = Drive.localizer.pose.translation.angleTo(towerSupplier().pose)
        var limelightAngle: Angle? = null
        if (Drive.useLimelights) {
            if (Vision.seesConeDebounced) {
                Vision.setPipelinesStereo()
                val angle: Angle? = Vision.averageYawToTarget
                if (angle != null) {
                    println("Has target")
                    limelightAngle = robotCentricPosition + angle + Drive.heading.measure
                }
            } else {
                println("No target")
                Vision.setPipelinesCycle()
            }
        }

        if (limelightAngle != null && (!Drive.useAprilTags || Drive.allCamerasDisconnected || (limelightAngle - aprilTagAngle).absoluteValue() < 10.0.degrees)) {
            // Looking at selected tower
            setFieldCentricSetpoint(limelightAngle)
        } else if (!Drive.allCamerasDisconnected && Drive.useAprilTags) {
            setFieldCentricSetpoint(aprilTagAngle)
        } else {
            pointTowardDriveTranslation()
        }
    }.finallyRun { Vision.setPipelinesCycle() }

    fun pointTowardDriveTranslation() {
        val joystickTranslation = Drive.getChassisSpeedsFromJoystick().translation
        if (joystickTranslation.norm > 0.05) {
            setFieldCentricSetpoint(joystickTranslation.angle.measure)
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