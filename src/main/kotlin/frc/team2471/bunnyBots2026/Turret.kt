package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage
import com.ctre.phoenix6.hardware.CANdi
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue
import frc.team2471.bunnyBots2026.Extendavator.calculateVelocityForTime
import org.littletonrobotics.junction.AutoLogOutput
import org.littletonrobotics.junction.Logger
import org.team2471.frc.lib.commands.PeriodicMechanism
import org.team2471.frc.lib.commands.command
import org.team2471.frc.lib.commands.onExit
import org.team2471.frc.lib.commands.periodic
import org.team2471.frc.lib.hardware.ctre.applyConfiguration
import org.team2471.frc.lib.hardware.ctre.brakeMode
import org.team2471.frc.lib.hardware.ctre.currentLimits
import org.team2471.frc.lib.hardware.ctre.motionMagic
import org.team2471.frc.lib.hardware.ctre.p
import org.team2471.frc.lib.hardware.ctre.s
import org.team2471.frc.lib.hardware.ctre.sensorToMechanismRatio
import org.team2471.frc.lib.hardware.ctre.statorCurrentLimit
import org.team2471.frc.lib.hardware.loggedMotors.LoggedTalonFX
import org.team2471.frc.lib.math.angleTo
import org.team2471.frc.lib.math.translation
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asDegrees
import org.team2471.frc.lib.units.asRotation2d
import org.team2471.frc.lib.units.asRotations
import org.team2471.frc.lib.units.asRotationsPerSecond
import org.team2471.frc.lib.units.asRotationsPerSecondSquared
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.degreesPerSecond
import org.team2471.frc.lib.units.rotations
import org.team2471.frc.lib.units.rotationsPerSecond
import org.team2471.frc.lib.units.rotationsPerSecondSquared
import org.team2471.frc.lib.units.unWrap
import org.team2471.frc.lib.units.wrap
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.system.DCMotor
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.AngularAcceleration
import org.wpilib.units.measure.AngularVelocity
import org.wpilib.units.measure.Time
import kotlin.jvm.optionals.getOrNull

object Turret: PeriodicMechanism {
//    val ZERO_POSITION = 0.0.degrees

    val turretMotor = LoggedTalonFX(Talons.TURRET.id, Talons.TURRET.bus)
//    val zeroLimitSwitch = DigitalInput(DigitalSensors.TURRET_ZERO_SWITCH)
//    val zeroLimitSwitchPressed get() = false//zeroLimitSwitch.get()
    val turretCandi = CANdi(CANSensors.TURRET_CANDI.id, CANSensors.TURRET_CANDI.bus)

    val LAMPREY_OFFSET = -0.0355.rotations

    @get:AutoLogOutput(key = "Turret/rawLampreyAngle")
    val rawLampreyAngle get() = turretCandi.pwM1Position.value

    @get:AutoLogOutput(key = "Turret/lampreyAngle")
    val lampreyAngle: Angle get() = rawLampreyAngle - LAMPREY_OFFSET


    const val MOTION_MAGIC_VEL = 100.0
    const val MOTION_MAGIC_ACC = 15.0

    @get:AutoLogOutput(key = "Turret/robotCentricSetpoint")
    var robotCentricSetpoint = 0.0.degrees
        private set

    fun setRobotCentricSetpoint(value: Angle, velocity: AngularVelocity = MOTION_MAGIC_VEL.rotationsPerSecond, acceleration: AngularAcceleration = MOTION_MAGIC_ACC.rotationsPerSecondSquared) {
        val angle = value.unWrap(turretMotor.position.value)
        turretMotor.setControl(DynamicMotionMagicVoltage(angle.asRotations, velocity.asRotationsPerSecond, acceleration.asRotationsPerSecondSquared))
        robotCentricSetpoint = angle
    }

    @get:AutoLogOutput(key = "Turret/robotCentricPosition")
    val robotCentricPosition get() = turretMotor.position.value
    val robotCentricVelocity get() = turretMotor.velocity.value

    @get:AutoLogOutput(key = "Turret/fieldCentricPosition")
    val fieldCentricPosition get() = robotCentricPosition.asRotation2d + Drive.heading
    val fieldCentricVelocity get() = robotCentricVelocity + Drive.gyroYawRate

    @get:AutoLogOutput(key = "Turret/error")
    val error get() = robotCentricSetpoint - robotCentricPosition

    @get:AutoLogOutput(key = "Turret/atSetpoint")
    val atSetpoint get() = error.absoluteValue() < 3.0.degrees && fieldCentricVelocity.absoluteValue() < 15.0.degreesPerSecond

    val closest90: Angle
        get() {
            return findClosest90(robotCentricSetpoint)
        }

    val closest45: Angle
        get() {
            val splitTurretPosition = robotCentricPosition + (45.0.degrees / 2.0)
            return (splitTurretPosition.asDegrees - splitTurretPosition.asDegrees.mod(45.0)).degrees
        }

    fun setFieldCentricSetpoint(angle: Angle) {
        setRobotCentricSetpoint((angle - Drive.heading.measure).wrap())
    }

    fun goToRobotCentricAngleWithTime(angle: Angle, time: Time) {
        val diff = angle - robotCentricPosition
        val turretVelocity = calculateVelocityForTime(diff.asRotations, time, MOTION_MAGIC_ACC).rotationsPerSecond

        setRobotCentricSetpoint(angle, turretVelocity, MOTION_MAGIC_ACC.rotationsPerSecondSquared)
    }

    init {
        turretMotor.applyConfiguration {
            currentLimits(30.0, 40.0, 1.0)

            p(45.0)
            s(0.2, StaticFeedforwardSignValue.UseVelocitySign)
            statorCurrentLimit(60.0)
            sensorToMechanismRatio(37.0)
            motionMagic(MOTION_MAGIC_VEL, MOTION_MAGIC_ACC)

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

    fun pointTowardsTower(towerSupplier: () -> FieldManager.Tower) = command("pointTowardsTower") {
        periodic {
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
        }
    }.onExit { Vision.setPipelinesCycle() }

    fun pointTowardDriveTranslation() {
        val joystickTranslation = Drive.getChassisVelocitiesFromJoystick().translation
        val angle = joystickTranslation.angle.getOrNull()
        if (joystickTranslation.norm > 0.05 && angle != null) {
            setFieldCentricSetpoint(angle.measure)
        }
    }

    fun zero() {
        turretMotor.setPosition(lampreyAngle)
    }

    fun findClosest90(angle: Angle): Angle {
        val splitAngle = angle + 45.0.degrees
        return (splitAngle.asDegrees - splitAngle.asDegrees.mod(90.0)).degrees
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