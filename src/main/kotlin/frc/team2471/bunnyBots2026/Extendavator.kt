package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.controls.DutyCycleOut
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage
import com.ctre.phoenix6.controls.VoltageOut
import com.ctre.phoenix6.hardware.CANcoder
import com.ctre.phoenix6.hardware.TalonFXS
import com.ctre.phoenix6.signals.GravityTypeValue
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.networktables.NetworkTableInstance
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.AngularAcceleration
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.LinearAcceleration
import edu.wpi.first.units.measure.LinearVelocity
import edu.wpi.first.units.measure.Time
import edu.wpi.first.wpilibj.Timer
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.AutoLogOutput
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.control.commands.onlyRunWhileFalse
import org.team2471.frc.lib.control.commands.parallelCommand
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.hardware.ctre.addFollower
import org.team2471.frc.lib.hardware.ctre.applyConfiguration
import org.team2471.frc.lib.hardware.ctre.currentLimits
import org.team2471.frc.lib.hardware.ctre.g
import org.team2471.frc.lib.hardware.ctre.inverted
import org.team2471.frc.lib.hardware.ctre.motionMagic
import org.team2471.frc.lib.hardware.ctre.p
import org.team2471.frc.lib.hardware.ctre.sensorToMechanismRatio
import org.team2471.frc.lib.hardware.loggedMotors.LoggedTalonFX
import org.team2471.frc.lib.math.square
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asDegrees
import org.team2471.frc.lib.units.asInches
import org.team2471.frc.lib.units.asInchesPerSecond
import org.team2471.frc.lib.units.asInchesPerSecondPerSecond
import org.team2471.frc.lib.units.asRotations
import org.team2471.frc.lib.units.asRotationsPerSecond
import org.team2471.frc.lib.units.asRotationsPerSecondPerSecond
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.inches
import org.team2471.frc.lib.units.inchesPerSecond
import org.team2471.frc.lib.units.inchesPerSecondPerSecond
import org.team2471.frc.lib.units.rotationsPerSecond
import org.team2471.frc.lib.units.rotationsPerSecondPerSecond
import org.team2471.frc.lib.units.asSeconds
import org.team2471.frc.lib.units.cos
import org.team2471.frc.lib.units.seconds
import org.team2471.frc.lib.units.sin
import kotlin.math.absoluteValue
import kotlin.math.sqrt

object Extendavator: SubsystemBase("Extendavator") {
    val table = NetworkTableInstance.getDefault().getTable("Extendavator")

    val pivotAccelerationFFEntry = table.getEntry("pivotAccelerationFF")
    val gamebreakerOffsetEntry = table.getEntry("gameBreakerOffset")

    val elevatorMotor = LoggedTalonFX(Talons.ELEVATOR_0, CANivores.ELEVATOR_CAN)
    val extensionMotor = LoggedTalonFX(Talons.EXTENSION, CANivores.ELEVATOR_CAN)
    val pivotMotor = LoggedTalonFX(Talons.WRIST, CANivores.ELEVATOR_CAN)

    val elevatorEncoder = TalonFXS(Talons.ELEVATOR_ENCODER, CANivores.ELEVATOR_CAN)
    val extensionEncoder = TalonFXS(Talons.EXTENSION_ENCODER, CANivores.ELEVATOR_CAN)
    val pivotEncoder = CANcoder(CANCoders.WRIST, CANivores.ELEVATOR_CAN)

    val MAX_ELEVATOR_VELOCITY = 1500.0.inchesPerSecond
    val MAX_EXTENSION_VELOCITY = 800.0.inchesPerSecond
    val MAX_PIVOT_VELOCITY = 30.0.rotationsPerSecond

    val MAX_ELEVATOR_ACCELERATION = 800.0.inchesPerSecondPerSecond
    val MAX_EXTENSION_ACCELERATION = 800.0.inchesPerSecondPerSecond
    val MAX_PIVOT_ACCELERATION = 40.0.rotationsPerSecondPerSecond

    val MIN_EXTENSION_DIST = 22.0.inches
    val MAX_EXTENSION_DIST = 36.1.inches

    val MIN_ELEVATOR_HEIGHT = 0.0.inches
    val MAX_ELEVATOR_HEIGHT = 62.11.inches // not actually max, off by ~3.03ish inches
    val ELEVATOR_RANGE = MAX_ELEVATOR_HEIGHT - MIN_ELEVATOR_HEIGHT

    val TRUE_MAX_ELEVATOR_HEIGHT = 65.36.inches
    val TRUE_MAX_ELEVATOR_RANGE = TRUE_MAX_ELEVATOR_HEIGHT - MIN_ELEVATOR_HEIGHT

    val VOLTAGE_AT_MIN = 0.01
    val VOLTAGE_AT_MAX = 3.29
    val VOLTAGE_RANGE = VOLTAGE_AT_MAX - VOLTAGE_AT_MIN

    @get:AutoLogOutput(key = "Extendavator/rawEncoderVoltage")
    val rawEncoderVoltage get() = elevatorEncoder.analogVoltage.valueAsDouble


    @get:AutoLogOutput(key = "Extendavator/elevatorEncoderValue")
    val elevatorEncoderValue: Distance get() {
        return TRUE_MAX_ELEVATOR_RANGE * ((rawEncoderVoltage - VOLTAGE_AT_MIN) / VOLTAGE_RANGE) + MIN_ELEVATOR_HEIGHT
    }

    // TODO: make match motor encoder, gear ratio is off
    @get:AutoLogOutput(key = "Extendavator/extensionEncoderValue")
    val extensionEncoderValue: Distance get() {
        val VOLTAGE_AT_MIN = 2.07
        val VOLTAGE_RANGE = 0.511 - 2.07
        val distanceRange = MAX_EXTENSION_DIST - MIN_EXTENSION_DIST
        val encoderVoltage = extensionEncoder.analogVoltage.valueAsDouble
        return distanceRange * ((encoderVoltage - VOLTAGE_AT_MIN) / VOLTAGE_RANGE) + MIN_EXTENSION_DIST
    }

    @get:AutoLogOutput(key = "Extendavator/heightSetpoint")
    var elevatorSetpoint: Distance = elevatorHeight
        private set

    fun setHeight(value: Distance, velocity: LinearVelocity = MAX_ELEVATOR_VELOCITY, acceleration: LinearAcceleration = MAX_ELEVATOR_ACCELERATION) {
        val safeValue = value.coerceIn(0.0.inches, 59.25.inches)
        if (disableExtendavator) {
            elevatorMotor.setControl(VoltageOut(0.0))
        } else {
            elevatorMotor.setControl(DynamicMotionMagicVoltage(safeValue.asInches, velocity.asInchesPerSecond, acceleration.asInchesPerSecondPerSecond))
        }
        elevatorSetpoint = safeValue
    }

    @get:AutoLogOutput(key = "Extendavator/extensionSetpoint")
    var extensionSetpoint: Distance = extensionDistance
        private set

    fun setExtension(value: Distance, velocity: LinearVelocity = MAX_EXTENSION_VELOCITY, acceleration: LinearAcceleration = MAX_EXTENSION_ACCELERATION) {
//        val safeValue = (
//            if (Turret.error.absoluteValue() < 15.0.degrees && Turret.fieldCentricVelocity.absoluteValue() < 0.25.rotationsPerSecond) value else MIN_EXTENSION_DIST
//        ).coerceIn(MIN_EXTENSION_DIST, MAX_EXTENSION_DIST)
        val safeValue = value.coerceIn(MIN_EXTENSION_DIST, MAX_EXTENSION_DIST)

        if (disableExtendavator) {
            extensionMotor.setControl(VoltageOut(0.0))
        } else {
            extensionMotor.setControl(DynamicMotionMagicVoltage(safeValue.asInches, velocity.asInchesPerSecond, acceleration.asInchesPerSecondPerSecond))
        }
//      println("set exension ${safeValue.asInches}")
        extensionSetpoint = safeValue
    }

    @get:AutoLogOutput(key = "Extendavator/pivotSetpoint")
    var pivotSetpoint: Angle = pivotAngle
        private set

    fun setPivot(value: Angle, velocity: AngularVelocity = MAX_PIVOT_VELOCITY, acceleration: AngularAcceleration = MAX_PIVOT_ACCELERATION) {
        val safeValue = value.coerceIn(-25.0.degrees, 129.0.degrees)
        pivotMotor.setControl(DynamicMotionMagicVoltage(safeValue, velocity, acceleration).withFeedForward(pivotFF))
        pivotSetpoint = safeValue
    }

    @get:AutoLogOutput(key = "Extendavator/pivotFF")
    val pivotFF get() = pivotAccelFFFactor * (extensionVelocity.asInchesPerSecond * -sin(pivotAngle) + elevatorVelocity.asInchesPerSecond * cos(pivotAngle))
    val pivotAccelFFFactor get() = pivotAccelerationFFEntry.getDouble(0.0)

    val gamebreakerOffset get() = gamebreakerOffsetEntry.getDouble(10.0).degrees

    @get:AutoLogOutput(key = "Extendavator/disableExtendavator")
    var disableExtendavator = false

    val poseSetpoint get() = Pose(elevatorSetpoint, extensionSetpoint, pivotSetpoint)

    @get:AutoLogOutput(key = "Extendavator/elevatorHeight")
    val elevatorHeight: Distance get() = elevatorMotor.position.valueAsDouble.inches
    @get:AutoLogOutput(key = "Extendavator/extensionDistance")
    val extensionDistance: Distance get() = extensionMotor.position.valueAsDouble.inches
    @get:AutoLogOutput(key = "Extendavator/pivotAngle")
    val pivotAngle: Angle get() = pivotMotor.position.value

    @get:AutoLogOutput(key = "Extendavator/pivotEncoderPosition")
    val pivotEncoderPosition: Angle get() = pivotEncoder.position.value
    @get:AutoLogOutput(key = "Extendavator/pivotEncoderAbsolutePosition")
    val pivotEncoderAbsolutePosition: Angle get() = pivotEncoder.absolutePosition.value

    @get:AutoLogOutput(key = "Extendavator/elevatorError")
    val elevatorError: Distance get() = elevatorSetpoint - elevatorHeight
    @get:AutoLogOutput(key = "Extendavator/extensionError")
    val extensionError: Distance get() = extensionSetpoint - extensionDistance
    @get:AutoLogOutput(key = "Extendavator/pivotError")
    val pivotError: Angle get() = pivotSetpoint - pivotAngle

    @get:AutoLogOutput(key = "Extendavator/elevatorAtSetpoint")
    val elevatorAtSetpoint: Boolean get() = elevatorError.absoluteValue() < 2.0.inches
    @get:AutoLogOutput(key = "Extendavator/extensionAtSetpoint")
    val extensionAtSetpoint: Boolean get() = extensionError.absoluteValue() < 1.5.inches
    @get:AutoLogOutput(key = "Extendavator/pivotAtSetpoint")
    val pivotAtSetpoint: Boolean get() = pivotError.absoluteValue() < 6.0.degrees

    @get:AutoLogOutput(key = "Extendavator/atSetpoint")
    val atSetpoint: Boolean get() = elevatorAtSetpoint && extensionAtSetpoint && pivotAtSetpoint

    val heightMMAtSetpoint get() = elevatorMotor.motionMagicAtTarget.value
    val extensionMMAtSetpoint get() = elevatorMotor.motionMagicAtTarget.value
    val pivotMMAtSetpoint get() = elevatorMotor.motionMagicAtTarget.value

    @get:AutoLogOutput(key = "Extendavator/atMotionMagicSetpoint")
    val atMotionMagicSetpoint get() = heightMMAtSetpoint && extensionMMAtSetpoint && pivotMMAtSetpoint

    @get:AutoLogOutput(key = "Extendavator/elevatorVelocity")
    val elevatorVelocity: LinearVelocity get() = elevatorMotor.velocity.valueAsDouble.inchesPerSecond
    @get:AutoLogOutput(key = "Extendavator/extensionVelocity")
    val extensionVelocity: LinearVelocity get() = extensionMotor.velocity.valueAsDouble.inchesPerSecond
    @get:AutoLogOutput(key = "Extendavator/pivotVelocity")
    val pivotVelocity: AngularVelocity get() = pivotMotor.velocity.value

    @get:AutoLogOutput(key = "Extendavator/elevatorAcceleration")
    val elevatorAcceleration: LinearAcceleration get() = elevatorMotor.acceleration.valueAsDouble.inchesPerSecondPerSecond
    @get:AutoLogOutput(key = "Extendavator/extensionAcceleration")
    val extensionAcceleration: LinearAcceleration get() = extensionMotor.acceleration.valueAsDouble.inchesPerSecondPerSecond
    @get:AutoLogOutput(key = "Extendavator/pivotAcceleration")
    val pivotAcceleration: AngularAcceleration get() = pivotMotor.acceleration.value

    @get:AutoLogOutput(key = "Extendavator/elevatorUp")
    val elevatorUp: Boolean get() = elevatorHeight > 16.0.inches


    init {
        if (!pivotAccelerationFFEntry.exists()) {
            pivotAccelerationFFEntry.setDouble(pivotAccelFFFactor)
            pivotAccelerationFFEntry.setPersistent()
        }

        if (!gamebreakerOffsetEntry.exists()) {
            gamebreakerOffsetEntry.setDouble(gamebreakerOffset.asDegrees)
            gamebreakerOffsetEntry.setPersistent()
        }

        elevatorMotor.applyConfiguration {
            currentLimits(30.0, 40.0, 1.0)
            inverted(true)
            sensorToMechanismRatio(0.954418 * 1.012478895)
            motionMagic(MAX_ELEVATOR_VELOCITY.asInchesPerSecond, MAX_ELEVATOR_ACCELERATION.asInchesPerSecondPerSecond)

            p(2.0)
            g(0.4, GravityTypeValue.Elevator_Static)
        }
        elevatorMotor.addFollower(Talons.ELEVATOR_1)

        elevatorMotor.configSim(DCMotor.getKrakenX60(2), 0.0001)

        extensionMotor.applyConfiguration {
            currentLimits(30.0, 40.0, 1.0)
            //        Motor to sprocket ratio * 12 tooth sprocket * 0.25in chain link length
            sensorToMechanismRatio(1.0/((14.0/40.0) * 12.0 * 0.25))

            motionMagic(MAX_EXTENSION_VELOCITY.asInchesPerSecond, MAX_EXTENSION_ACCELERATION.asInchesPerSecondPerSecond)

            p(1.2)
        }

        extensionMotor.configSim(DCMotor.getKrakenX44(1), 0.0000000000001)

        pivotMotor.applyConfiguration {
            currentLimits(30.0, 40.0, 1.0)
            sensorToMechanismRatio(33.75)

            motionMagic(MAX_PIVOT_VELOCITY.asRotationsPerSecond, MAX_PIVOT_ACCELERATION.asRotationsPerSecondPerSecond)

            p(200.0)

            g(0.31, GravityTypeValue.Arm_Cosine)
        }

        pivotMotor.configSim(DCMotor.getKrakenX44(1), 0.00000000000001)

//        elevatorMotor.setPosition(0.0)
//        zeroExtension()
        zeroToEncoders()
    }

    override fun periodic() {
        if (Robot.isDisabled) {

            if ((pivotMotor.position.value - pivotEncoderPosition).absoluteValue() > 0.5.degrees) {
                pivotMotor.setPosition(pivotEncoderPosition)
            }

            goToPose(Pose.current)
        }
    }

    fun stow() {
        if (Intake.hasPiece) {
            goToPose(Pose.DRIVE_HIGH)
        } else {
            goToPose(Pose.DRIVE)
        }
    }

    fun goToPoseInstant(pose: Pose) {
        setHeight(pose.elevatorHeight)
        setExtension(pose.extensionDistance)
        setPivot(pose.pivotAngle)
    }

    fun goToPose(pose: Pose, together: Boolean = true) {
        if (together) {
            goToPoseWithTime(pose, calculateAnimationTime(pose))
        } else {
            goToPoseInstant(pose)
        }
    }

    fun calculateVelocityForTime(distance: Double, time: Time, maxAcceleration: Double): Double {
        val totalTime = time.asSeconds
        if (distance == 0.0 || totalTime <= 0.0 || maxAcceleration <= 0.0) return 0.0

        val direction = if (distance > 0.0) 1.0 else -1.0
        val distanceMagnitude = distance.absoluteValue

        // Solve the accel/decel distance equation for the cruise velocity needed to finish in the requested time.
        val discriminant = maxAcceleration.square() * totalTime.square() - 4.0 * maxAcceleration * distanceMagnitude

        val velocityMagnitude = if (discriminant <= 0.0) {
            // If the requested time is too short for the distance, use the triangular-profile peak velocity.
            maxAcceleration * totalTime / 2.0
        } else {
            // Use the lower quadratic root so the profile stretches to the requested time instead of overshooting it.
            (maxAcceleration * totalTime - sqrt(discriminant)) / 2.0
        }

        return velocityMagnitude * direction
    }


    fun goToPoseWithTime(pose: Pose, maxTime: Time) {

        val difference = pose - Pose.current

        val elevatorVelocity = calculateVelocityForTime(difference.elevatorHeight.asInches, maxTime, MAX_ELEVATOR_ACCELERATION.asInchesPerSecondPerSecond).inchesPerSecond
        val extensionVelocity = calculateVelocityForTime(difference.extensionDistance.asInches, maxTime, MAX_EXTENSION_ACCELERATION.asInchesPerSecondPerSecond).inchesPerSecond
        val pivotVelocity = calculateVelocityForTime(difference.pivotAngle.asRotations, maxTime, MAX_PIVOT_ACCELERATION.asRotationsPerSecondPerSecond).rotationsPerSecond

        setHeight(pose.elevatorHeight, elevatorVelocity)
        setExtension(pose.extensionDistance, extensionVelocity)
        setPivot(pose.pivotAngle, pivotVelocity)
    }

    fun animateToPoseCmd(poseSupplier: () -> Pose): Command = run {
        val pose = poseSupplier()
        goToPoseWithTime(pose, calculateAnimationTime(pose))
    }.until { atSetpoint }


    fun animateToPoseCmd(pose: Pose): Command = run {
        goToPoseWithTime(pose, calculateAnimationTime(pose))
    }.until { atSetpoint }

    fun zeroExtension() {
        extensionMotor.setPosition(MIN_EXTENSION_DIST.asInches)
    }


    fun simpleAimAtTower(tower: () -> FieldManager.Tower): Command {
        return runCommand(this) {
            val pose = Pose.generateScorePoseForTower(tower())
            val time = calculateAnimationTime(pose)
            goToPoseWithTime(pose, time)
        }
    }

    val timer = Timer()
    fun zeroExtendavator() = sequenceCommand(
        runOnceCommand(Extendavator) {
            disableExtendavator = true
            setPivot(120.0.degrees)
            timer.restart()
            println("Homing Extendavator")
        },
        parallelCommand(
            runCommand {
                elevatorMotor.setControl(DutyCycleOut(-0.05))
            }.onlyRunWhileFalse {elevatorVelocity.absoluteValue() < 0.1.inchesPerSecond && timer.get() > 1.0}.finallyRun {
                elevatorMotor.setPosition(0.0)
                elevatorMotor.setControl(DutyCycleOut(0.0))
                println("Elevator Homing Finished")
            },
            runCommand {
                extensionMotor.setControl(DutyCycleOut(-0.05))
            }.onlyRunWhileFalse {extensionVelocity.absoluteValue() < 0.1.inchesPerSecond && timer.get() > 1.0}.finallyRun {
                extensionMotor.setPosition(MIN_EXTENSION_DIST.asInches)
                extensionMotor.setControl(DutyCycleOut(0.0))
                println("Extension Homing Finished")
            }
        ).apply { addRequirements(Extendavator) }.finallyRun{
            disableExtendavator = false
            println("Extendavator Homing finished")
        }
    )



    fun zeroToEncoders() {
        extensionMotor.setPosition(extensionEncoderValue.asInches)
        elevatorMotor.setPosition(elevatorEncoderValue.asInches)
        pivotMotor.setPosition(pivotEncoder.absolutePosition.value)
    }

    fun calculateAxisTime(distance: Double, currentVelocity: Double, maxVelocity: Double, maxAcceleration: Double): Time {
        if (distance == 0.0 || maxVelocity <= 0.0 || maxAcceleration <= 0.0) return 0.0.seconds

        val direction = if (distance > 0.0) 1.0 else -1.0
        var distanceMagnitude = distance.absoluteValue

        // Project the current velocity onto the direction of travel so positive means moving toward the target.
        var velocity = currentVelocity * direction

        var totalTime = 0.0

        if (velocity < 0.0) {
            // If moving away from the target, first account for braking to a stop before moving toward it.
            val timeToStopMovingAway = -velocity / maxAcceleration
            val distanceMovedAway = velocity.square() / (2.0 * maxAcceleration)

            totalTime += timeToStopMovingAway
            distanceMagnitude += distanceMovedAway
            velocity = 0.0
        }

        if (velocity > maxVelocity) {
            // If already faster than the allowed cruise speed, account for slowing down to max velocity.
            val timeToSlowToMaxVelocity = (velocity - maxVelocity) / maxAcceleration
            val distanceWhileSlowing = (velocity.square() - maxVelocity.square()) / (2.0 * maxAcceleration)

            totalTime += timeToSlowToMaxVelocity
            distanceMagnitude -= distanceWhileSlowing
            velocity = maxVelocity

            if (distanceMagnitude <= 0.0) return totalTime.seconds
        }

        val stoppingDistance = velocity.square() / (2.0 * maxAcceleration)

        // If the current velocity is high enough to reach the target while braking, only deceleration time is needed.
        if (stoppingDistance >= distanceMagnitude) return (totalTime + velocity / maxAcceleration).seconds

        val distanceToAccelerateToMaxVelocity = (maxVelocity.square() - velocity.square()) / (2.0 * maxAcceleration)
        val distanceToDecelerateFromMaxVelocity = maxVelocity.square() / (2.0 * maxAcceleration)

        totalTime += if (distanceMagnitude >= distanceToAccelerateToMaxVelocity + distanceToDecelerateFromMaxVelocity) {
            // Use a trapezoidal profile when there is enough distance to reach max velocity and cruise.
            val accelerationTime = (maxVelocity - velocity) / maxAcceleration
            val cruiseDistance = distanceMagnitude - distanceToAccelerateToMaxVelocity - distanceToDecelerateFromMaxVelocity
            val cruiseTime = cruiseDistance / maxVelocity
            val decelerationTime = maxVelocity / maxAcceleration

            accelerationTime + cruiseTime + decelerationTime
        } else {
            // Use a triangular profile when the axis must start decelerating before reaching max velocity.
            val peakVelocity = sqrt((2.0 * maxAcceleration * distanceMagnitude + velocity.square()) / 2.0)
            val accelerationTime = (peakVelocity - velocity) / maxAcceleration
            val decelerationTime = peakVelocity / maxAcceleration

            accelerationTime + decelerationTime
        }

        return totalTime.seconds
    }


    fun calculateAnimationTime(setpointPose: Pose, currentPose: Pose = Pose.current, useCurrentVelocity: Boolean = true): Time {
        val difference = setpointPose - currentPose

        val currentElevatorVelocity = if (useCurrentVelocity) elevatorVelocity.asInchesPerSecond else 0.0
        val currentExtensionVelocity = if (useCurrentVelocity) extensionVelocity.asInchesPerSecond else 0.0
        val currentPivotVelocity = if (useCurrentVelocity) pivotVelocity.asRotationsPerSecond else 0.0

        val timeForElevator = calculateAxisTime(difference.elevatorHeight.asInches, currentElevatorVelocity, MAX_ELEVATOR_VELOCITY.asInchesPerSecond, MAX_ELEVATOR_ACCELERATION.asInchesPerSecondPerSecond)
        val timeForExtension = calculateAxisTime(difference.extensionDistance.asInches, currentExtensionVelocity, MAX_EXTENSION_VELOCITY.asInchesPerSecond, MAX_EXTENSION_ACCELERATION.asInchesPerSecondPerSecond)
        val timeForPivot = calculateAxisTime(difference.pivotAngle.asRotations, currentPivotVelocity, MAX_PIVOT_VELOCITY.asRotationsPerSecond, MAX_PIVOT_ACCELERATION.asRotationsPerSecondPerSecond)

        return maxOf(timeForElevator, timeForExtension, timeForPivot)
    }

    fun calculateAnimationTimeWithTurret(setpointPose: Pose, setpointTurret: Angle, currentPose: Pose = Pose.current, currentAngle: Angle = Turret.robotCentricPosition, useCurrentVelocity: Boolean = true): Time {
        val poseMaxTime = calculateAnimationTime(setpointPose, currentPose, useCurrentVelocity)
        val angleDiff = setpointTurret - currentAngle

        val currentTurretVelocity = if (useCurrentVelocity) Turret.robotCentricVelocity.asRotationsPerSecond else 0.0
        val timeForTurret = calculateAxisTime(angleDiff.asRotations, currentTurretVelocity, Turret.MOTION_MAGIC_VEL, Turret.MOTION_MAGIC_ACC)

        return maxOf(poseMaxTime, timeForTurret)
    }

}