package frc.team2471.bunnyBots2026

import org.team2471.frc.lib.commands.command
import org.team2471.frc.lib.control.RazerWolverineController
import org.team2471.frc.lib.logging.getTunable
import org.team2471.frc.lib.math.applyDeadband
import org.team2471.frc.lib.math.cube
import org.team2471.frc.lib.math.deadband
import org.team2471.frc.lib.math.normalize
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.opmode.PeriodicOpMode
import org.wpilib.opmode.Teleop
import org.wpilib.telemetry.Telemetry
import kotlin.math.hypot

object OI {
    private val table = Telemetry.getTable("OI")

    val rotationMultiplierEntry = table.getTunable("Rotation Multiplier", 1.0, true)
    val rotationMultiplier: Double
        get() = rotationMultiplierEntry.get()

    val driverController = RazerWolverineController(0)
    val operatorController = RazerWolverineController(1)

    val deadbandDriver = 0.005
    val deadbandOperator = 0.1

    val rawDriveTranslationX: Double
        get() = driverController.leftY

    val rawDriveTranslationY: Double
        get() = driverController.leftX

    val driveTranslation: Translation2d
        get() {
            val rawTranslation = Translation2d(rawDriveTranslationX, rawDriveTranslationY)
            return if (rawTranslation.norm > 1.0) {
                rawTranslation.normalize().applyDeadband(deadbandDriver)
            } else {
                rawTranslation.applyDeadband(deadbandDriver)
            }
        }

    val driveRotation: Double
        get() = -driverController.rightX.deadband(deadbandDriver).cube()

    val driveLeftTrigger: Double
        get() = driverController.leftTrigger

    val driveLeftTriggerFullPress: Boolean
        get() = driverController.leftTrigger > 0.95

    val driveRightTrigger: Double
        get() = driverController.rightTrigger

    val driveRightTriggerFullPress: Boolean
        get() = driverController.rightTrigger > 0.95

    val operatorLeftTrigger: Double
        get() = operatorController.leftTrigger

    val operatorLeftY: Double
        get() = operatorController.leftY.deadband(deadbandOperator)

    val operatorLeftX: Double
        get() = operatorController.leftX.deadband(deadbandOperator)

    val operatorRightTrigger: Double
        get() = operatorController.rightTrigger

    val operatorRightX: Double
        get() = operatorController.rightX.deadband(deadbandOperator)

    val operatorRightY: Double
        get() = operatorController.rightY.deadband(deadbandOperator)



    init {
        println("inside OI init")

        // Default command, normal field-relative drive
        Drive.defaultCommand = Drive.joystickPercentageDrive()
//        Turret.defaultCommand = runCommand(Turret) { Turret.pointTowardDriveTranslation() }

    }

    @Teleop(name = "Country Roads!")
    class TeleopOpMode: PeriodicOpMode() {
        init {
            println("TeleopMode selected")

            /** TELEOP JOYSTICK BINDINGS or OpMode specific default commands. (Will be active during Teleop unless overridden by a Command) */

            driverController.view().onTrue(Drive.zeroGyroCommand()) // Zero Gyro
            driverController.menu().onTrue(command("zero pose") { Drive.pose = Pose2d(Translation2d(3.0, 3.0), Drive.heading) }) // Reset Odometry Position

            driverController.a().onTrue(command("stow", Extendavator) { Extendavator.stow() })
//        driverController.rightBumper().onTrue(runOnceCommand(Extendavator) { Extendavator.goToPose(Pose.SCORE_BASE) })
            driverController.rightBumper().whileTrue(aim())

//        driverController.x().whileTrue(aim())

            driverController.x().onTrue(flipCone(FlipDirection.LEFT))
            driverController.b().onTrue(flipCone(FlipDirection.RIGHT))
            driverController.y().onTrue(flipCone(FlipDirection.FORWARD))

            driverController.rightTrigger().onTrue(score())

            driverController.leftTrigger(0.05).and(driverController.leftStick().negate()).whileTrue(groundIntake())

            driverController.leftBumper().and { hypot(driverController.rightX, driverController.rightY) > 0.9 }.whileTrue(turretSnapJoystickClosest45())

            driverController.leftClawGrip().whileTrue(gamebreaker())
            driverController.rightClawGrip().whileTrue(staticAim())


//        driverController.x().whileTrue(simpleLineUpAndAim())

            driverController.dpadUp().onTrue(command("Move stack up") { FieldManager.closestTower.stackSize += 2; println("Move stack up. ${FieldManager.closestTower.stackSize}") })
            driverController.dpadDown().onTrue(command("Move stack down") { FieldManager.closestTower.stackSize -= 2; println("Move stack down. ${FieldManager.closestTower.stackSize}") })


            // Zero Gyro
            driverController.menu().onTrue(command("zero gyro"){
                println("zero gyro")
                Drive.zeroGyro()
            })

            // Reset Odometry Position
            driverController.view().onTrue(command("Reset stacks") {
                FieldManager.allTowers.forEach { (i, tower) -> tower.stackSize = 0 }
//            Drive.pose = Pose2d(Translation2d(16.0.inches.asMeters, 27.0.feet.asMeters), Drive.heading)
            })

        }

        override fun disabledPeriodic() {
        }

        override fun periodic() {
        }

        override fun start() { println("Teleop Mode start!") }
        override fun end() { println("Teleop Mode end!") }
    }

}