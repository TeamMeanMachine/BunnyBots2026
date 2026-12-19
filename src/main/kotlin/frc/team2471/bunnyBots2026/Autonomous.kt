package frc.team2471.bunnyBots2026

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Transform2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.CommandScheduler
import frc.team2471.bunnyBots2026.FieldManager.reflectAcrossField
import frc.team2471.bunnyBots2026.tests.*
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser
import org.team2471.frc.lib.control.Autonomi
import org.team2471.frc.lib.control.commands.parallelCommand
import org.team2471.frc.lib.control.commands.repeatingSequenceCommand
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.control.commands.runOnce
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.control.commands.waitCommand
import org.team2471.frc.lib.swerve.mirrorY
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.inches


object Autonomous: Autonomi() {

//    val paths: MutableMap<String, Trajectory<SwerveSample>> = findChoreoPaths()  <-- already inside Autonomi

    /** Supplier that sets the robot's pose. Used inside [setDrivePositionToAutoStartPose] */
    override val drivePoseSetter: (Pose2d) -> Unit = { Drive.pose = it }

    /** Warmup function for speeding up auto loop times. Runs when selected auto changes. */
    override val warmupFunction: () -> Unit = {
        println("scheduling auto warmup")
        CommandScheduler.getInstance().schedule(warmupDriveAlongPath())
        println("finished scheduling auto warmup")
    }

    /** Chooser for selecting autonomous commands */
    override val autoChooser: LoggedDashboardChooser<AutoCommand?> =
        LoggedDashboardChooser<AutoCommand?>("Auto Chooser").apply {
            addOption("8 Foot Straight", AutoCommand(eightFootStraight()))
//            addOption("6x6 Square", AutoCommand(squarePathTest()))
//            addOption("Four Cone Left", AutoCommand(fourCone(), { paths["FourCone"]!!.mirrorY(false).getInitialPose(Drive.flipChoreoPaths).get() })) // + IN_WALL_OFFSET }))
//            addOption("Four Cone Right", AutoCommand(fourCone(true), { paths["FourCone"]!!.mirrorY(true).getInitialPose(Drive.flipChoreoPaths).get() })) // + IN_WALL_OFFSET }))
            addOption("Three Cone Left", AutoCommand(threeCone(), { paths["ThreeConeLeft"]!!.mirrorY(false).getInitialPose(Drive.flipChoreoPaths).get() })) // + IN_WALL_OFFSET }))
            addOption("Three Cone Right", AutoCommand(threeCone(true), { paths["ThreeConeRight"]!!.mirrorY(true).getInitialPose(Drive.flipChoreoPaths).get() })) // + IN_WALL_OFFSET }))
        }

    /** Chooser for test commands */
    override val testChooser: LoggedDashboardChooser<Command?> =
        LoggedDashboardChooser<Command?>("Test Chooser").apply {
            // Set up SysId routines and test command options
            addOption("Drive Translation SysId ALL", Drive.sysIDTranslationAll())
            addOption("Drive Rotation SysId ALL", Drive.sysIDRotationAll())
            addOption("Drive Steer SysId ALL", Drive.sysIDSteerAll())
            addOption("Set Angle Offsets", Drive.setAngleOffsets())
            addOption("JoystickTest", joystickTest())
            addOption("Drive Slip Current Test", Drive.slipCurrentTest())
            addOption("Drive L/R Static FF Test", Drive.leftRightStaticFFTest())
            addOption("Drive Velocity Volt Test", Drive.velocityVoltTest())
//            addOption("Quest offset Test", Drive.questOffsetTest())
//            addOption("print over hub curves", runOnce{PrintPassOverHubCurves.main(arrayOf(""))})
        }

    /** Autonomous commands */

    private fun eightFootStraight(): Command {
        return Drive.driveAlongChoreoPath(paths["eightFoot"]!!, resetOdometry = true)
    }

    private fun squarePathTest(): Command {
        return Drive.driveAlongChoreoPath(paths["square"]!!, resetOdometry = true)
    }

    fun warmupDriveAlongPath(): Command {
        val warmupPath = paths["eightFoot"]!!.mirrorY()
        return Drive.driveAlongChoreoPath(warmupPath, exitSupplier = { percent, error -> percent >= 1.0 || Robot.isEnabled}).ignoringDisable(true)
    }


//    val IN_WALL_OFFSET = Transform2d(0.0.feet, -0.25.feet, Rotation2d.kZero) // need to flip if on other side

    fun fourCone(flipSide: Boolean = false): Command {
        val path = paths["FourCone"]!!.mirrorY(flipSide)

        fun cycle(cycleIdx: Int, flipTurret: Boolean = true): Command = sequenceCommand(
            animateToPoseAndTurretGoToPoseCmd(Pose.generateScorePoseForTower(FieldManager.closestTower, 29.0.inches).copy(pivotAngle = 0.0.degrees), if (flipTurret) 180.0.degrees else 0.0.degrees).withTimeout(1.0),
            score(forceScore = true),
            runOnceCommand(Turret) { Turret.setRobotCentricSetpoint(if (flipSide) 90.0.degrees else -90.0.degrees) },
//            parallelCommand(
//                stowFromScore(snapTurret = false),
            Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2).get(), poseSupplier = { Drive.localizer.pose }),
//            ),
            groundIntake(1.0),
            Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2 + 1).get(), poseSupplier = { Drive.localizer.pose })
        )

        return sequenceCommand(
            cycle(0, flipTurret = false),
            cycle(1),
            cycle(2),
            animateToPoseAndTurretGoToPoseCmd(Pose.generateScorePoseForTower(FieldManager.closestTower, 29.0.inches).copy(pivotAngle = 0.0.degrees), 180.0.degrees),
            score(forceScore = true),
//            stowFromScore()
        )
    }


    fun threeCone(flipSide: Boolean = false): Command {
        val path = (if (flipSide) paths["ThreeConeRight"] else paths["ThreeConeLeft"])!!.mirrorY(flipSide)

//        println("Path splits: ${path.splits()}}")

        fun scorePoseCmd() = animateToPoseAndTurretGoToPoseCmd(Pose.generateScorePoseForTower(FieldManager.closestTower, 30.0.inches).copy(pivotAngle = 0.0.degrees), (if (flipSide) -180.0 else 172.0).degrees)

        fun cycle(cycleIdx: Int, intakeTurretAngle: Angle = if (flipSide) 90.0.degrees else -90.0.degrees): Command = sequenceCommand(
            scorePoseCmd(),
            score(forceScore = true),
            runOnceCommand(Turret) { Turret.setRobotCentricSetpoint(intakeTurretAngle)},
            parallelCommand(
                Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2 + 1).get(), poseSupplier = { Drive.pose }),
                sequenceCommand(
                    waitCommand(0.4),
                    stowFromScore(snapTurret = false)
                )
            ),
            groundIntake(1.0),
            parallelCommand(
                Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2 + 2).get(), poseSupplier = { Drive.pose }),
                sequenceCommand(
                    waitCommand(0.4),
                    animateToPoseAndTurretGoToPoseCmd(Pose.generateScorePoseForTower(FieldManager.closestTower, 0.0.inches).copy(pivotAngle = Pose.DRIVE.pivotAngle), (if (flipSide) -180.0 else 172.0).degrees),
                    scorePoseCmd()
                )
            )
        )

        return sequenceCommand(
//            runOnce {
//                Drive.pose = path.getInitialPose(Drive.flipChoreoPaths).get()
//            },
            parallelCommand(
                scorePoseCmd(),
                Drive.driveAlongChoreoPath(path.getSplit(0).get(), poseSupplier = { Drive.pose })
            ),
            cycle(0),
            cycle(1, 0.0.degrees),
            scorePoseCmd(),
            score(forceScore = true),
            parallelCommand(
                stowFromScore(),
                Drive.driveAlongChoreoPath(path.getSplit(5).get(), poseSupplier = { Drive.pose })
            )
        )
    }

}