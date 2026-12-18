package frc.team2471.bunnyBots2026

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Transform2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.CommandScheduler
import frc.team2471.bunnyBots2026.FieldManager.reflectAcrossField
import frc.team2471.bunnyBots2026.tests.*
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser
import org.team2471.frc.lib.control.Autonomi
import org.team2471.frc.lib.control.commands.repeatingSequenceCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.swerve.mirrorY
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet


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
            addOption("6x6 Square", AutoCommand(squarePathTest()))
            addOption("Four Cone Left", AutoCommand(fourCone()))
            addOption("Four Cone Right", AutoCommand(fourCone(true)))
            addOption("Three Cone Left", AutoCommand(threeCone()))
            addOption("Three Cone Right", AutoCommand(threeCone(true)))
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


    fun fourCone(flipSide: Boolean = false): Command {
        val path = paths["FourCone"]!!.mirrorY(flipSide)

        fun cycle(cycleIdx: Int, flipTurret: Boolean = true, resetOdometry: Boolean = false): Command = sequenceCommand(
            runOnceCommand { if (cycleIdx != 0) Drive.pose = path.getSplit(2).get().getInitialPose(Drive.flipChoreoPaths).orElseThrow() + Transform2d(0.0.feet, -0.5.feet, Rotation2d.kZero) },
            animateToPoseAndTurretCmd(Pose.generateScorePoseForTower(FieldManager.closestTower), if (flipTurret) 180.0.degrees else 0.0.degrees).withTimeout(1.0),
            score(forceScore = true),
            runOnceCommand(Turret) { Turret.setFieldCentricSetpoint(if (flipSide) 90.0.degrees else -90.0.degrees)},
            Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2).get(), resetOdometry = resetOdometry),
            groundIntake(1.0),
            Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2 + 1).get())
        )

        return sequenceCommand(
            runOnceCommand { Drive.pose = path.getSplit(0).get().getInitialPose(Drive.flipChoreoPaths).orElseThrow() + Transform2d(0.0.feet, -0.5.feet, Rotation2d.kZero) },
            cycle(0, flipTurret = false, resetOdometry = false),
            cycle(1),
            cycle(2),
            animateToPoseAndTurretCmd(Pose.generateScorePoseForTower(FieldManager.closestTower), 180.0.degrees),
            score(forceScore = true),
            stowFromScore()
        )
    }


    fun threeCone(flipSide: Boolean = false): Command {
        val path = paths["ThreeCone"]!!.mirrorY(flipSide)

        fun cycle(cycleIdx: Int, flipTurret: Boolean = true, resetOdometry: Boolean = false): Command = sequenceCommand(
            runOnceCommand { if (cycleIdx != 0) Drive.pose = path.getSplit(2).get().getInitialPose(Drive.flipChoreoPaths).orElseThrow() + Transform2d(0.0.feet, -0.5.feet, Rotation2d.kZero) },
            animateToPoseAndTurretCmd(Pose.generateScorePoseForTower(FieldManager.closestTower), if (flipTurret) 180.0.degrees else 0.0.degrees).withTimeout(1.0),
            score(forceScore = true),
            runOnceCommand(Turret) { Turret.setFieldCentricSetpoint(if (flipSide) 90.0.degrees else -90.0.degrees)},
            Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2).get(), resetOdometry = resetOdometry),
            groundIntake(1.0),
            Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2 + 1).get())
        )

        return sequenceCommand(
            runOnceCommand { Drive.pose = path.getSplit(0).get().getInitialPose(Drive.flipChoreoPaths).orElseThrow() + Transform2d(0.0.feet, -0.5.feet, Rotation2d.kZero) },
            cycle(0, flipTurret = false, resetOdometry = false),
            cycle(1),
            animateToPoseAndTurretCmd(Pose.generateScorePoseForTower(FieldManager.closestTower), 180.0.degrees),
            score(forceScore = true),
            stowFromScore(),
            Drive.driveAlongChoreoPath(path.getSplit(5).get())
        )
    }

}