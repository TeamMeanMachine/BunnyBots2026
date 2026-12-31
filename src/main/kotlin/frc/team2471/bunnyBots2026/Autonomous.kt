package frc.team2471.bunnyBots2026

import choreo.util.ChoreoAllianceFlipUtil
import org.team2471.frc.lib.autonomous.Autonomi
import org.team2471.frc.lib.autonomous.auto.AutoRoutine
import org.team2471.frc.lib.autonomous.test.TestRoutine
import org.team2471.frc.lib.commands.command
import org.team2471.frc.lib.commands.onlyWhile
import org.team2471.frc.lib.commands.periodicTimeout
import org.team2471.frc.lib.commands.priority
import org.team2471.frc.lib.commands.unaryPlus
import org.team2471.frc.lib.math.round
import org.team2471.frc.lib.swerve.mirrorX
import org.team2471.frc.lib.swerve.mirrorY
import org.team2471.frc.lib.swerve.rotateAround
import org.wpilib.command3.Command
import org.wpilib.command3.Scheduler
import org.wpilib.hardware.hal.RobotMode


object Autonomous: Autonomi() {

//    val paths: MutableMap<String, Trajectory<SwerveSample>> = findChoreoPaths()  <-- already inside Autonomi

//            addOption("8 Foot Straight", AutoCommand(eightFootStraight()))
////            addOption("6x6 Square", AutoCommand(squarePathTest()))
//            addOption("Three Cone Left", AutoCommand(threeCone(), { paths["ThreeConeLeft"]!!.mirrorY(false).getInitialPose(Drive.flipChoreoPaths).get() })) // + IN_WALL_OFFSET }))
//            addOption("Three Cone Right", AutoCommand(threeCone(true), { paths["ThreeConeRight"]!!.mirrorY(true).getInitialPose(Drive.flipChoreoPaths).get() })) // + IN_WALL_OFFSET }))

    /** All auto routines for Autonomous mode. Gets registered as an OpMode. [org.team2471.frc.lib.autonomous.auto.AutoOpMode] */
    override val autos: List<AutoRoutine> = listOf(
        // AutoRoutine( Name, Command, { DisabledPeriodicLoop } )
        // AutoRoutine("My Cool Auto", myCoolAutoCommand(), { Drive.setInitialChoreoSample(paths["myCoolPath"]?.mirrorY(false)) })
        AutoRoutine("Eight Foot Straight", eightFootStraight()),
        AutoRoutine("Square Path Test", squarePathTest()),
        AutoRoutine("Three Cone Left", threeCone(false)) { Drive.setInitialChoreoSample(paths["ThreeConeLeft"]!!.mirrorY(false)) },
        AutoRoutine("Three Cone Right", threeCone(true)) { Drive.setInitialChoreoSample(paths["ThreeConeRight"]!!.mirrorY(true)) },
        AutoRoutine("Print for 20 seconds", printFor20Seconds()),
    )



    /** All test routines for Utility mode. Gets registered as an OpMode. */
    override val tests: List<TestRoutine> = listOf(
        // TestRoutine( Name, Command, { initFunction } )
        TestRoutine("Drive Set Angle Offsets", Drive.setAngleOffsets(), { Robot.disableAllDefaultCommands() }),
//        TestRoutine("Drive Velocity Volt Test", Drive.velocityVoltTest(), { Robot.disableAllDefaultCommands() }),
//        TestRoutine("Drive L/R Static FF Test", Drive.leftRightStaticFFTest(), { Robot.disableAllDefaultCommands() }),
//        TestRoutine("Drive Slip Current Test", Drive.slipCurrentTest(), { Robot.disableAllDefaultCommands() }),
//        TestRoutine("JoystickTest", joystickTest()),
        //            addOption("Drive Translation SysId ALL", Drive.sysIDTranslationAll())
//            addOption("Drive Rotation SysId ALL", Drive.sysIDRotationAll())
//            addOption("Drive Steer SysId ALL", Drive.sysIDSteerAll())
//            addOption("Set Angle Offsets", Drive.setAngleOffsets())
    )



    /** Warmup function for speeding up auto loop times. Runs when selected auto changes. */
    override val warmupFunction: () -> Unit = {
        println("scheduling auto warmup")
        Scheduler.getDefault().schedule(warmupDriveAlongPath())
        println("finished scheduling auto warmup")
    }

    init {
        println("Autonomous init. Path count: ${paths.size} Auto count: ${autos.size} Test count: ${tests.size}")

        // Override choreo red/blue alliance flipper type, this is used a lot in SwerveDrive. (Usually FRC_CURRENT)
        // Used if the field is mirrored/rotated differently than what choreo thinks.
        // In cases where the in-season field red/blue reflection is different from offseason comps w/ different fields like BunnyBots
        ChoreoAllianceFlipUtil.setFlipper(ChoreoAllianceFlipUtil.Flipper.FRC_CURRENT)
    }

    fun addOpModes() {
        // Convert AutoRoutines to AutoOpModeSuppliers
        autos.toAutoOpModeSuppliers().forEach {
            println("Auto: ${it.name}")
            Robot.addOpMode(RobotMode.AUTONOMOUS, it.name, it.opModeSupplier) // Add autos to driver station
        }

        tests.toTestOpModeSuppliers().forEach { // Add Tests/Utility OpModes.
            println("Test: ${it.name}")
            Robot.addOpMode(RobotMode.UTILITY, it.name, it.opModeSupplier)
        }

        Robot.publishOpModes() // Publish cached OpModes to Driver Station. (This is most important)
    }

    /** Autonomous commands */

    private fun printFor20Seconds() = command("printFor20Seconds", Drive) {
        println("starting printFor20Seconds")
        periodicTimeout(20.0) {
            println("dt time: ${it.round(2)}")
        }
        println("finished")
    }

    private fun eightFootStraight() = command("eightFootStraight", Drive) {
        +Drive.driveAlongChoreoPathCmd(paths["eightFoot"]!!, resetOdometry = true)
    }

    private fun squarePathTest() = command("squarePathTest", Drive) {
        +Drive.driveAlongChoreoPathCmd(paths["square"]!!, resetOdometry = true)
    }

    fun threeCone(flipSide: Boolean = false): Command {
//        val path = (if (flipSide) paths["ThreeConeRight"] else paths["ThreeConeLeft"])!!.mirrorY(flipSide) TODO: RECODE
//
////        println("Path splits: ${path.splits()}}")
//
//        fun scorePoseCmd() = animateToPoseAndTurretGoToPoseCmd(Pose.generateScorePoseForTower(FieldManager.closestTower, 30.0.inches).copy(pivotAngle = 0.0.degrees), (if (flipSide) -180.0 else 172.0).degrees)
//
//        fun cycle(cycleIdx: Int, intakeTurretAngle: Angle = if (flipSide) 90.0.degrees else -90.0.degrees): Command = sequenceCommand(
//            scorePoseCmd(),
//            score(forceScore = true),
//            runOnceCommand(Turret) { Turret.setRobotCentricSetpoint(intakeTurretAngle)},
//            parallelCommand(
//                Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2 + 1).get(), poseSupplier = { Drive.pose }),
//                sequenceCommand(
//                    waitCommand(0.4),
//                    stowFromScore(snapTurret = false)
//                )
//            ),
//            groundIntake(1.0),
//            parallelCommand(
//                Drive.driveAlongChoreoPath(path.getSplit(cycleIdx * 2 + 2).get(), poseSupplier = { Drive.pose }),
//                sequenceCommand(
//                    waitCommand(0.4),
//                    animateToPoseAndTurretGoToPoseCmd(Pose.generateScorePoseForTower(FieldManager.closestTower, 0.0.inches).copy(pivotAngle = Pose.DRIVE.pivotAngle), (if (flipSide) -180.0 else 172.0).degrees),
//                    scorePoseCmd()
//                )
//            )
//        )
//
//        return sequenceCommand(
////            runOnce {
////                Drive.pose = path.getInitialPose(Drive.flipChoreoPaths).get()
////            },
//            parallelCommand(
//                scorePoseCmd(),
//                Drive.driveAlongChoreoPath(path.getSplit(0).get(), poseSupplier = { Drive.pose })
//            ),
//            cycle(0),
//            cycle(1, 0.0.degrees),
//            scorePoseCmd(),
//            score(forceScore = true),
//            parallelCommand(
//                stowFromScore(),
//                Drive.driveAlongChoreoPath(path.getSplit(5).get(), poseSupplier = { Drive.pose })
//            )
//        )
        return command("threeCone") {}
    }

    fun warmupDriveAlongPath() = command("Warmup Drive Along Path", Drive) {
        val warmupPath = paths["eightFoot"]!!.mirrorY(true).mirrorX(true).rotateAround(true).flipped()
        await(Drive.driveAlongChoreoPathCmd(warmupPath.getSplit(0).get(), exitSupplier = { percent, error -> percent >= 1.0 || Robot.isEnabled}))
        println("Auto Warmup DONE")
    }.priority(Command.LOWEST_PRIORITY + 1).onlyWhile { Robot.isDisabled }
}