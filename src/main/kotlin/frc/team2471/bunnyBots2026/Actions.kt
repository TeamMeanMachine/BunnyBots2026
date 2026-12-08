package frc.team2471.bunnyBots2026

import edu.wpi.first.wpilibj2.command.Command
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.control.commands.onlyRunWhileTrue
import org.team2471.frc.lib.control.commands.onlyRunWhileFalse
import org.team2471.frc.lib.control.commands.parallelCommand
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.control.commands.waitUntilCommand
import org.team2471.frc.lib.math.deadband
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.inches

// note: get closest tower will be inaccurate because no apriltags, and that could mess up cone counting
fun aim(targetSupplier: () -> FieldManager.Tower = { FieldManager.closestTower }): Command {
//    fun getRelative() = targetSupplier.invoke().pose.minus(Drive.localizer.pose.translation)
    return parallelCommand(
//        runCommand(Turret) {
//            val angle = getRelative().angle.measure
//            Turret.goToFieldCentricAngle(angle)
//        },
        Turret.pointTowardsLimelightTarget(),
        sequenceCommand(
            waitUntilCommand {
                val dist = Vision.targetDistance
                dist != null && dist < 4.0.feet
            },
            Extendavator.animateToPoseCmd(Pose.SCORE_BASE),
            runCommand(Extendavator) {
                val distance = Vision.targetDistance
                if (distance != null && distance < 4.0.feet) {
                    val pose = Pose.generateScorePoseForTower(targetSupplier.invoke(), distance)
                    Extendavator.goToPose(pose)
                } else {
                    Extendavator.goToPose(Pose.SCORE_BASE)
                }
            }
        )
    ).onlyRunWhileTrue { Vision.seesCone }.repeatedly().finallyRun {
        Extendavator.stow()
    }
}

fun staticAim(): Command = parallelCommand(
    Extendavator.animateToPoseCmd(Pose.SCORE_BASE),
    runCommand(Turret) {
        Turret.robotCentricSetpoint = 0.0.degrees
    }
)


//fun lineUp(targetSupplier: () -> FieldManager.Tower = { FieldManager.closestTower }): Command {
//    fun getLineUpHeading(): Rotation2d {
//        return Drive.heading
////        val towerTranslation = targetSupplier().pose
////        val currentTranslation = Drive.localizer.pose.translation
////        val angleToTower = currentTranslation.angleTo(towerTranslation).asRotation2d
////        val headingError = (angleToTower - Drive.heading).rotations
////        return angleToTower - (round(headingError * 4.0) / 4.0).rotations.asRotation2d
//    }
//
//    return parallelCommand(
//        aim(targetSupplier),
//        Drive.joystickDriveAlongCircle({ targetSupplier().pose }, FieldManager.lineupRadius, ::getLineUpHeading, { Drive.localizer.pose }) // ::getLineUpPose is the same as { getLineUpPose() }
//    )
//}

//fun simpleLineUpAndAim(towerSupplier: () -> FieldManager.Tower = { FieldManager.closestTower }): Command {
//    var tower = towerSupplier()
//    var distanceFromTower = Double.MAX_VALUE.inches
//    var lineupPose = Pose2d()
//    return sequenceCommand(
//        runOnceCommand {
//            tower = towerSupplier()
//            distanceFromTower = Double.MAX_VALUE.inches
//            lineupPose = Drive.calculateLineupPoseToTower(tower)
//            println("simple line up. Tower id ${tower.id} pose ${tower.pose} lineup $lineupPose")
//        },
//        parallelCommand(
//            runCommand(Extendavator) {
//                Extendavator.goToPose(Pose.generateScorePoseForTower(tower))
//            }.beforeWaitUntil { distanceFromTower < 1.0.feet },
//            Drive.driveToAutopilotPoint({ lineupPose }, { Drive.localizer.pose },
//                earlyExit = { robotPose, target ->
//                    distanceFromTower = (target.reference - robotPose).translation.norm.meters
//                    Drive.autoPilot.atTarget(robotPose, target)
//                })
//        )
//    )
//}

fun score(towerSupplier: () -> FieldManager.Tower = { FieldManager.closestTower }): Command {
    var startingSetpoint = Extendavator.poseSetpoint
    return sequenceCommand(
        runOnceCommand {
            startingSetpoint = Extendavator.poseSetpoint
            Intake.currentState = Intake.State.FORCEOFF
        },
        parallelCommand(
            runCommand {
                Intake.currentState = Intake.State.SPIT
            },
            Extendavator.animateToPoseCmd(Pose(startingSetpoint.elevatorHeight + 4.0.inches, startingSetpoint.extensionDistance, startingSetpoint.pivotAngle)),
        ).onlyRunWhileFalse { OI.driveRightTrigger < 0.5 },
        Extendavator.animateToPoseCmd(Pose(Pose.current.elevatorHeight, Extendavator.MIN_EXTENSION_DIST, Pose.current.pivotAngle)),
        runOnceCommand {
            Intake.currentState = Intake.State.OFF
            towerSupplier().stackSize++
            Extendavator.stow()
        }
    )
}

fun groundIntake(): Command {
    return sequenceCommand(
        parallelCommand(
            Extendavator.animateToPoseCmd(Pose.INTAKE_MIN),
            runOnceCommand {
                println("Ground Intake")
                Intake.currentState = Intake.State.INTAKE
            }
        ),
        runCommand(Extendavator) {
            val startingIntakePose = Pose.INTAKE_MIN
            val endingIntakePose = Pose.INTAKE_MAX
            val difference = endingIntakePose - startingIntakePose
            val intakePose = startingIntakePose + difference * OI.driverController.leftTriggerAxis.deadband(0.25)

            Extendavator.goToPose(intakePose)
            Intake.currentState = Intake.State.INTAKE
        }
    ).finallyRun {
        Intake.currentState = Intake.State.OFF
        Extendavator.stow()
    }.onlyRunWhileFalse { Intake.hasPiece }
}