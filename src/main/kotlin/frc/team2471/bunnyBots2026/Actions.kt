package frc.team2471.bunnyBots2026

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.GenericHID
import edu.wpi.first.wpilibj2.command.Command
import frc.team2471.bunnyBots2026.Extendavator.atSetpoint
import frc.team2471.bunnyBots2026.Extendavator.goToPoseWithTime
import org.team2471.frc.lib.control.commands.deadlineCommand
import org.team2471.frc.lib.control.commands.finallyRun
import org.team2471.frc.lib.control.commands.onlyRunWhileTrue
import org.team2471.frc.lib.control.commands.onlyRunWhileFalse
import org.team2471.frc.lib.control.commands.parallelCommand
import org.team2471.frc.lib.control.commands.runCommand
import org.team2471.frc.lib.control.commands.runOnceCommand
import org.team2471.frc.lib.control.commands.sequenceCommand
import org.team2471.frc.lib.control.commands.waitUntilCommand
import org.team2471.frc.lib.math.deadband
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asDegrees
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.inches
import org.team2471.frc.lib.units.meters
import org.team2471.frc.lib.util.isRedAlliance
import org.team2471.frc.lib.util.translation
import kotlin.math.absoluteValue

// note: get closest tower will be inaccurate because no apriltags, and that could mess up cone counting
fun aim(targetSupplier: () -> FieldManager.Tower = { FieldManager.closestTower }): Command {
//    fun getRelative() = targetSupplier.invoke().pose.minus(Drive.localizer.pose.translation)
    var lastDistance: Distance? = null
    return parallelCommand(
//        runCommand(Turret) {
//            val angle = getRelative().angle.measure
//            Turret.goToFieldCentricAngle(angle)
//        },
        Turret.pointTowardsTower(targetSupplier),
        sequenceCommand(
            waitUntilCommand {
                val limelightDistance = Vision.targetDistance
                if (Drive.useLimelights && limelightDistance != null) {
                    lastDistance = limelightDistance
                } else if (Drive.useAprilTags && !Drive.allCamerasDisconnected) {
                    lastDistance = Drive.localizer.pose.translation.getDistance(targetSupplier.invoke().pose).meters
                } else {
                    lastDistance = null
                }
                lastDistance != null && (lastDistance ?: Double.MAX_VALUE.feet) < 4.0.feet
            },
            Extendavator.animateToPoseCmd({ Pose.generateScorePoseForTower(targetSupplier.invoke(), Extendavator.MIN_EXTENSION_DIST) }),
            runCommand(Extendavator) {
                val limelightDistance = Vision.targetDistance
                if (Drive.useLimelights && limelightDistance != null) {
                    lastDistance = limelightDistance
                } else if (Drive.useAprilTags && !Drive.allCamerasDisconnected) {
                    lastDistance = Drive.localizer.pose.translation.getDistance(targetSupplier.invoke().pose).meters
                }

                val distance = lastDistance
                if (distance != null && distance < 4.0.feet) {
                    val pose = Pose.generateScorePoseForTower(targetSupplier.invoke(), distance)
                    Extendavator.goToPose(pose)
                    if ((distance - Extendavator.extensionDistance).absoluteValue() < 1.0.inches && distance < Extendavator.MAX_EXTENSION_DIST) {
                        OI.driverController.setRumble(GenericHID.RumbleType.kBothRumble, 0.3)
                    } else {
                        OI.driverController.setRumble(GenericHID.RumbleType.kBothRumble, 0.0)
                    }
                }
            }
        )
    ).onlyRunWhileTrue { (Vision.seesConeDebounced && Drive.useLimelights) || (Drive.useAprilTags && !Drive.allCamerasDisconnected) }.repeatedly().finallyRun{ OI.driverController.setRumble(GenericHID.RumbleType.kBothRumble, 0.0) }
}

fun staticAim(): Command = parallelCommand(
    runCommand(Extendavator) {
        Extendavator.goToPose(Pose.generateScorePoseForTower(FieldManager.closestTower, 30.0.inches).copy(pivotAngle = 0.0.degrees))
    },
    runCommand(Turret) {
        Turret.setRobotCentricSetpoint(Turret.closest90)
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

fun score(towerSupplier: () -> FieldManager.Tower = { FieldManager.closestTower }, forceScore: Boolean = false): Command {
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
            Extendavator.animateToPoseCmd {
                Pose(
                    startingSetpoint.elevatorHeight + 6.0.inches,
                    startingSetpoint.extensionDistance,
                    startingSetpoint.pivotAngle
                )
            },
        ).onlyRunWhileTrue { (OI.driveRightTrigger > 0.5 || forceScore) && Intake.hasPiece },
        runOnceCommand {
            towerSupplier().stackSize++
        },
        stowFromScore(!forceScore)
    )
}


fun stowFromScore(goToStow: Boolean = true, snapTurret: Boolean = true): Command = sequenceCommand(
    Extendavator.animateToPoseCmd({
        Pose(
            Pose.current.elevatorHeight,
            Extendavator.MIN_EXTENSION_DIST,
            if (goToStow) Pose.current.pivotAngle else Pose.DRIVE.pivotAngle
        )
    }),
    runOnceCommand {
        Intake.currentState = Intake.State.OFF
        if (goToStow) {
            Extendavator.stow()
        }
        if (snapTurret) {
            Turret.setRobotCentricSetpoint(Turret.closest90)
        }
    }
)


fun groundIntake(overrideTrigger: Double? = null, neverExit: Boolean = false): Command {
    return sequenceCommand(
        deadlineCommand(
            sequenceCommand(
                parallelCommand(
                    Extendavator.animateToPoseCmd(Pose.INTAKE_MIN),
                    runOnceCommand {
                        println("Ground Intake")
                        Intake.currentState = Intake.State.INTAKE
                    }
                ),
                deadlineCommand(
                    runCommand(Extendavator) {
                        var startingIntakePose = Pose.INTAKE_MIN
                        val endingIntakePose = Pose.INTAKE_MAX
                        val difference = endingIntakePose - startingIntakePose
                        val trigger = overrideTrigger ?: OI.driverController.leftTriggerAxis.deadband(0.25)
                        if (neverExit && trigger == 0.0) {
                            startingIntakePose = startingIntakePose.copy(extensionDistance = Extendavator.MIN_EXTENSION_DIST)
                        }
                        val intakePose = startingIntakePose + difference * trigger

                        Extendavator.goToPose(intakePose)
                        Intake.currentState = Intake.State.INTAKE
                    }.withTimeout(if (overrideTrigger != null && !neverExit) 0.5 else Double.MAX_VALUE)
                ),
                if (neverExit) {
                    runCommand {
                        Intake.currentState = if (OI.driverController.leftTriggerAxis.deadband(0.25) == 0.0) Intake.State.OFF else Intake.State.INTAKE
                    }
                } else {
                    runOnceCommand {}
                }
            ),
            if (overrideTrigger == null && !neverExit) {
                runCommand(Turret) {
                    Turret.setRobotCentricSetpoint(Turret.closest90)
                }
            } else {
                runOnceCommand {}
            }
        )
    ).finallyRun {
        Intake.currentState = Intake.State.OFF
        if (!neverExit) {
            Extendavator.stow()
        }
    }.onlyRunWhileFalse { if (Robot.isAutonomous) Intake.hasPieceDebounced else Intake.hasPiece }
}

fun flipCone(flipDirection: FlipDirection): Command {
    var startingTurretAngle = Turret.robotCentricPosition
    var closest90 = Turret.robotCentricPosition
    var doingForwardFlip = false
    return sequenceCommand(
        runOnceCommand(Turret) {
            startingTurretAngle = Turret.robotCentricPosition
            doingForwardFlip = flipDirection == FlipDirection.FORWARD
            println("Flipping cone ${flipDirection.name}")
        },
        parallelCommand(
            runCommand(Turret) {
                val splitTurretPosition = startingTurretAngle + 45.0.degrees
                closest90 = (splitTurretPosition.asDegrees - splitTurretPosition.asDegrees.mod(90.0)).degrees
                Turret.setRobotCentricSetpoint(closest90)
            }.until { Turret.atSetpoint },
            sequenceCommand(
                Extendavator.animateToPoseCmd(Pose.DRIVE),
            )
        ),
        if (flipDirection != FlipDirection.FORWARD) {
            sequenceCommand( // LEFT or RIGHT flip-
                Extendavator.animateToPoseCmd(Pose.FLIP_START),
                animateToPoseAndTurretCmd(Pose.FLIP_END, { closest90 + 30.0.degrees * flipDirection.sign }),
                Extendavator.animateToPoseCmd(Pose.DRIVE),
                runCommand(Turret) {
                    Turret.setRobotCentricSetpoint(closest90 + 15.0.degrees * flipDirection.sign)
                }.until { Turret.atSetpoint },
            )
        } else { // FORWARD flip
            deadlineCommand(
                sequenceCommand(
                    Extendavator.animateToPoseCmd(Pose.FLIP_FORWARD_SETUP),
                    Extendavator.animateToPoseCmd(Pose.FLIP_FORWARD_SETUP_TWO),
                    Extendavator.animateToPoseCmd(Pose.FLIP_FORWARD_MAX),
                    Extendavator.animateToPoseCmd(Pose.FLIP_FORWARD_MIN),
                ),
                runCommand(Turret) {
                    Turret.setRobotCentricSetpoint(closest90)
                }
            )
        },
        deadlineCommand(
            groundIntake(if (flipDirection == FlipDirection.FORWARD) 1.0 else 0.75),
            runCommand(Turret) {
                doingForwardFlip = false
                Turret.setRobotCentricSetpoint(closest90 + 15.0.degrees * flipDirection.sign)
            }
        ),
    ).finallyRun {
        Turret.setRobotCentricSetpoint(closest90)
        Extendavator.stow()
        doingForwardFlip = false
    }.onlyRunWhileFalse { Intake.hasPiece && !doingForwardFlip }
}

enum class FlipDirection(val sign: Double) {
    RIGHT(1.0),
    LEFT(-1.0),
    FORWARD(0.0)
}

fun animateToPoseAndTurretGoToPoseCmd(pose: Pose, turretRobotCentricAngle: Angle) = runCommand(Extendavator, Turret) {
    val maxTime = Extendavator.calculateAnimationTime(pose)
    Extendavator.goToPoseWithTime(pose, maxTime)
    Turret.setRobotCentricSetpoint(turretRobotCentricAngle)
}.until { atSetpoint && Turret.atSetpoint }

fun animateToPoseAndTurretCmd(pose: Pose, turretRobotCentricAngle: Angle) = animateToPoseAndTurretCmd(pose, { turretRobotCentricAngle })
fun animateToPoseAndTurretCmd(pose: Pose, turretRobotCentricAngle: () -> Angle) = animateToPoseAndTurretCmd({ pose }, turretRobotCentricAngle)

fun animateToPoseAndTurretCmd(pose: () -> Pose, turretRobotCentricAngle: () -> Angle): Command = runCommand(Extendavator, Turret) {
    val turretRobotCentricAngle = turretRobotCentricAngle()
    val pose = pose()
    val maxTime = Extendavator.calculateAnimationTimeWithTurret(pose, turretRobotCentricAngle)
    goToPoseWithTime(pose, maxTime)
    Turret.goToRobotCentricAngleWithTime(turretRobotCentricAngle, maxTime)
}.until { atSetpoint && Turret.atSetpoint }


fun turretSnapJoystickClosest45() = runCommand(Turret) {
    val rightStickAngle = Rotation2d(OI.driverController.rightX, -OI.driverController.rightY).measure * if (isRedAlliance) -1.0 else 1.0
    val robotCentricSetpointAngle = rightStickAngle - Drive.heading.measure - 90.0.degrees
    val splitPosition = robotCentricSetpointAngle + 45.0.degrees

    Turret.setRobotCentricSetpoint((splitPosition.asDegrees - splitPosition.asDegrees.mod(90.0)).degrees)
}

fun bunnyIntake() = parallelCommand(
    Extendavator.animateToPoseCmd(Pose.BUNNY),
    runCommand {
        Intake.currentState = Intake.State.INTAKE
    }.onlyRunWhileTrue { !Intake.hasPiece }.finallyRun { Intake.currentState = Intake.State.OFF }
)

fun gamebreaker(): Command {
    var towerID = if (isRedAlliance) 6 else 8
    var scoreAngle = 0.0.degrees
    var gamebreakerAngle = 160.0.degrees
    return parallelCommand(
        sequenceCommand(
            runOnceCommand {
                println("Gamebreaker. isRed $isRedAlliance")
                towerID = if (isRedAlliance) 6 else 8
            },
            parallelCommand(
                runCommand(Turret) {
                    gamebreakerAngle = if (isRedAlliance) {
                        -20.0.degrees
                    } else {
                        -160.0.degrees
                    }
                    scoreAngle = Turret.findClosest90(gamebreakerAngle - Drive.heading.measure) + 180.0.degrees + Extendavator.gamebreakerOffset
                    Turret.setFieldCentricSetpoint(gamebreakerAngle)
                },
                groundIntake(null, true)
            ).onlyRunWhileTrue { !Intake.hasPiece }.finallyRun { println("Intake piece") },
            Extendavator.animateToPoseCmd({
                val pose = Pose.generateScorePoseForTower(towerID, Extendavator.MIN_EXTENSION_DIST)
                pose.copy(pivotAngle = Pose.DRIVE.pivotAngle)
            }).finallyRun { println("Elevator up") },
            runCommand(Turret) {
                Turret.setRobotCentricSetpoint(scoreAngle)
            }.until { Turret.atSetpoint }.finallyRun { println("Turret Rotate") },
            parallelCommand(
                Extendavator.animateToPoseCmd {
                    val pose = Pose.generateScorePoseForTower(towerID, 29.0.inches)
                    pose.copy(pivotAngle = 0.0.degrees)
                },
                runCommand(Turret) {
                    Turret.setRobotCentricSetpoint(scoreAngle)
                }.until { Turret.atSetpoint && Extendavator.atSetpoint }
            ).finallyRun { println("Score Pose") },
            deadlineCommand(
                score({ FieldManager.getTowerFromID(towerID)}, true),
                runCommand(Turret) {
                    Turret.setRobotCentricSetpoint(scoreAngle)
                }
            ).finallyRun { println("Scored") },
            runCommand(Turret) {
                Turret.setRobotCentricSetpoint(gamebreakerAngle)
            }.until { Turret.atSetpoint }.finallyRun { println("Rotate back") },
        ).repeatedly(),
        runCommand(Drive) {
            val joystickPower = Drive.getJoystickPercentageSpeeds()
            if (joystickPower.translation.norm > 0.01 || joystickPower.omegaRadiansPerSecond.absoluteValue > 0.01) {
                Drive.drivePercentage(joystickPower)
            } else {
                Drive.xPose()
            }
        }
    )
}

enum class GamebreakerCorner {
    LEFT,
    RIGHT
}