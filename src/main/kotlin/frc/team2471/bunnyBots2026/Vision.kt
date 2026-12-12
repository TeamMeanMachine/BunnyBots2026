package frc.team2471.bunnyBots2026

import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj2.command.SubsystemBase
import org.littletonrobotics.junction.AutoLogOutput
import org.team2471.frc.lib.units.asFeet
import org.team2471.frc.lib.units.asMeters
import org.team2471.frc.lib.units.asRotation2d
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.inches
import org.team2471.frc.lib.units.tan
import org.team2471.frc.lib.vision.limelight.LimelightHelpers
import kotlin.math.hypot

object Vision: SubsystemBase() {
    val CAMERA_SPACING = 1.0.feet
    val DISTANCE_FUDGE = 2.0.inches

    val rightLimelight: ConeLimelight = ConeLimelight("limelight-right")
    val leftLimelight: ConeLimelight = ConeLimelight("limelight-left")

    @get:AutoLogOutput(key = "Vision/seesCone")
    val seesCone: Boolean get() = rightLimelight.hasTarget || leftLimelight.hasTarget

    private val seesConeDebouncer: Debouncer = Debouncer(0.5, Debouncer.DebounceType.kFalling)

    @get:AutoLogOutput(key = "Vision/seesConeDebounced")
    val seesConeDebounced get() = seesConeDebouncer.calculate(seesCone)

    @get:AutoLogOutput(key = "Vision/bothSeeSameCone")
    val bothSeeSameCone: Boolean get() = bothSeeCone && !isPipelineRedBlue
    @get:AutoLogOutput(key = "Vision/bothSeeCone")
    val bothSeeCone: Boolean get() = rightLimelight.hasTarget && leftLimelight.hasTarget

    @get:AutoLogOutput(key = "Vision/isPipelineRedBlue")
    val isPipelineRedBlue: Boolean get() = leftLimelight.currentPipeline == Pipeline.RED && rightLimelight.currentPipeline == Pipeline.BLUE

    @get:AutoLogOutput(key = "Vision/averageYawToTarget")
    val averageYawToTarget: Angle? get() {
        return if (seesCone) {
            if (bothSeeCone) {
                if (isPipelineRedBlue) {
                    // Both see different color cones, pick the cam with highest cone.  TODO: INVERT IF WHEN WE ARE INTAKING
                    val leftPitch = leftLimelight.pitchToTarget
                    val rightPitch = rightLimelight.pitchToTarget
                    if (leftPitch > rightPitch) {
                        leftLimelight.yawToTarget
                    } else {
                        rightLimelight.yawToTarget
                    }
                } else {
                    rightLimelight.yawToTarget.asRotation2d.interpolate(leftLimelight.yawToTarget.asRotation2d, 0.5).measure
                }
            } else {
                if (leftLimelight.hasTarget) {
                    leftLimelight.yawToTarget
                } else {
                    rightLimelight.yawToTarget
                }
            }
        } else {
            null
        }
    }


    @get:AutoLogOutput(key = "Vision/targetDistance")
    val targetDistance: Distance? get() {
        if (!bothSeeSameCone) return null

        // Assumes WPILib convention (CCW positive): right camera has a larger yaw than left camera
        val tanLeft = leftLimelight.yawToTargetNoCrosshair.tan()
        val tanRight = rightLimelight.yawToTargetNoCrosshair.tan()
        val tanDiff = tanRight - tanLeft

        // Filter out parallel or diverging rays (noise / seeing different targets)
        if (tanDiff <= 1e-4) return null

        val x = CAMERA_SPACING / tanDiff
        val y = x * (tanLeft + tanRight) * 0.5

        return hypot(x.asFeet, y.asFeet).feet + DISTANCE_FUDGE // or SPACING * hypot(1.0, (tanLeft + tanRight) * 0.5) / tanDiff
    }



    @get:AutoLogOutput(key = "Vision/targetRobotRelativeTranslation")
    val targetRobotRelativeTranslation: Translation2d?
        get() {
            val targetDistance = targetDistance
            val averageYawToTarget = averageYawToTarget
            return if (targetDistance != null && averageYawToTarget != null) {
                Translation2d(targetDistance.asMeters, averageYawToTarget.asRotation2d)
            } else {
                null
            }
        }


    init {
        setPipelinesRedBlue()
    }


    fun setPipelinesRedBlue() {
        leftLimelight.setPipelineRed()
        rightLimelight.setPipelineBlue()
    }

    fun setPipelinesRed() {
        leftLimelight.setPipelineRed()
        rightLimelight.setPipelineRed()
    }

    fun setPipelinesBlue() {
        leftLimelight.setPipelineBlue()
        rightLimelight.setPipelineBlue()
    }

    fun setPipelinesWhite() {
        leftLimelight.setPipelineWhite()
        rightLimelight.setPipelineWhite()
    }

    fun setPipelines(pipeline: Pipeline) {
        leftLimelight.setPipeline(pipeline)
        rightLimelight.setPipeline(pipeline)
    }


    fun setPipelinesStereo() {
        if (isPipelineRedBlue) {
            if (bothSeeCone) {
                if (leftLimelight.pitchToTarget > rightLimelight.pitchToTarget) {
                    setPipelines(leftLimelight.currentPipeline)
                } else {
                    setPipelines(rightLimelight.currentPipeline)
                }
            } else {
                if (leftLimelight.hasTarget) {
                    setPipelinesRed()
                } else if (rightLimelight.hasTarget) {
                    setPipelinesBlue()
                }
            }
        }
    }


    class ConeLimelight(
        val cameraName: String,
    ) {
        val hasTarget: Boolean get() = LimelightHelpers.getTV(cameraName)//NetworkTableInstance.getDefault().getTable("limelight-intake").getEntry("tv").getBoolean(false)
        val yawToTarget: Angle get() = LimelightHelpers.getTX(cameraName).degrees//NetworkTableInstance.getDefault().getTable("limelight-intake").getEntry("tx").getDouble(0.0)
        val yawToTargetNoCrosshair: Angle get() = LimelightHelpers.getTXNC(cameraName).degrees
        // Invert TY because cameras are upside down
        val pitchToTarget: Angle get() = -LimelightHelpers.getTY(cameraName).degrees//NetworkTableInstance.getDefault().getTable("limelight-intake").getEntry("tx").getDouble(0.0)

        val currentPipeline: Pipeline get() = when (LimelightHelpers.getCurrentPipelineIndex(cameraName).toInt()) {
            Pipeline.RED.ordinal -> Pipeline.RED
            Pipeline.BLUE.ordinal -> Pipeline.BLUE
            Pipeline.WHITE.ordinal -> Pipeline.WHITE
            else -> Pipeline.RED
        }

        fun setPipelineRed() {
            setPipeline(Pipeline.RED)
        }

        fun setPipelineBlue() {
            setPipeline(Pipeline.BLUE)
        }

        fun setPipelineWhite() {
            setPipeline(Pipeline.WHITE)
        }


        fun setPipeline(color: Pipeline) {
            setPipeline(color.ordinal)
        }

        fun setPipeline(idx: Int) {
            LimelightHelpers.setPipelineIndex(cameraName, idx)
        }
    }


    enum class Pipeline {
        RED, // Index 0
        BLUE, // Index 1
        WHITE // Index 2
    }
}