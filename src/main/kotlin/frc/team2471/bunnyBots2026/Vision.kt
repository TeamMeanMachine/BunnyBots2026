package frc.team2471.bunnyBots2026

import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import org.littletonrobotics.junction.AutoLogOutput
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asMeters
import org.team2471.frc.lib.units.asRotation2d
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.tan
import org.team2471.frc.lib.vision.limelight.LimelightHelpers
import kotlin.math.sqrt

object Vision {
    val SPACING = 1.0.feet

    val rightLimelight: ConeLimelight = ConeLimelight("limelight-right")
    val leftLimelight: ConeLimelight = ConeLimelight("limelight-left")

    val seesCone: Boolean get() = rightLimelight.hasTarget || leftLimelight.hasTarget
    val bothSeeCone: Boolean get() = rightLimelight.hasTarget && leftLimelight.hasTarget && isPipelineRedBlue

    val isPipelineRedBlue: Boolean get() = leftLimelight.getPipeline() == Pipeline.RED && rightLimelight.getPipeline() == Pipeline.BLUE

    val averageYawToTarget: Angle? get() {
        return if (seesCone) {
            if (bothSeeCone) {
                if (isPipelineRedBlue) {
                    // if you see a red cone with one and a blue cone with the other, it doesn't make sense to get the average because the cones are different
                    null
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


    val targetDistance: Distance? get() {
        if (bothSeeCone) {
            if (leftLimelight.yawToTarget == rightLimelight.yawToTarget) return Double.POSITIVE_INFINITY.feet

            val tan1 = leftLimelight.yawToTarget.tan()
            val tan2 = rightLimelight.yawToTarget.tan()

            val sum = tan1 + tan2
            val prod = tan1 * tan2

            val outside = (SPACING / (tan2 - tan1)).absoluteValue() * 0.5
            val inside = sqrt(sum * sum + 4.0 * prod * prod)

            return outside * inside
        } else {
            return null
        }
    }

    @get:AutoLogOutput(key = "Vison/targetRobotRelativeTranslation")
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


    fun setPipelinesStereo() {
        if (isPipelineRedBlue) {
            if (leftLimelight.hasTarget) {
                setPipelinesRed()
            } else if (rightLimelight.hasTarget) {
                setPipelinesBlue()
            }
        }
    }


    class ConeLimelight(
        val cameraName: String,
    ) {
        val hasTarget: Boolean get() = LimelightHelpers.getTV(cameraName)//NetworkTableInstance.getDefault().getTable("limelight-intake").getEntry("tv").getBoolean(false)
        val yawToTarget: Angle get() = LimelightHelpers.getTX(cameraName).degrees//NetworkTableInstance.getDefault().getTable("limelight-intake").getEntry("tx").getDouble(0.0)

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

        fun getPipeline(): Pipeline {
            return when (LimelightHelpers.getCurrentPipelineIndex(cameraName).toInt()) {
                Pipeline.RED.ordinal -> Pipeline.RED
                Pipeline.BLUE.ordinal -> Pipeline.BLUE
                Pipeline.WHITE.ordinal -> Pipeline.WHITE
                else -> Pipeline.RED
            }
        }
    }


    enum class Pipeline {
        RED, // Index 0
        BLUE, // Index 1
        WHITE // Index 2
    }
}