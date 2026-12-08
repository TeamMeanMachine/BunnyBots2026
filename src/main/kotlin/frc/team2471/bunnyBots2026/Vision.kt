package frc.team2471.bunnyBots2026

import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.asRotation2d
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.tan
import org.team2471.frc.lib.units.wrap
import org.team2471.frc.lib.vision.limelight.LimelightHelpers
import kotlin.math.sqrt

object Vision {
    val SPACING = 1.0.feet

    val blueLimelight: ConeLimelight = ConeLimelight("limelight-intake")
    val redLimelight: ConeLimelight = ConeLimelight("limelight-left")

    val seesCone: Boolean get() = blueLimelight.hasTarget || redLimelight.hasTarget
    val bothSeeCone: Boolean get() = blueLimelight.hasTarget && redLimelight.hasTarget && isPipelineRedBlue

    val isPipelineRedBlue: Boolean get() = redLimelight.getPipeline() == Pipeline.RED && blueLimelight.getPipeline() == Pipeline.BLUE

    val averageYawToTarget: Angle? get() {
        return if (seesCone) {
            if (bothSeeCone) {
                if (isPipelineRedBlue) {
                    // if you see a red cone with one and a blue cone with the other, it doesn't make sense to get the average because the cones are different
                    null
                } else {
                    blueLimelight.yawToTarget.asRotation2d.interpolate(redLimelight.yawToTarget.asRotation2d, 0.5).measure
                }
            } else {
                if (redLimelight.hasTarget) {
                    redLimelight.yawToTarget
                } else {
                    blueLimelight.yawToTarget
                }
            }
        } else {
            null
        }
    }


    val targetDistance: Distance? get() {
        if (bothSeeCone) {
            if (redLimelight.yawToTarget == blueLimelight.yawToTarget) return Double.POSITIVE_INFINITY.feet

            val tan1 = redLimelight.yawToTarget.tan()
            val tan2 = blueLimelight.yawToTarget.tan()

            val sum = tan1 + tan2
            val prod = tan1 * tan2

            val outside = (SPACING / (tan2 - tan1)).absoluteValue() * 0.5
            val inside = sqrt(sum * sum + 4.0 * prod * prod)

            return outside * inside
        } else {
            return null
        }
    }


    init {
        setPipelinesRedBlue()
    }


    fun setPipelinesRedBlue() {
        redLimelight.setPipelineRed()
        blueLimelight.setPipelineBlue()
    }

    fun setPipelinesRed() {
        redLimelight.setPipelineRed()
        blueLimelight.setPipelineRed()
    }

    fun setPipelinesBlue() {
        redLimelight.setPipelineBlue()
        blueLimelight.setPipelineBlue()
    }

    fun setPipelinesWhite() {
        redLimelight.setPipelineWhite()
        blueLimelight.setPipelineWhite()
    }


    fun setPipelinesStereo() {
        if (isPipelineRedBlue) {
            if (redLimelight.hasTarget) {
                setPipelinesRed()
            } else if (blueLimelight.hasTarget) {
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