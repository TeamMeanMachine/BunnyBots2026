package frc.team2471.bunnyBots2026

import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.tan
import org.team2471.frc.lib.vision.limelight.LimelightHelpers
import kotlin.math.sqrt

object Vision {
    val SPACING = 1.0.feet

    val blueLimelight: ConeLimelight = ConeLimelight("limelight-intake")
    val redLimelight: ConeLimelight = ConeLimelight("limelight-left")

    val seesCone: Boolean get() = blueLimelight.hasTarget || redLimelight.hasTarget
    val bothSeeCone: Boolean get() = blueLimelight.hasTarget && redLimelight.hasTarget && isPipelineBoth()

    val averageYawToTarget: Angle get() = (blueLimelight.yawToTarget + redLimelight.yawToTarget) * 0.5


    init {
        setPipelineBoth()
    }


    fun getTargetDistance(): Distance? {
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


    fun setPipelineBoth() {
        redLimelight.setPipelineRed()
        blueLimelight.setPipelineBlue()
    }

    fun setPipelineRed() {
        redLimelight.setPipelineRed()
        blueLimelight.setPipelineRed()
    }

    fun setPipelineBlue() {
        redLimelight.setPipelineBlue()
        blueLimelight.setPipelineBlue()
    }

    fun setPipelineWhite() {
        redLimelight.setPipelineWhite()
        blueLimelight.setPipelineWhite()
    }

    fun isPipelineBoth(): Boolean {
        return redLimelight.getPipeline() == Pipeline.RED && blueLimelight.getPipeline() == Pipeline.BLUE
    }


    fun setPipelineStereo() {
        if (isPipelineBoth()) {
            if (redLimelight.hasTarget) {
                setPipelineRed()
            } else if (blueLimelight.hasTarget) {
                setPipelineBlue()
            } else {
                setPipelineBoth()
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