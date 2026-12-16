package frc.team2471.bunnyBots2026

import edu.wpi.first.math.filter.Debouncer
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.Timer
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

    @get:AutoLogOutput(key = "Vision/seesConeDebounced")
    val seesConeDebounced get() = rightLimelight.hasTargetDebounced || leftLimelight.hasTargetDebounced

    @get:AutoLogOutput(key = "Vision/bothSeeSameCone")
    val bothSeeSameCone: Boolean get() = bothSeeCone && !isCycling
    @get:AutoLogOutput(key = "Vision/bothSeeCone")
    val bothSeeCone: Boolean get() = rightLimelight.hasTarget && leftLimelight.hasTarget


    @get:AutoLogOutput(key = "Vision/bothSeeConeDebounced")
    val bothSeeConeDebounced: Boolean get() = rightLimelight.hasTargetDebounced && leftLimelight.hasTargetDebounced

    @get:AutoLogOutput(key = "Vision/isCycling")
    val isCycling: Boolean get() = visionState == VisionState.CYCLE

    @get:AutoLogOutput(key = "Vision/averageYawToTarget")
    val averageYawToTarget: Angle? get() {
        return if (seesCone) {
            if (bothSeeCone) {
                if (isCycling) {
                    // Both see different color cones, pick the cam with highest cone.  TODO: PICK ALLIANCE COLOR WHEN INTAKING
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

    @get:AutoLogOutput(key = "Vision/visionState")
    var visionState: VisionState = VisionState.CYCLE
    private var prevState: VisionState? = null

    val cycleArray = arrayOf(Pipeline.RED, Pipeline.BLUE)//, Pipeline.WHITE)
    const val CYCLE_LENGTH = 1.0

    private val cycleTimer = Timer()

    init {
        setPipelinesCycle()
    }

    override fun periodic() {
        leftLimelight.refreshData()
        rightLimelight.refreshData()

        when (visionState) {
            VisionState.ALL_RED -> {
                setPipelines(Pipeline.RED)
            }
            VisionState.ALL_BLUE -> {
                setPipelines(Pipeline.BLUE)
            }
            VisionState.ALL_WHITE -> {
                setPipelines(Pipeline.WHITE)
            }
            VisionState.CYCLE -> {
                if (prevState != visionState) {
                    cycleTimer.restart()
                }
                val t = cycleTimer.get()
                val divisor = CYCLE_LENGTH * cycleArray.size
                val leftIdx = (t.mod(divisor) / CYCLE_LENGTH).toInt()
                val rightIdx = ((t + CYCLE_LENGTH).mod(divisor) / CYCLE_LENGTH).toInt()
                leftLimelight.setPipeline(cycleArray[leftIdx])
                rightLimelight.setPipeline(cycleArray[rightIdx])
            }
        }

        prevState = visionState
    }

    fun setPipelinesStereo() {
        if (isCycling) {
            val seenColor: Pipeline? = if (bothSeeCone) {
                if (leftLimelight.pitchToTarget > rightLimelight.pitchToTarget) {
                    leftLimelight.currentPipeline
                } else {
                    rightLimelight.currentPipeline
                }
            } else {
                if (leftLimelight.hasTargetDebounced) {
                    leftLimelight.currentPipeline
                } else if (rightLimelight.hasTargetDebounced) {
                    rightLimelight.currentPipeline
                } else {
                    null
                }
            }

            when (seenColor) {
                Pipeline.RED -> visionState = VisionState.ALL_RED
                Pipeline.BLUE -> visionState = VisionState.ALL_BLUE
                Pipeline.WHITE -> visionState = VisionState.ALL_WHITE
                else -> {}
            }
        }
    }

    fun setPipelinesCycle() {
        visionState = VisionState.CYCLE
    }


    private fun setPipelines(pipeline: Pipeline) {
        leftLimelight.setPipeline(pipeline)
        rightLimelight.setPipeline(pipeline)
    }

    class ConeLimelight(
        val cameraName: String,
    ) {
        private val hasTargetDebouncer = Debouncer(0.5, Debouncer.DebounceType.kFalling)

        var latestResult = LimelightHelpers.getLatestResults(cameraName)
            private set
        val captureTimestamp get() = latestResult.timestamp_RIOFPGA_capture
        val hasTarget: Boolean get() = LimelightHelpers.getTV(cameraName)
        val hasTargetDebounced: Boolean get() = hasTargetDebouncer.calculate(hasTarget)
        val yawToTarget: Angle get() = LimelightHelpers.getTX(cameraName).degrees
        val yawToTargetNoCrosshair: Angle get() = LimelightHelpers.getTXNC(cameraName).degrees
        // Invert TY because cameras are upside down
        val pitchToTarget: Angle get() = -LimelightHelpers.getTY(cameraName).degrees

        val currentPipeline: Pipeline get() = when (LimelightHelpers.getCurrentPipelineIndex(cameraName).toInt()) {
            Pipeline.RED.ordinal -> Pipeline.RED
            Pipeline.BLUE.ordinal -> Pipeline.BLUE
            Pipeline.WHITE.ordinal -> Pipeline.WHITE
            else -> Pipeline.RED
        }

        fun setPipeline(color: Pipeline) {
            setPipeline(color.ordinal)
        }

        fun setPipeline(idx: Int) {
            LimelightHelpers.setPipelineIndex(cameraName, idx)
        }

        fun refreshData() {
            latestResult = LimelightHelpers.getLatestResults(cameraName)
        }
    }

    enum class VisionState {
        ALL_RED,
        ALL_BLUE,
        ALL_WHITE,
        CYCLE
    }

    enum class Pipeline {
        RED, // Index 0
        BLUE, // Index 1
        WHITE // Index 2
    }
}