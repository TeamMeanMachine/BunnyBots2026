package frc.team2471.bunnyBots2026

import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import org.team2471.frc.lib.units.absoluteValue
import org.team2471.frc.lib.units.degrees
import org.team2471.frc.lib.units.feet
import org.team2471.frc.lib.units.inches

data class Pose(val elevatorHeight: Distance, val extensionDistance: Distance, val pivotAngle: Angle) {
    operator fun minus(other: Pose) = Pose(this.elevatorHeight - other.elevatorHeight, this.extensionDistance - other.extensionDistance, this.pivotAngle - other.pivotAngle)
    operator fun plus(other: Pose) = Pose(this.elevatorHeight + other.elevatorHeight, this.extensionDistance + other.extensionDistance, this.pivotAngle + other.pivotAngle)
    operator fun times(scalar: Double) = Pose(elevatorHeight * scalar, extensionDistance * scalar, pivotAngle * scalar)

    fun absoluteValue() = Pose(elevatorHeight.absoluteValue(), extensionDistance.absoluteValue(), pivotAngle.absoluteValue())


    companion object {
        val current: Pose
            get() = Pose(Extendavator.elevatorHeight, Extendavator.extensionDistance, Extendavator.pivotAngle)


        val DRIVE = Pose(0.0.inches, Extendavator.MIN_EXTENSION_DIST, 120.0.degrees)
        val DRIVE_HIGH = Pose(16.0.inches, Extendavator.MIN_EXTENSION_DIST, 120.0.degrees)
        val INTAKE_MIN = Pose(6.0.inches, 26.0.inches, 31.0.degrees)
        val INTAKE_MAX = Pose(6.0.inches, Extendavator.MAX_EXTENSION_DIST, 31.0.degrees)
        val SCORE_BASE = Pose(3.0.feet, 25.0.inches, 45.0.degrees)
        val BUNNY = Pose(3.0.feet, Extendavator.MIN_EXTENSION_DIST, 120.0.degrees)

        val FLIP_START = Pose(0.6.inches, 28.75.inches, 0.0.degrees)
        val FLIP_END = Pose(0.6.inches, 31.0.inches, -20.0.degrees)
        val FLIP_FORWARD_SETUP = Pose(0.6.inches, 25.5.inches, -4.0.degrees)
        val FLIP_FORWARD_SETUP_TWO = Pose(0.6.inches, Extendavator.MAX_EXTENSION_DIST, -4.0.degrees)
        val FLIP_FORWARD_MAX = Pose(0.6.inches, Extendavator.MAX_EXTENSION_DIST, -4.0.degrees)
        val FLIP_FORWARD_MIN = Pose(0.6.inches, Extendavator.MIN_EXTENSION_DIST, -4.0.degrees)

        fun generateScorePoseForTower(tower: FieldManager.Tower, distance: Distance = SCORE_BASE.extensionDistance, elevatorOffset: Distance = if (Robot.isTeleop) 0.0.inches else 10.0.inches): Pose {
            return Pose(SCORE_BASE.elevatorHeight + 1.3.inches * tower.stackSize.toDouble() + elevatorOffset, distance, SCORE_BASE.pivotAngle)
        }

        fun generateScorePoseForTower(towerID: Int, distance: Distance = SCORE_BASE.extensionDistance, elevatorOffset: Distance = if (Robot.isTeleop) 0.0.inches else 10.0.inches): Pose {
            return generateScorePoseForTower(FieldManager.allTowers[towerID] ?: FieldManager.Tower(0, Translation2d()), distance, elevatorOffset)
        }
    }

}
