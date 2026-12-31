package frc.team2471.bunnyBots2026

import org.littletonrobotics.junction.AutoLogOutput
import org.littletonrobotics.junction.Logger
import org.team2471.frc.lib.environment.isRedAlliance
import org.team2471.frc.lib.environment.isSim
import org.team2471.frc.lib.math.toPose2d
import org.team2471.frc.lib.units.*
import org.wpilib.fields.Field
import org.wpilib.fields.FieldTag
import org.wpilib.fields.Fields
import org.wpilib.math.geometry.Pose2d
import org.wpilib.math.geometry.Pose3d
import org.wpilib.math.geometry.Rotation2d
import org.wpilib.math.geometry.Rotation3d
import org.wpilib.math.geometry.Transform3d
import org.wpilib.math.geometry.Translation2d
import org.wpilib.math.geometry.Translation3d
import org.wpilib.system.Timer
import org.wpilib.telemetry.Telemetry
import org.wpilib.units.measure.Angle
import org.wpilib.units.measure.Distance

object FieldManager {
    private val table = Telemetry.getTable("FieldManager")

    val aprilTagFieldLayout: Field = Field.loadField(Fields.DEFAULT_FIELD) // TODO: Publish this to the ParticleFilter. Use FieldImage pixels, image, img width/height (get path/file from python?), length, width, tags. (don't bother with FTC or orgin). + WPILIB version check
    val allAprilTags: List<FieldTag> = aprilTagFieldLayout.tags

    // x
    val fieldWidth = aprilTagFieldLayout.fieldWidth.meters
    // y
    val fieldLength = aprilTagFieldLayout.fieldLength.meters

    val fieldDimensions = Translation2d(fieldLength, fieldWidth)

    val fieldHalfWidth = fieldWidth / 2.0
    val fieldHalfLength = fieldLength / 2.0

    val fieldCenter = fieldDimensions / 2.0

    val towerTagToCenterTransform = Transform3d(allAprilTags.getID(3).pose.y - allAprilTags.getID(2).pose.y, 0.0, 0.0, Rotation3d.ZERO)
    val allTowerPositions: List<Translation2d> = List(8) {
        allAprilTags.getID(it + 1).pose.transformBy(towerTagToCenterTransform).translation.toTranslation2d()
    }
    val allTowers: Map<Int, Tower> =
        allTowerPositions.mapIndexed { index, pose -> Tower(index, pose) }.associateBy { it.id }

    val lineupRadius = 3.0.feet

    @get:AutoLogOutput(key = "FieldManager/lookaheadPose")
    val lookaheadPose get() = (Drive.localizer.pose.translation + Drive.wantedVelocity * 0.55).toPose2d(Drive.heading)

    val closestTower get() = getClosestTower(lookaheadPose)

    @get:AutoLogOutput(key = "FieldManager/closestTowerPose")
    val closestTowerPose get() = closestTower.pose.toPose2d(Rotation2d())


    private val wristComponentOffset = Translation3d(0.31, 0.0, 0.445)
                        //    Turret, Carriage, Extension, Intake
    @get:AutoLogOutput(key = "Components/measuredComponents")
    val measuredComponents: Array<Pose3d>
        get() {
            return createComponentArray(
                Turret.robotCentricPosition,
                Extendavator.elevatorHeight,
                Extendavator.extensionDistance - Extendavator.MIN_EXTENSION_DIST,
                Extendavator.pivotMotor.position.value
            )
        }

    @get:AutoLogOutput(key = "Components/setpointComponents")
    val setpointComponents: Array<Pose3d>
        get() {
            return createComponentArray(
                Turret.robotCentricSetpoint,
                Extendavator.elevatorSetpoint,
                Extendavator.extensionSetpoint - Extendavator.MIN_EXTENSION_DIST,
                Extendavator.pivotSetpoint
            )
        }
    private val timer = Timer().apply { start() }

    init {
    }

    fun lateInit() {
        Logger.recordOutput("FieldManager/allTags", *allAprilTags.map { it.pose }.toTypedArray())
        Logger.recordOutput("FieldManager/towerTagToCenterTransform", towerTagToCenterTransform)
        Logger.recordOutput("FieldManager/allTowers", *allTowerPositions.toTypedArray())
        Logger.recordOutput("Components/Zero", *arrayOf(Pose3d(), Pose3d(), Pose3d(), Pose3d()))
    }

    fun periodic() {
        if (isSim) {
            val t = timer.get()

            Logger.recordOutput("Components/Test", *createComponentArray(
                (t / 10.0).radians,
                (t / 5.0).mod(1.5).meters,
                (t / 5.0).mod(0.33).meters,
                (t * 2.0).radians
            ))
        }
    }


    fun getClosestTower(pose: Pose2d): Tower {
        return allTowers.values.minBy { it.pose.getDistance(pose.translation) }
    }
    fun getClosestTowerPose(pose: Pose2d): Translation2d {
        return getClosestTower(pose).pose
    }
    fun getTowerFromID(towerID: Int): Tower {
        return allTowers[towerID] ?: Tower(0, Translation2d())
    }


    fun createComponentArray(turretAngle: Angle, carriageHeight: Distance, extensionDistance: Distance, wristAngle: Angle): Array<Pose3d> {
        val turretRotation = Rotation3d(0.0.degrees, 0.0.degrees, turretAngle)
        val wristRotation = Rotation3d(0.0.degrees, wristAngle, turretAngle)

        val extensionTranslation = Translation3d(extensionDistance * cos(turretAngle), extensionDistance * sin(turretAngle), carriageHeight)
        val wristExtensionDistance = extensionDistance + wristComponentOffset.x.meters
        val wristTranslation = Translation3d(wristExtensionDistance * cos(turretAngle), wristExtensionDistance * sin(turretAngle), carriageHeight + wristComponentOffset.z.meters)

        return arrayOf(
            Pose3d(Translation3d(), turretRotation),
            Pose3d(Translation3d(0.0, 0.0, carriageHeight.asMeters), turretRotation),
            Pose3d(extensionTranslation, turretRotation),
            Pose3d(wristTranslation, wristRotation)
        )
    }



    data class Tower(val id: Int, val pose: Translation2d, var stackSize: Int = 0)

    /**
     * Extends an apriltag list and searches for the tag with the given id.
     */
    fun List<FieldTag>.getID(id: Int): FieldTag {
        return this.find { it.id == id } ?: throw IllegalArgumentException("Tag ID $id not found")
    }

    /**
     * Reflects [Translation2d] across the midline of the field. Useful for mirrored field layouts (2023, 2024).
     * Units must be meters
     * @param doReflect Supplier to perform reflection. Default: true
     * @see Translation2d.rotateAroundField
     */
    fun Translation2d.reflectAcrossField(doReflect: () -> Boolean = { true }): Translation2d {
        return if (doReflect()) Translation2d(fieldLength.asMeters - x, y) else this
    }

    /**
     * Reflects [Pose2d] across the midline of the field. Useful for mirrored field layouts (2023, 2024).
     * Units must be meters
     * @param doReflect Supplier to perform reflection. Default: true
     * @see Pose2d.rotateAroundField
     */
    fun Pose2d.reflectAcrossField(doReflect: () -> Boolean = { true }): Pose2d {
        return if (doReflect()) Pose2d(fieldLength.asMeters - x, y, (rotation - 180.0.degrees.asRotation2d).wrap()) else this
    }

    /**
     * Rotates the [Translation2d] 180 degrees around the center of the field. Useful for reflected field layouts (2022, 2025).
     * Units must be meters
     * @param doRotate Supplier to perform rotation. Default: true
     * @see Translation2d.reflectAcrossField
     */
    fun Translation2d.rotateAroundField(doRotate: () -> Boolean = { true }): Translation2d {
        return if (doRotate()) this.rotateAround(fieldCenter, 180.0.degrees.asRotation2d) else this
    }

    /**
     * Rotates the [Pose2d] 180 degrees around the center of the field. Useful for reflected field layouts (2022, 2025).
     * Units must be meters
     * @param doRotate Supplier to perform rotation. Default: true
     * @see Pose2d.reflectAcrossField
     */
    fun Pose2d.rotateAroundField(doRotate: () -> Boolean = { true }): Pose2d {
        return if (doRotate()) this.rotateAround(fieldCenter, 180.0.degrees.asRotation2d) else this
    }

    /**
     * Returns if the [Translation2d] is on the red alliance side of the field.
     */
    fun Translation2d.onRedSide(): Boolean = this.x > fieldCenter.x
    /**
     * Returns if the [Translation2d] is on the blue alliance side of the field.
     */
    fun Translation2d.onBlueSide(): Boolean = !this.onRedSide()
    /**
     * Returns if the [Translation2d] is closer to your current alliance's side of the field.
     */
    fun Translation2d.onFriendlyAllianceSide() = this.onRedSide() == isRedAlliance
    /**
     * Returns if the [Translation2d] is closer to your opponent alliance's side of the field.
     */
    fun Translation2d.onOpposingAllianceSide() = !this.onFriendlyAllianceSide()

    /**
     * Returns if the [Pose2d] is on the red alliance side of the field.
     */
    fun Pose2d.onRedSide(): Boolean = this.translation.onRedSide()
    /**
     * Returns if the [Pose2d] is on the blue alliance side of the field.
     */
    fun Pose2d.onBlueSide(): Boolean = !this.onRedSide()
    /**
     * Returns if the [Pose2d] is closer to your current alliance's side of the field.
     */
    fun Pose2d.onFriendlyAllianceSide() = this.translation.onFriendlyAllianceSide()
    /**
     * Returns if the [Pose2d] is closer to your opponent alliance's side of the field.
     */
    fun Pose2d.onOpposingAllianceSide() = !this.onFriendlyAllianceSide()
}
