@file:Suppress("unused")

package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.CANBus

object Sparks {
}

object AnalogSensors {
}

object DigitalSensors {
//    const val TURRET_ZERO_SWITCH = 0
}

object Talons {
    const val FRONT_RIGHT_DRIVE = 8
    const val FRONT_RIGHT_STEER = 14

    const val FRONT_LEFT_DRIVE = 20
    const val FRONT_LEFT_STEER = 6

    const val BACK_RIGHT_DRIVE = 24
    const val BACK_RIGHT_STEER = 19

    const val BACK_LEFT_DRIVE = 7
    const val BACK_LEFT_STEER = 21

    const val INTAKE_ROLLER = 10
    const val WRIST = 13
    const val ELEVATOR_0 = 25
    const val ELEVATOR_1 = 2
    const val EXTENSION = 26
    const val TURRET = 11

    const val ELEVATOR_ENCODER = 4
    const val EXTENSION_ENCODER = 15
}

object CANCoders {
    const val FRONT_RIGHT = 1
    const val FRONT_LEFT = 3
    const val BACK_RIGHT = 2
    const val BACK_LEFT = 5

    const val WRIST = 36
}

object PWMPort {
}

object ServoPort {
}

object CANivores {
    val ELEVATOR_CAN = CANBus("Ken A Vore")
}

object CANSensors {
    const val PIGEON = 4
    const val INTAKE_CANRANGE = 36
    const val TURRET_CANDI = 5
}

object I2CPort {
}