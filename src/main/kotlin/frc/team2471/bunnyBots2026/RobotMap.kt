@file:Suppress("unused")

package frc.team2471.bunnyBots2026

import com.ctre.phoenix6.CANBus
import org.team2471.frc.lib.hardware.CANDevice.Companion.bus
import org.wpilib.hardware.bus.CANPort

object Bus {
//    val canSpeedStatus = CANBus.setSystemcoreCANSpeed(CANPort.CAN_S2, CANBus.CANSpeed.CANFD_CTRE) // Tell S2 on Systemcore to run CTRE FD. MUST be called BEFORE the S2 CANBus is created.
    // CAN ports on Systemcore
    val CAN_0 = CANBus(CANPort.CAN_S0)
    val CAN_1 = CANBus(CANPort.CAN_S1)
    val CAN_2 = CANBus(CANPort.CAN_S2)
    val CAN_3 = CANBus(CANPort.CAN_S3)
    val CAN_4 = CANBus(CANPort.CAN_S4)

    val DRIVE_CAN = CAN_0
    val ELEVATOR_CAN = CANBus("Ken A Vore")
}

object Sparks {
}

object Talons {
    val FRONT_RIGHT_DRIVE = 8
    val FRONT_RIGHT_STEER = 14

    val FRONT_LEFT_DRIVE = 20
    val FRONT_LEFT_STEER = 6

    val BACK_RIGHT_DRIVE = 24
    val BACK_RIGHT_STEER = 19

    val BACK_LEFT_DRIVE = 7
    val BACK_LEFT_STEER = 21

    val INTAKE_ROLLER = 10 bus Bus.ELEVATOR_CAN
    val WRIST = 13 bus Bus.ELEVATOR_CAN
    val ELEVATOR_0 = 25 bus Bus.ELEVATOR_CAN
    val ELEVATOR_1 = 2 bus Bus.ELEVATOR_CAN
    val EXTENSION = 26 bus Bus.ELEVATOR_CAN
    val TURRET = 11 bus Bus.DRIVE_CAN

    val ELEVATOR_ENCODER = 4 bus Bus.ELEVATOR_CAN
    val EXTENSION_ENCODER = 15 bus Bus.ELEVATOR_CAN
}

object CANCoders {
    val FRONT_RIGHT = 1
    val FRONT_LEFT = 3
    val BACK_RIGHT = 2
    val BACK_LEFT = 5

    val WRIST = 36 bus Bus.ELEVATOR_CAN
}

object CANSensors {
    val PIGEON = 4
    val INTAKE_CANRANGE = 36 bus Bus.ELEVATOR_CAN
    val TURRET_CANDI = 5 bus Bus.ELEVATOR_CAN
}

object SmartIO {

}

object I2CPort {
}