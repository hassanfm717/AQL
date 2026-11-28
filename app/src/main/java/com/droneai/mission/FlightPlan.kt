package com.droneai.mission

import java.io.Serializable

enum class FlightState {
    IDLE,
    ARMING,
    TAKEOFF,
    CLIMB_TO_ALT,
    CRUISE_TO_TARGET,
    HOVER_AT_TARGET,
    PHOTO_SEQUENCE,
    CRUISE_TO_HOME,
    LANDING_S1,
    LANDING_S2,
    LANDING_S3,
    DISARM,
    EMERGENCY
}

data class Waypoint(
    val lat: Double, val lon: Double, val altM: Double,
    val speedMs: Double = 3.0
) : Serializable

class StateMachine {
    var state: FlightState = FlightState.IDLE
        private set

    fun transition(newState: FlightState): Boolean {
        val valid = when (state) {
            FlightState.IDLE -> newState == FlightState.ARMING
            FlightState.ARMING -> newState == FlightState.TAKEOFF || newState == FlightState.IDLE
            FlightState.TAKEOFF -> newState == FlightState.CLIMB_TO_ALT || newState == FlightState.EMERGENCY
            FlightState.CLIMB_TO_ALT -> newState == FlightState.CRUISE_TO_TARGET || newState == FlightState.EMERGENCY
            FlightState.CRUISE_TO_TARGET -> newState == FlightState.HOVER_AT_TARGET ||
                    newState == FlightState.CRUISE_TO_HOME || newState == FlightState.EMERGENCY
            FlightState.HOVER_AT_TARGET -> newState == FlightState.PHOTO_SEQUENCE ||
                    newState == FlightState.CRUISE_TO_HOME || newState == FlightState.EMERGENCY
            FlightState.PHOTO_SEQUENCE -> newState == FlightState.CRUISE_TO_HOME ||
                    newState == FlightState.LANDING_S1 || newState == FlightState.EMERGENCY
            FlightState.CRUISE_TO_HOME -> newState == FlightState.LANDING_S1 || newState == FlightState.EMERGENCY
            FlightState.LANDING_S1 -> newState == FlightState.LANDING_S2 || newState == FlightState.EMERGENCY
            FlightState.LANDING_S2 -> newState == FlightState.LANDING_S3 || newState == FlightState.EMERGENCY
            FlightState.LANDING_S3 -> newState == FlightState.DISARM || newState == FlightState.EMERGENCY
            FlightState.DISARM -> newState == FlightState.IDLE
            FlightState.EMERGENCY -> newState == FlightState.DISARM
        }
        if (valid) state = newState
        return valid
    }

    fun reset() { state = FlightState.IDLE }
}