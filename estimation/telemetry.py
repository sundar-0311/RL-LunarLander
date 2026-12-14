import math

from dataclasses import dataclass


@dataclass
class TelemetryRecord:

    time: float

    actual_state: dict
    measured_state: dict
    estimated_state: dict

    estimation_errors: dict


class TelemetryLogger:

    STATE_VARIABLES = (
        "x",
        "y",
        "vx",
        "vy",
        "theta",
        "omega"
    )

    def __init__(self):

        self.records = []

    @staticmethod
    def _validate_values(values, name):

        for key, value in values.items():

            if not math.isfinite(value):
                raise ValueError(
                    f"{name}.{key} must be finite."
                )

    def log(
        self,
        actual_state,
        sensor_readings,
        estimated_state
    ):

        # ----------------------------------
        # STEP 1: EXTRACT ACTUAL STATE
        # ----------------------------------

        actual = {
            "x": actual_state.x,
            "y": actual_state.y,
            "vx": actual_state.vx,
            "vy": actual_state.vy,
            "theta": actual_state.theta,
            "omega": actual_state.omega
        }

        # ----------------------------------
        # STEP 2: EXTRACT SENSOR MEASUREMENTS
        # ----------------------------------

        measured = {
            "altitude": (
                sensor_readings.altitude.measured_altitude
            ),

            "horizontal_velocity": (
                sensor_readings.horizontal_velocity.measured_velocity
            ),

            "vertical_velocity": (
                sensor_readings.vertical_velocity.measured_velocity
            ),

            "specific_force_x": (
                sensor_readings.acceleration.specific_force_x
            ),

            "specific_force_y": (
                sensor_readings.acceleration.specific_force_y
            ),

            "angular_velocity": (
                sensor_readings.angular_velocity.measured_angular_velocity
            )
        }

        # ----------------------------------
        # STEP 3: EXTRACT ESTIMATED STATE
        # ----------------------------------

        estimated = {
            "x": estimated_state.x,
            "y": estimated_state.y,
            "vx": estimated_state.vx,
            "vy": estimated_state.vy,
            "theta": estimated_state.theta,
            "omega": estimated_state.omega
        }

        # ----------------------------------
        # STEP 4: CALCULATE ESTIMATION ERRORS
        # ----------------------------------

        errors = {}

        for variable in self.STATE_VARIABLES:

            errors[variable] = (
                actual[variable] - estimated[variable]
            )

        # ----------------------------------
        # STEP 5: VALIDATE TELEMETRY
        # ----------------------------------

        self._validate_values(actual, "actual_state")

        self._validate_values(measured, "measured_state")

        self._validate_values(estimated, "estimated_state")

        self._validate_values(errors, "estimation_errors")

        if not math.isfinite(actual_state.time):
            raise ValueError("Actual simulation time must be finite.")

        if not math.isfinite(estimated_state.time):
            raise ValueError("Estimated time must be finite.")

        if abs(actual_state.time - estimated_state.time) > 1e-9:
            raise ValueError(
                "Actual and estimated timestamps do not match."
            )

        # ----------------------------------
        # STEP 6: CREATE TELEMETRY RECORD
        # ----------------------------------

        record = TelemetryRecord(
            time=actual_state.time,
            actual_state=actual.copy(),
            measured_state=measured.copy(),
            estimated_state=estimated.copy(),
            estimation_errors=errors.copy()
        )

        self.records.append(record)

        return record

    def get_records(self):

        return list(self.records)

    def calculate_rmse(self, variable):

        if variable not in self.STATE_VARIABLES:
            raise ValueError(
                f"Unsupported state variable: {variable}"
            )

        if not self.records:
            raise ValueError(
                "No telemetry records available."
            )

        squared_errors = [
            record.estimation_errors[variable] ** 2
            for record in self.records
        ]

        mean_squared_error = (
            sum(squared_errors) / len(squared_errors)
        )

        return math.sqrt(mean_squared_error)

    def clear(self):

        self.records.clear()

    def __len__(self):

        return len(self.records)